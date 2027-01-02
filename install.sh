#!/usr/bin/env bash
# One-line installer for the QIDI Box updater (Linux and macOS).
#
#   curl -fsSL https://raw.githubusercontent.com/zombu4/qidi-box-firmware/main/install.sh | bash
#
# It finds Python 3.8 or newer, builds a private environment with paramiko,
# downloads update_boxes.py from the newest release and checks it against
# that release's SHA256SUMS, installs a `qidi-box-update` command, and runs
# it once.  Prompts come from the terminal, so it works when piped from curl.
# Options go after "bash -s --", e.g. everything without asking:
#
#   curl -fsSL https://raw.githubusercontent.com/zombu4/qidi-box-firmware/main/install.sh | bash -s -- --yes --ip 192.168.1.50
set -eu

REPO="zombu4/qidi-box-firmware"
APP="qidi-box-update"

die() { printf 'STOP: %s\n' "$*" >&2; exit 1; }

PY=""
for c in python3 python; do
    if command -v "$c" >/dev/null 2>&1 \
       && "$c" -c 'import sys; sys.exit(0 if sys.version_info >= (3, 8) else 1)' 2>/dev/null; then
        PY="$(command -v "$c")"
        break
    fi
done
if [ -z "$PY" ]; then
    case "$(uname -s)" in
        Darwin) die "Python 3.8 or newer is needed. Install it with: brew install python" ;;
        *)      die "Python 3.8 or newer is needed. Install it with: sudo apt install python3 python3-venv" ;;
    esac
fi

if [ "$(uname -s)" = "Darwin" ]; then
    CACHE="$HOME/Library/Caches/$APP"
else
    CACHE="${XDG_CACHE_HOME:-$HOME/.cache}/$APP"
fi
VENV="$CACHE/venv"
mkdir -p "$CACHE"
chmod 700 "$CACHE"

if [ ! -x "$VENV/bin/python" ]; then
    echo "Setting up a private Python environment in $VENV"
    "$PY" -m venv "$VENV" \
        || die "could not create a venv. On Debian/Ubuntu: sudo apt install python3-venv"
fi
"$VENV/bin/python" -m pip install --quiet --disable-pip-version-check paramiko \
    || die "pip could not install paramiko into $VENV"
"$VENV/bin/python" -m pip install --quiet --disable-pip-version-check keyring \
    >/dev/null 2>&1 || echo "keyring not available; the password will be kept in a file readable only by you"

echo "Fetching the updater from the newest release of $REPO"
"$VENV/bin/python" - "$REPO" "$CACHE/update_boxes.py" <<'PYEOF'
import hashlib, json, os, re, sys, tempfile, urllib.request
repo, dest = sys.argv[1], sys.argv[2]
def get(url, accept="application/octet-stream"):
    req = urllib.request.Request(url, headers={"Accept": accept,
                                               "User-Agent": "qidi-box-update"})
    with urllib.request.urlopen(req, timeout=60) as r:
        return r.read()
rel = json.loads(get("https://api.github.com/repos/%s/releases/latest" % repo,
                     "application/vnd.github+json"))
assets = {a["name"]: a["browser_download_url"] for a in rel["assets"]}
for need in ("update_boxes.py", "SHA256SUMS"):
    if need not in assets:
        sys.exit("STOP: release %s has no %s" % (rel["tag_name"], need))
sums = {}
for line in get(assets["SHA256SUMS"]).decode().splitlines():
    m = re.match(r"^([0-9a-f]{64})\s+\*?(\S+)$", line.strip())
    if m:
        sums[m.group(2)] = m.group(1)
data = get(assets["update_boxes.py"])
digest = hashlib.sha256(data).hexdigest()
if sums.get("update_boxes.py") != digest:
    sys.exit("STOP: update_boxes.py has sha256 %s, SHA256SUMS says %s"
             % (digest, sums.get("update_boxes.py")))
# Written beside the installed updater, read back, and only then renamed over
# it: a full disk or an interrupt never leaves a partial updater in place.
# The temporary name is this run's own, so two installers never write one file.
fd, tmp = tempfile.mkstemp(prefix="update_boxes.", suffix=".new",
                           dir=os.path.dirname(dest))
try:
    with os.fdopen(fd, "wb") as f:
        f.write(data)
    with open(tmp, "rb") as f:
        if hashlib.sha256(f.read()).hexdigest() != digest:
            sys.exit("STOP: %s reads back with a different sha256" % tmp)
    os.replace(tmp, dest)
finally:
    if os.path.exists(tmp):
        os.remove(tmp)
print("update_boxes.py from %s, sha256 %s matches SHA256SUMS"
      % (rel["tag_name"], digest))
PYEOF

BIN="$HOME/.local/bin"
mkdir -p "$BIN"
# The launcher too is written to a temporary file, checked and renamed into
# place.
# The temporary name is this run's own: two installers never write one file,
# and a full disk leaves the old
# launcher.
LAUNCHER_TMP=$(mktemp "$BIN/.$APP.XXXXXX") || die "could not write $BIN/$APP"
# sq TEXT: TEXT as one single-quoted shell word, so that a path holding $, a
# backquote or a quote reaches the launcher unchanged.
sq() { printf "'%s'" "$(printf %s "$1" | sed "s/'/'\\\\''/g")"; }
cat > "$LAUNCHER_TMP" <<EOF || { rm -f "$LAUNCHER_TMP"; die "could not write $BIN/$APP"; }
#!/bin/sh
exec $(sq "$VENV/bin/python") $(sq "$CACHE/update_boxes.py") "\$@"
EOF
if ! { grep -q "update_boxes\.py' \"\\\$@\"\$" "$LAUNCHER_TMP" \
       && sh -n "$LAUNCHER_TMP" && chmod 755 "$LAUNCHER_TMP" \
       && mv -f "$LAUNCHER_TMP" "$BIN/$APP"; }; then
    rm -f "$LAUNCHER_TMP"
    die "could not write $BIN/$APP"
fi
echo "Installed $BIN/$APP"
case ":$PATH:" in
    *":$BIN:"*) ;;
    *) echo "Note: $BIN is not on your PATH; run it as $BIN/$APP" ;;
esac

# --yes never asks, so it runs without a terminal too (cron, ssh without a
# tty).  Otherwise the prompts need one: [ -r /dev/tty ] only tests
# permissions; actually opening it is the test (it fails with ENXIO when
# there is no controlling terminal).
yes=0
for a in "$@"; do [ "$a" = "--yes" ] && yes=1; done
if [ "$yes" = 1 ]; then
    exec "$BIN/$APP" "$@"
elif (exec </dev/tty) 2>/dev/null; then
    exec "$BIN/$APP" "$@" </dev/tty
else
    echo "No terminal available; run $APP yourself to update the Boxes."
fi
