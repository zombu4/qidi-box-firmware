#!/usr/bin/env python3
"""Update the QIDI Max 4 filament Boxes to the newest published firmware.

Runs on Linux, macOS and Windows.  It asks for the printer's IP address once
and logs in with QIDI's default SSH login (qidi / qiditech); only when the
printer refuses that does it ask for the user name and password.  It
remembers the login and does everything else on its own: it logs in to the printer, downloads the newest release of the Box
firmware and checks every file against the release's SHA256SUMS, finds the
Boxes the printer has (the [mcu mcu_boxN] sections of its box.cfg), lists
them and asks whether to update all of them or particular ones, refuses to
do anything while a print is running, stops the printer's services, flashes
the chosen Boxes with box_flash.py, points box.cfg at their new USB names,
and starts the services again.

It also offers the printer host fix, two Klipper files of the printer's host
computer.  QIDI's klippy/extras/stepper_enable.py schedules a motor's enable
300 ms before its move even when that moment has already passed, so the
mainboard reports "Timer too close" and the Boxes count late timers.
klippy/gcode.py writes every g-code reply into a pseudo-terminal nothing
reads, and logs a BlockingIOError traceback once it is full.  The release
carries each fixed file and QIDI's original; a fixed file is installed only
over QIDI's original or an older version of its fix, recognised by sha256,
and --revert-host-fix puts QIDI's back.

It offers, as a separate choice, the print-start purge change: QIDI's
CHECK_HOTEND_AND_FLUSH macro (klipper-macros-qd/filament.cfg) purges three
times, 50 + 60 + 60 mm; the change makes it one 60 mm purge.  The updater
makes the changed file from the printer's own one, only when that is QIDI's
exact file (sha256), and checks the result's sha256; --revert-purge-fix puts
QIDI's lines back.  No QIDI file is published for it.

--yes does everything without asking: it flashes every Box that does not
run the release yet and installs the host fix and the purge change wherever
they can be installed.

The Boxes are USB devices of the printer's own host board, not of this
computer, so the flashing itself runs on the printer; this program drives it
over SSH.

Usage:
    qidi-box-update                 update to the newest release
    qidi-box-update --dry-run       check everything, change nothing
    qidi-box-update --tag v1.1.0    use a given release
    qidi-box-update --all           update every Box without asking
    qidi-box-update --box 2         update box 2 only (repeatable)
    qidi-box-update --host-fix      install the printer host fix without asking
    qidi-box-update --no-host-fix   leave the printer host files alone
    qidi-box-update --revert-host-fix  put QIDI's host files back
    qidi-box-update --purge-fix     make the print-start purge one 60 mm purge
    qidi-box-update --no-purge-fix  leave the purge as it is
    qidi-box-update --revert-purge-fix  put QIDI's purge back
    qidi-box-update --yes           every Box, the host fix and the purge
                                    change, without asking
    qidi-box-update --forget        delete the saved IP, user and password
"""

import argparse
import datetime
import fnmatch
import getpass
import hashlib
import json
import os
import re
import shlex
import socket
import subprocess
import sys
import time
import urllib.error
import urllib.request
import zlib

REPO = "zombu4/qidi-box-firmware"
API = "https://api.github.com/repos/%s/releases" % REPO
APP = "qidi-box-update"
IMAGE_ASSET = "box-fixed.bin"
FLASHER_ASSET = "box_flash.py"
SUMS_ASSET = "SHA256SUMS"
# The printer host fix: fixed Klipper files of the printer's host computer
# and QIDI's originals, all published byte for byte (CRLF) with the release.
# Per file: its path under the printer user's home, the fix asset, QIDI's
# original asset, the sha256 of QIDI's original as shipped on the Max 4 (the
# only file a fix is written over, besides an older version of that fix) and
# the sha256 of every earlier published version of the fix, so an older one
# is recognised and can be upgraded or reverted.  When a fix changes, its
# outgoing sha256 is added to "known".  Files are replaced in this order and
# put back in the reverse order.
#
# "group" is the choice a file belongs to: "host" (the host fix, asked once
# for its files) or "purge" (the print-start purge change, asked on its
# own).  "check" "python" compiles and runs an upload with the printer's
# Klipper Python before anything changes; "none" leaves that to Klipper's
# start (a config it cannot load never reports ready, and the change is
# rolled back).
#
# An entry with "edits" is not a release asset: the updater makes both
# versions from the printer's own file (make_edited), only when that is
# exactly QIDI's (qidi_sha) or exactly the changed one (fix_sha).  Each edit
# is one whole line, matched with the line break before it, so it cannot
# match the tail of a longer line.  "fix" and "qidi" then name the two files
# in the updater's cache.
HOST_FIXES = (
    {"name": "stepper_enable.py", "group": "host", "check": "python",
     "rel": "klipper/klippy/extras/stepper_enable.py",
     "fix": "stepper_enable.py", "qidi": "stepper_enable.qidi.py",
     "qidi_sha":
         "94bdb64bd4a091452a10fc273993b6dc481dfc2c2e0807bdec742439f64040de",
     "known": (
         "efa0056e98d80c8697d8779899a41f6a24c31816b54ec657177f3f8fb52f3e31",
     )},
    {"name": "gcode.py", "group": "host", "check": "python",
     "rel": "klipper/klippy/gcode.py",
     "fix": "gcode.py", "qidi": "gcode.qidi.py",
     "qidi_sha":
         "9decc3deab05e1821abc0319ea77d033b2e22ee9445aaafc5659aaaec29fb224",
     "known": ()},
    # QIDI's CHECK_HOTEND_AND_FLUSH: "G1 E50 F300", then range(1,3) runs
    # "G1 E60 F300" twice more.  Changed: one purge of 60 mm, the loop runs
    # no time.  The file has CRLF line ends.
    {"name": "filament.cfg", "group": "purge", "check": "none",
     "rel": "printer_data/config/klipper-macros-qd/filament.cfg",
     "fix": "filament.cfg", "qidi": "filament.qidi.cfg",
     "qidi_sha":
         "a1c3f5f6149a051bf5100a66d7b22b1db2a6a9119aadf758ef47a58b28d4ac86",
     "fix_sha":
         "2c58569cb875f4563029e46d665841036d9fa2687fb80857a5179cee927ae711",
     "edits": (
         (b"\n    G1 E50 F300\r\n", b"\n    G1 E60 F300\r\n"),
         (b"\n    {% for i in range(1,3) %}\r\n",
          b"\n    {% for i in range(1,1) %}\r\n"),
     ),
     "known": ()},
)
GROUPS = ("host", "purge")
GROUP_TITLE = {"host": "Printer host fix",
               "purge": "Print-start purge change"}
HOST_PYTHON_REL = "klippy-env/bin/python"
HOST_HOME = None
HOST_PYTHON = None

SERVICES_STOP = ("qidi-client", "moonraker", "klipper")
SERVICES_START = ("qidi-client", "moonraker", "klipper")
# Remote paths, made absolute from the printer user's $HOME after login
# (resolve_remote_paths).  Absolute because box.cfg belongs to root and is
# written under sudo, where "~" would mean /root.  The work directory is in
# the home directory, not /tmp, so box_flash.py and the image are still on
# the printer after a reboot - when a Box stuck in its bootloader needs them.
BOX_CFG_REL = "printer_data/config/box.cfg"
BOX_CFG = None
REMOTE_DIR = None
BYID = "/dev/serial/by-id"
BOX_LINK_PREFIX = "usb-Klipper_QIDI_BOX_"
# The bootloader device names box_flash.py searches for (its BOOT_PATTERNS).
BOOT_PATTERNS = ("usb-*_Virtual_ComPort_*", "usb-*MKS_COLOR*_BOOT*")
QIDI_UPDATE_DIR = "/home/qidi/update"
MOONRAKER = "http://localhost:7125"
# Boxes are flashed highest number first (box2 before box1: the order proved
# by hand on a two-Box printer), a Box sitting in its bootloader before all.
# How long to wait for a flashed Box's Klipper link before re-pointing.
LINK_WAIT = 30
PASSWORD_ENV = "QIDI_BOX_PASSWORD"
# The Max 4's stock SSH login, tried before asking.  QIDI does not publish
# it; the owner's printer accepts it and a community Max 4 guide gives it.
DEFAULT_USER = "qidi"
DEFAULT_PASSWORD = "qiditech"


class Stop(Exception):
    """A refusal or failure, reported as one sentence, never a traceback."""


class LoginRefused(Stop):
    """The printer refused the user name or password (and nothing else)."""


# ------------------------------------------------------------ paths, log

def config_dir():
    if os.name == "nt":
        base = os.environ.get("APPDATA") or os.path.expanduser("~")
    else:
        base = (os.environ.get("XDG_CONFIG_HOME")
                or os.path.join(os.path.expanduser("~"), ".config"))
    return os.path.join(base, APP)


def cache_dir():
    if os.name == "nt":
        base = os.environ.get("LOCALAPPDATA") or os.path.expanduser("~")
    elif sys.platform == "darwin":
        base = os.path.join(os.path.expanduser("~"), "Library", "Caches")
    else:
        base = (os.environ.get("XDG_CACHE_HOME")
                or os.path.join(os.path.expanduser("~"), ".cache"))
    return os.path.join(base, APP)


def private_mkdir(path):
    os.makedirs(path, exist_ok=True)
    if os.name != "nt":
        os.chmod(path, 0o700)


class Log:
    def __init__(self):
        self.file = None
        self.path = None

    def open(self, path):
        private_mkdir(os.path.dirname(path))
        self.file = open(path, "a", encoding="utf-8")
        self.path = path

    def write(self, text, show=True):
        if show:
            print(text, flush=True)
        if self.file is not None:
            stamp = datetime.datetime.now().strftime("%H:%M:%S")
            for line in text.splitlines() or [""]:
                self.file.write("%s %s\n" % (stamp, line))
            self.file.flush()

    def close(self):
        if self.file is not None:
            self.file.close()
            self.file = None


LOG = Log()


def say(text):
    LOG.write(text)


def note(text):
    LOG.write(text, show=False)


# ------------------------------------------------------ terminal prompts

class Terminal:
    """Prompts read from the terminal itself, never from stdin.

    Under "curl ... | bash" the standard input is the pipe that carries the
    installer, so a prompt on stdin would read script text.  On POSIX the
    terminal is /dev/tty; on Windows the console is always the session's.
    """

    def __init__(self):
        self.tin = None
        self.tout = None
        if os.name == "nt":
            self.ok = sys.stdin is not None and sys.stdin.isatty()
            return
        try:
            self.tin = open("/dev/tty", "r")
            self.tout = open("/dev/tty", "w")
            self.ok = True
        except OSError:
            self.ok = False

    def ask(self, prompt, default=None):
        if not self.ok:
            raise Stop("no terminal to ask on; pass --ip and --user and set "
                       "%s for the password" % PASSWORD_ENV)
        shown = "%s [%s]: " % (prompt, default) if default else prompt + ": "
        if os.name == "nt":
            try:
                answer = input(shown)
            except EOFError:
                raise Stop("the console closed while asking for %s" % prompt)
        else:
            self.tout.write(shown)
            self.tout.flush()
            answer = self.tin.readline()
            if not answer:
                raise Stop("the terminal closed while asking for %s" % prompt)
        answer = answer.strip()
        return answer or (default or "")

    def secret(self, prompt):
        if not self.ok:
            raise Stop("no terminal to ask on; set %s for the password"
                       % PASSWORD_ENV)
        if os.name == "nt":
            return getpass.getpass(prompt + ": ")
        # getpass reads /dev/tty itself when it can, which is what is needed.
        return getpass.getpass(prompt + ": ", stream=self.tout)


# --------------------------------------------- dependency bootstrapping

def venv_python(venv):
    if os.name == "nt":
        return os.path.join(venv, "Scripts", "python.exe")
    return os.path.join(venv, "bin", "python")


def ensure_paramiko():
    """Import paramiko, building a private venv for it on first use."""
    try:
        import paramiko  # noqa: F401
        return
    except ImportError:
        pass
    venv = os.path.join(cache_dir(), "venv")
    py = venv_python(venv)
    if os.environ.get("QIDI_BOX_UPDATE_IN_VENV") == "1":
        raise Stop("paramiko is still missing inside %s; install it with: "
                   "%s -m pip install paramiko" % (venv, py))
    if not os.path.exists(py):
        print("First run: setting up a private Python environment in %s"
              % venv, flush=True)
        try:
            private_mkdir(os.path.dirname(venv))
        except OSError as e:
            raise Stop("cannot create %s (%s).  Install paramiko yourself "
                       "with: %s -m pip install --user paramiko"
                       % (os.path.dirname(venv), e, sys.executable))
        r = subprocess.run([sys.executable, "-m", "venv", venv])
        if r.returncode != 0 or not os.path.exists(py):
            raise Stop("could not create a Python venv.  Install paramiko "
                       "yourself with: %s -m pip install --user paramiko"
                       % sys.executable)
    r = subprocess.run([py, "-m", "pip", "install", "--quiet",
                        "--disable-pip-version-check", "paramiko"])
    if r.returncode != 0:
        raise Stop("pip could not install paramiko into %s.  Run: %s -m pip "
                   "install paramiko" % (venv, py))
    # keyring is optional: without it the password goes into a 0600 file.
    subprocess.run([py, "-m", "pip", "install", "--quiet",
                    "--disable-pip-version-check", "keyring"],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    env = dict(os.environ, QIDI_BOX_UPDATE_IN_VENV="1")
    r = subprocess.run([py, os.path.abspath(__file__)] + sys.argv[1:],
                       env=env)
    sys.exit(r.returncode)


# ---------------------------------------------------- saved credentials

CONFIG_FILE = "config.json"
KEYRING_SERVICE = APP


def keyring_module():
    try:
        import keyring
        from keyring.backends import fail
        if isinstance(keyring.get_keyring(), fail.Keyring):
            return None
        return keyring
    except Exception:
        return None


def load_config():
    path = os.path.join(config_dir(), CONFIG_FILE)
    try:
        with open(path, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def write_private(path, text):
    private_mkdir(os.path.dirname(path))
    flags = os.O_WRONLY | os.O_CREAT | os.O_TRUNC
    fd = os.open(path, flags, 0o600)
    with os.fdopen(fd, "w", encoding="utf-8") as f:
        f.write(text)
    if os.name != "nt":
        os.chmod(path, 0o600)


def saved_password(cfg):
    kr = keyring_module()
    if kr is not None and cfg.get("ip") and cfg.get("user"):
        try:
            pw = kr.get_password(KEYRING_SERVICE,
                                 "%s@%s" % (cfg["user"], cfg["ip"]))
            if pw:
                return pw
        except Exception:
            pass
    return cfg.get("password")


def save_config(ip, user, password=None):
    """Save IP and user, and the password unless it is None.

    The password goes to the system keyring, else into the 0600 config
    file.  Keyring entries that would no longer be read (a replaced
    ip/user pair, or this pair when its password is not in the keyring) are
    deleted, so an old password can never win over the one saved now."""
    old = load_config()
    cfg = {"ip": ip, "user": user}
    kr = keyring_module()
    key = "%s@%s" % (user, ip)
    where = None
    if kr is not None and password is not None:
        try:
            kr.set_password(KEYRING_SERVICE, key, password)
            where = "the system keyring"
        except Exception:
            where = None
    if kr is not None:
        stale = []
        if old.get("ip") and old.get("user"):
            okey = "%s@%s" % (old["user"], old["ip"])
            if okey != key:
                stale.append(okey)
        if where is None:
            stale.append(key)
        for k in stale:
            try:
                kr.delete_password(KEYRING_SERVICE, k)
            except Exception:
                pass
    if password is not None and where is None:
        cfg["password"] = password
        where = ("%s (readable only by you, but not encrypted)"
                 % os.path.join(config_dir(), CONFIG_FILE))
    write_private(os.path.join(config_dir(), CONFIG_FILE),
                  json.dumps(cfg, indent=2) + "\n")
    return where


def forget():
    cfg = load_config()
    kr = keyring_module()
    if kr is not None and cfg.get("ip") and cfg.get("user"):
        try:
            kr.delete_password(KEYRING_SERVICE,
                               "%s@%s" % (cfg["user"], cfg["ip"]))
        except Exception:
            pass
    for name in (CONFIG_FILE, "known_hosts"):
        try:
            os.remove(os.path.join(config_dir(), name))
        except FileNotFoundError:
            pass
    print("Saved IP, user, password and host key deleted.")


# ------------------------------------------------------------ GitHub

def http_get(url, accept="application/octet-stream"):
    req = urllib.request.Request(url, headers={
        "Accept": accept, "User-Agent": APP})
    try:
        with urllib.request.urlopen(req, timeout=60) as r:
            return r.read()
    except urllib.error.HTTPError as e:
        raise Stop("GitHub answered %d for %s" % (e.code, url))
    except (urllib.error.URLError, socket.timeout, OSError) as e:
        raise Stop("cannot reach GitHub (%s): %s" % (url, e))


def fetch_release(tag):
    url = API + ("/tags/%s" % tag if tag else "/latest")
    try:
        rel = json.loads(http_get(url, "application/vnd.github+json"))
    except ValueError:
        raise Stop("GitHub returned something that is not JSON for %s" % url)
    assets = {a["name"]: a["browser_download_url"]
              for a in rel.get("assets", [])}
    for name in (IMAGE_ASSET, FLASHER_ASSET, SUMS_ASSET):
        if name not in assets:
            raise Stop("release %s has no asset %s"
                       % (rel.get("tag_name", "?"), name))
    return rel["tag_name"], assets


def parse_sums(text):
    sums = {}
    for line in text.splitlines():
        m = re.match(r"^([0-9a-f]{64})\s+\*?(\S+)$", line.strip())
        if m:
            sums[m.group(2)] = m.group(1)
    return sums


def download_release(tag_wanted):
    tag, assets = fetch_release(tag_wanted)
    say("Release %s of %s" % (tag, REPO))
    sums = parse_sums(http_get(assets[SUMS_ASSET]).decode("utf-8", "replace"))
    dest = os.path.join(cache_dir(), "releases", tag)
    private_mkdir(dest)
    files = {}
    # Each host file is optional (releases up to v1.1.2 carry none, v1.2.0
    # only stepper_enable.py), but its fix and QIDI's original come together
    # or not at all.
    host = []
    for hf in HOST_FIXES:
        if "edits" in hf:
            continue        # made from the printer's file, not an asset
        pair = (hf["fix"], hf["qidi"])
        have = [n for n in pair if n in assets]
        if have and len(have) != len(pair):
            raise Stop("release %s carries %s without %s; refusing"
                       % (tag, have[0], [n for n in pair if n not in have][0]))
        host += have
    for name in (IMAGE_ASSET, FLASHER_ASSET) + tuple(host):
        if name not in sums:
            raise Stop("%s of release %s does not list %s"
                       % (SUMS_ASSET, tag, name))
        data = http_get(assets[name])
        digest = hashlib.sha256(data).hexdigest()
        if digest != sums[name]:
            raise Stop("%s downloaded with sha256 %s, but %s says %s; "
                       "refusing" % (name, digest, SUMS_ASSET, sums[name]))
        path = os.path.join(dest, name)
        with open(path, "wb") as f:
            f.write(data)
        files[name] = (path, digest, data)
        say("  %s: %d bytes, sha256 %s, matches %s"
            % (name, len(data), digest, SUMS_ASSET))
    # QIDI's original is the restore source: it must be exactly QIDI's file,
    # whatever SHA256SUMS says.
    for hf in HOST_FIXES:
        if "edits" in hf:
            continue
        if hf["qidi"] in files and files[hf["qidi"]][1] != hf["qidi_sha"]:
            raise Stop("%s of release %s is not QIDI's %s (sha256 %s); "
                       "refusing" % (hf["qidi"], tag, hf["name"],
                                     files[hf["qidi"]][1]))
    return tag, files


# ------------------------------------------------------ image analysis

def image_product_string(data):
    """The Box's USB product string, stored UTF-16LE in the image."""
    found = []
    for m in re.finditer(rb"(?:[\x20-\x7e]\x00){6,}", data):
        s = m.group().decode("utf-16-le")
        if "QIDI" in s and "BOX" in s:
            found.append(s)
    if len(found) != 1:
        raise Stop("expected one USB product string in the image, found %d: "
                   "%r" % (len(found), found))
    return found[0]


def image_build_versions(data):
    """build_versions of the Klipper data dictionary embedded in the image.

    Found the way box_flash.py finds it: a zlib stream that inflates to the
    end of its stream into a JSON object with "config" and "commands".  The
    build note in it (e.g. "note: qidi-box-fixes-6") is what tells one of our
    builds from another; the dictionary's "version" and the USB product
    string can stay the same across builds.
    """
    found = []
    for off in range(len(data) - 1):
        cmf, flg = data[off], data[off + 1]
        if cmf != 0x78 or ((cmf << 8) | flg) % 31:
            continue
        d = zlib.decompressobj()
        try:
            text = d.decompress(data[off:])
        except zlib.error:
            continue
        if not d.eof:
            continue
        try:
            doc = json.loads(text.decode("utf-8"))
        except (UnicodeDecodeError, ValueError):
            continue
        if (isinstance(doc, dict) and isinstance(doc.get("config"), dict)
                and isinstance(doc.get("commands"), dict)):
            found.append(doc.get("build_versions"))
    if len(found) != 1 or not found[0]:
        raise Stop("expected one Klipper dictionary with build_versions in "
                   "the image, found %d" % len(found))
    return found[0]


def live_build_versions(pr, sections):
    """{section: mcu_build_versions} as Moonraker reports them right now.

    Empty when klippy is not ready; the caller then treats the Boxes as not
    current, which can only lead to a flash, never to skipping one."""
    q = "&".join("mcu%%20%s" % s for s in sections)
    status, out, _ = pr.run("curl -s --max-time 10 '%s/printer/objects/"
                            "query?%s'" % (MOONRAKER, q))
    try:
        st = json.loads(out)["result"]["status"]
        return {s: st["mcu %s" % s].get("mcu_build_versions")
                for s in sections}
    except (ValueError, KeyError, TypeError, AttributeError):
        return {}


def product_base(product):
    """The part qidiclient's std::stoi reads: everything before a '-'."""
    return product.split("-", 1)[0]


def parse_box_link(name):
    """usb-Klipper_<product>_<chipserial>-if00 -> (product, chipserial)."""
    if not name.startswith("usb-Klipper_") or not name.endswith("-if00"):
        return None
    body = name[len("usb-Klipper_"):-len("-if00")]
    if "_" not in body:
        return None
    product, serial = body.rsplit("_", 1)
    return product, serial


# --------------------------------------------------------------- SSH

class Printer:
    def __init__(self, ip, user, password):
        self.ip = ip
        self.user = user
        self.password = password
        self.client = None

    def connect(self):
        import paramiko
        c = paramiko.SSHClient()
        kh = os.path.join(config_dir(), "known_hosts")
        private_mkdir(config_dir())
        if os.path.exists(kh):
            c.load_host_keys(kh)

        new_key = []

        class FirstUse(paramiko.MissingHostKeyPolicy):
            # Trust on first use only: a key that is already known and has
            # changed is refused by paramiko before this is consulted.  The
            # key is written to known_hosts only once a login succeeds, so a
            # mistyped IP leaves nothing behind.
            def missing_host_key(self, client, hostname, key):
                client.get_host_keys().add(hostname, key.get_name(), key)
                new_key.append(key)

        c.set_missing_host_key_policy(FirstUse())
        try:
            c.connect(self.ip, username=self.user, password=self.password,
                      timeout=15, allow_agent=False, look_for_keys=False)
        except paramiko.BadHostKeyException:
            c.close()
            raise Stop("the printer's SSH host key has changed since the "
                       "first connection; refusing.  If the printer was "
                       "reinstalled, run with --forget and try again")
        except paramiko.AuthenticationException:
            c.close()
            raise LoginRefused("the printer refused the login %s"
                               % self.user)
        except (paramiko.SSHException, OSError) as e:
            c.close()
            raise Stop("cannot connect to %s over SSH: %s" % (self.ip, e))
        if new_key:
            try:
                c.save_host_keys(kh)
                if os.name != "nt":
                    os.chmod(kh, 0o600)
            except OSError as e:
                c.close()
                raise Stop("cannot store the printer's host key in %s: %s"
                           % (kh, e))
            say("Printer host key stored on first login (%s %s)"
                % (new_key[0].get_name(), new_key[0].get_fingerprint().hex()))
        # The release download and the questions leave the session idle.
        c.get_transport().set_keepalive(30)
        self.client = c

    def reconnect(self):
        try:
            if self.client is not None:
                self.client.close()
        except Exception:
            pass
        self.connect()

    def run(self, cmd, stdin_text=None, timeout=120):
        """Run a shell command; returns (exit status, stdout, stderr)."""
        note("$ " + cmd)
        # Every SSH failure becomes a Stop, so the callers' recovery paths
        # (which catch Stop) always run instead of dying with a traceback.
        try:
            stdin, stdout, stderr = self.client.exec_command(cmd,
                                                             timeout=timeout)
            if stdin_text is not None:
                stdin.write(stdin_text)
                stdin.flush()
            stdin.channel.shutdown_write()
            out = stdout.read().decode("utf-8", "replace")
            err = stderr.read().decode("utf-8", "replace")
            status = stdout.channel.recv_exit_status()
        except (Exception,) as e:
            raise Stop("SSH command failed (%s): %s" % (cmd.split()[0], e))
        if out.strip():
            note(out.rstrip())
        if err.strip():
            note("stderr: " + err.rstrip())
        return status, out, err

    def sudo(self, cmd, timeout=120):
        return self.run("sudo -S -p '' sh -c %s" % shlex.quote(cmd),
                        stdin_text=self.password + "\n", timeout=timeout)

    def put(self, local, remote):
        try:
            sftp = self.client.open_sftp()
            try:
                sftp.put(local, remote)
            finally:
                sftp.close()
        except Exception as e:
            raise Stop("could not upload %s: %s" % (remote, e))

    def get(self, remote, local):
        try:
            sftp = self.client.open_sftp()
            try:
                sftp.get(remote, local)
            finally:
                sftp.close()
        except Exception as e:
            raise Stop("could not download %s: %s" % (remote, e))

    def write(self, remote, text):
        try:
            sftp = self.client.open_sftp()
            try:
                with sftp.open(remote, "w") as f:
                    f.write(text)
            finally:
                sftp.close()
        except Exception as e:
            raise Stop("could not write %s: %s" % (remote, e))


# ----------------------------------------------------------- the steps

def safety_gate(pr):
    """None when the printer is idle, else the reason it is not."""
    q = ("curl -s --max-time 10 '%s/printer/objects/query?print_stats"
         "&idle_timeout&virtual_sdcard'" % MOONRAKER)
    status, out, _ = pr.run(q)
    if status != 0 or not out.strip():
        return "Moonraker did not answer, so the print state is unknown"
    try:
        st = json.loads(out)["result"]["status"]
        state = st["print_stats"]["state"]
        idle = st["idle_timeout"]["state"]
        active = st["virtual_sdcard"]["is_active"]
    except (ValueError, KeyError, TypeError):
        return "Moonraker's answer could not be read, so the print state " \
               "is unknown"
    if state == "printing":
        return "a print is running"
    if state == "paused":
        return "a print is paused"
    if idle == "Printing":
        return "the printer is busy running a job (idle_timeout: Printing)"
    if active:
        return "a print file is active on the printer"
    return None


def read_box_cfg(pr):
    status, text, _ = pr.run("cat %s" % shlex.quote(BOX_CFG))
    if status != 0:
        raise Stop("cannot read %s on the printer" % BOX_CFG)
    return text


def cfg_serials(text):
    """{section: (line index, link name, chip serial)} for the Box mcus.

    Every [mcu mcu_boxN] section must carry a by-id Klipper Box serial line;
    one that does not is a Stop, never silently left out."""
    lines = text.split("\n")
    out = {}
    headers = []
    section = None
    for i, line in enumerate(lines):
        m = re.match(r"^\[mcu (mcu_box\d+)\]\s*$", line.rstrip("\r"))
        if m:
            section = m.group(1)
            headers.append(section)
            continue
        if line.startswith("["):
            section = None
            continue
        m = re.match(r"^serial:\s*%s/(\S+)\s*$" % re.escape(BYID), line)
        if section and m:
            parsed = parse_box_link(m.group(1))
            if parsed is None:
                raise Stop("box.cfg [mcu %s] serial line is not a Klipper "
                           "Box link: %s" % (section, line))
            out[section] = (i, m.group(1), parsed[1])
    for section in headers:
        if section not in out:
            raise Stop("box.cfg [mcu %s] has no %s/usb-Klipper_... serial "
                       "line; not touching a box.cfg laid out otherwise"
                       % (section, BYID))
    return out


def box_number(section):
    """mcu_box12 -> 12."""
    return int(section[len("mcu_box"):])


def list_links(pr):
    status, out, _ = pr.run("ls -1 %s" % BYID)
    if status != 0:
        raise Stop("cannot list %s on the printer" % BYID)
    return [n for n in out.split() if n]


def box_links(names):
    """{chip serial: (link name, product)} of the Klipper Box links only."""
    out = {}
    for n in names:
        if not n.startswith(BOX_LINK_PREFIX):
            continue    # the mainboard and anything else are never touched
        parsed = parse_box_link(n)
        if parsed:
            out[parsed[1]] = (n, parsed[0])
    return out


def boot_links(names):
    """A Box sitting in its bootloader: box_flash.py's BOOT_PATTERNS."""
    return [n for n in names
            if any(fnmatch.fnmatchcase(n, p) for p in BOOT_PATTERNS)]


def resolve_remote_paths(pr):
    global BOX_CFG, REMOTE_DIR, HOST_HOME, HOST_PYTHON
    status, out, _ = pr.run('printf %s "$HOME"')
    home = out.strip()
    if status != 0 or not home.startswith("/"):
        raise Stop("cannot determine the printer user's home directory")
    BOX_CFG = "%s/%s" % (home, BOX_CFG_REL)
    REMOTE_DIR = "%s/qidi-box-update" % home
    HOST_HOME = home
    HOST_PYTHON = "%s/%s" % (home, HOST_PYTHON_REL)


def install_box_cfg(pr, source):
    """Replace box.cfg with the printer-side file 'source'.

    box.cfg belongs to root, so this runs under sudo.  The new content goes
    to box.cfg.new in the same directory, takes box.cfg's owner and mode,
    and is renamed over it, so box.cfg is never seen half written."""
    cfg = shlex.quote(BOX_CFG)
    new = shlex.quote(BOX_CFG + ".new")
    status, _, err = pr.sudo(
        "cat %s > %s && chown --reference=%s %s && chmod --reference=%s %s "
        "&& mv -f %s %s" % (shlex.quote(source), new, cfg, new, cfg, new,
                            new, cfg))
    if status != 0:
        raise Stop("could not replace box.cfg: %s" % err.strip())


def repoint_cfg(pr, text, partial=False):
    """Point each Box serial line at the by-id link with its chip serial.

    Returns (changed, missing).  With partial, a section whose chip is not
    on USB as a Klipper Box keeps its line and is listed in missing - the
    mixed case after a failed flash, where the Box that did flash must still
    be re-pointed; without it that is a Stop.  Line endings are kept."""
    if "\ufffd" in text:
        raise Stop("box.cfg contains bytes that are not UTF-8; not "
                   "rewriting it")
    cfg = cfg_serials(text)
    boxes = box_links(list_links(pr))
    known = {s for (_, _, s) in cfg.values()}
    for serial, (name, _) in boxes.items():
        if serial not in known:
            raise Stop("Box link %s belongs to no [mcu mcu_boxN] section of "
                       "box.cfg" % name)
    lines = text.split("\n")
    changed, missing = [], []
    for section, (i, old, serial) in sorted(cfg.items()):
        if serial not in boxes:
            if not partial:
                raise Stop("box.cfg [mcu %s] names chip %s, and no Box with "
                           "that chip is on USB" % (section, serial))
            missing.append(section)
            continue
        new = boxes[serial][0]
        if new != old:
            eol = "\r" if lines[i].endswith("\r") else ""
            lines[i] = "serial: %s/%s%s" % (BYID, new, eol)
            changed.append("%s: %s" % (section, new))
    if changed:
        tmp = REMOTE_DIR + "/box.cfg.new"
        pr.write(tmp, "\n".join(lines))
        install_box_cfg(pr, tmp)
    return changed, missing


def start_services(pr):
    """Start each service in order; one failing does not stop the others.
    Returns True when all of them started."""
    ok = True
    for svc in SERVICES_START:
        try:
            status, _, err = pr.sudo("systemctl start %s" % svc)
        except Stop as e:
            status, err = 1, str(e)
        if status != 0:
            ok = False
            say("  could not start %s: %s" % (svc, err.strip()))
        else:
            say("  started %s" % svc)
        time.sleep(2)
    return ok


def wait_ready(pr, limit=180):
    end = time.time() + limit
    last = None
    while time.time() < end:
        status, out, _ = pr.run("curl -s --max-time 5 %s/printer/info"
                                % MOONRAKER)
        try:
            last = json.loads(out)["result"]["state"]
            if last == "ready":
                return True, last
        except (ValueError, KeyError, TypeError):
            pass
        time.sleep(5)
    return False, last


def flash_one(pr, section, port_arg, port, image_remote, flasher_remote,
              local_dir):
    """Flash one Box detached from the SSH session and wait for it."""
    stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
    log_remote = "%s/box_flash-%s-%s.log" % (REMOTE_DIR, section, stamp)
    done = log_remote + ".exit"
    cmd = ("cd %s && setsid nohup sh -c %s </dev/null >/dev/null 2>&1 & "
           "echo started" % (REMOTE_DIR, shlex.quote(
               "python3 -I %s %s %s --image %s --log %s; echo $? > %s"
               % (flasher_remote, port_arg, port, image_remote, log_remote,
                  done))))
    status, _, err = pr.sudo(cmd)
    if status != 0:
        raise Stop("could not start box_flash.py for %s: %s"
                   % (section, err.strip()))
    say("  %s: flashing through %s %s (log %s)"
        % (section, port_arg, port, log_remote))
    end = time.time() + 600
    exit_code = None
    while time.time() < end:
        time.sleep(5)
        try:
            st, out, _ = pr.run("cat %s 2>/dev/null" % done, timeout=30)
        except Stop:
            say("  connection lost while %s flashes; reconnecting" % section)
            try:
                pr.reconnect()
            except Stop:
                pass
            continue
        if st == 0 and out.strip():
            try:
                exit_code = int(out.strip())
            except ValueError:
                raise Stop("%s: unreadable exit status %r from box_flash.py"
                           % (section, out.strip()))
            break
    local_log = os.path.join(local_dir, os.path.basename(log_remote))
    try:
        pr.sudo("chmod a+r %s" % log_remote)
        pr.get(log_remote, local_log)
        say("  %s: flasher log saved to %s" % (section, local_log))
    except Exception as e:
        say("  %s: could not fetch the flasher log: %s" % (section, e))
        local_log = None
    if exit_code is None:
        raise Stop("box_flash.py for %s did not report an end within 10 "
                   "minutes" % section)
    result = None
    if local_log:
        with open(local_log, encoding="utf-8", errors="replace") as f:
            for line in f:
                if "RESULT post-flash check:" in line:
                    result = line.split("RESULT post-flash check:", 1)[1]
                    result = result.strip()
    # Both must hold: box_flash.py returns the flash code, and its
    # post-flash check is report-only, so exit 0 can come with MISMATCH.
    if exit_code != 0 or result != "MATCH":
        raise Stop("%s: box_flash.py exit status %d, post-flash check %r"
                   % (section, exit_code, result))
    say("  %s: flashed, post-flash check MATCH" % section)


def flasher_running(pr):
    """True when a box_flash.py started by this tool is still running, or
    when that cannot be determined (an unknown answer must not lead to the
    services being started under a running flash)."""
    # "[b]ox_flash.py" matches box_flash.py but not this shell's own command
    # line, which holds the pattern with its brackets.
    pattern = "%s/[b]%s" % (REMOTE_DIR, FLASHER_ASSET[1:])
    try:
        status, out, _ = pr.run("pgrep -f '%s'; echo rc=$?" % pattern,
                                timeout=30)
    except Stop:
        return True
    rc = out.strip().rsplit("rc=", 1)[-1] if "rc=" in out else ""
    if rc == "1":
        return False        # pgrep: no process matched
    return True             # matched, or pgrep failed: assume running


def recover(pr, backup, flashing, flashed=False):
    """Put the printer back into service after a failed or interrupted step.

    Never raises Stop: every step is tried and reported.  The services are
    NOT started while a box_flash.py may still be running, because
    qidi-client re-flashes Boxes on its own and must not meet a Box
    mid-flash.  'flashed' says a flash has already run, so the recovery
    route for a Box that did not come back is printed as well."""
    say("Putting the printer back into service")
    try:
        pr.reconnect()
    except Stop as e:
        say("  cannot reach the printer again (%s).  Its services may be "
            "stopped.  On the printer, first check that 'pgrep -f "
            "box_flash.py' prints nothing, then run:\n"
            "  sudo systemctl start qidi-client moonraker klipper" % e)
        if flashing or flashed:
            say(recovery_text(IMAGE_ASSET))
        return
    if flashing and flasher_running(pr):
        say("  box_flash.py is still running (or its state is unknown), so "
            "the services are left stopped.  Do not power off the printer "
            "or unplug a Box.  When 'pgrep -f box_flash.py' prints nothing, "
            "run qidi-box-update again, or start them by hand:\n"
            "  sudo systemctl start qidi-client moonraker klipper")
        say(recovery_text(IMAGE_ASSET))
        return
    time.sleep(5)
    try:
        changed, missing = repoint_cfg(pr, read_box_cfg(pr), partial=True)
        say("  box.cfg re-pointed to the Boxes now on USB: %s"
            % (", ".join(changed) or "no change needed"))
        for section in missing:
            say("  %s is not on USB as a Klipper Box; its serial line was "
                "left as it was" % section)
    except Stop as e:
        try:
            install_box_cfg(pr, backup)
            say("  box.cfg could not be re-pointed (%s); the backup was "
                "restored" % e)
        except Stop as e2:
            say("  box.cfg could not be re-pointed (%s) nor restored (%s)"
                % (e, e2))
    if not start_services(pr):
        say("  not every service started; on the printer run:\n"
            "  sudo systemctl start qidi-client moonraker klipper")
    if flashing or flashed:
        say(recovery_text(IMAGE_ASSET))


def recovery_text(image):
    return ("Recovery for a Box that does not come back: on the printer, with "
            "the services stopped, run\n"
            "  sudo python3 -I %s/box_flash.py --boot-port "
            "/dev/serial/by-id/<bootloader link> --image %s/%s\n"
            "or use an SWD probe.  QIDI's own image for the Box is "
            "%s/QD_MAX4_BOX_*.bin."
            % (REMOTE_DIR, REMOTE_DIR, image, QIDI_UPDATE_DIR))


# ----------------------------------------------------- printer host fix

def klippy_state(pr):
    """Klipper's state as Moonraker reports it, or None when unknown."""
    status, out, _ = pr.run("curl -s --max-time 5 %s/printer/info" % MOONRAKER)
    try:
        return json.loads(out)["result"]["state"]
    except (ValueError, KeyError, TypeError):
        return None


def host_path(hf):
    """Where the host file hf lives on the printer."""
    return "%s/%s" % (HOST_HOME, hf["rel"])


def host_state(pr, files, hf):
    """(state, live sha) of the printer's copy of the host file hf.

    fix: this release's fix; qidi: QIDI's original; older: an earlier
    published fix; other: a file this updater does not know; missing;
    unreadable: an "edits" file with a known sha256 that could not be
    fetched intact."""
    status, out, _ = pr.run("sha256sum %s" % shlex.quote(host_path(hf)))
    words = out.split()
    if status != 0 or not words or not re.match(r"^[0-9a-f]{64}$", words[0]):
        return "missing", None
    live = words[0]
    if "edits" in hf:
        if live not in (hf["qidi_sha"], hf["fix_sha"]):
            return "other", live
        try:
            made = make_edited(pr, hf, live)
        except Stop as e:
            say("  %s: could not read it from the printer (%s)"
                % (hf["name"], e))
            return "unreadable", live
        if not made:
            return "other", live
        files.update(made)
    if hf["fix"] in files and live == files[hf["fix"]][1]:
        return "fix", live
    if live == hf["qidi_sha"]:
        return "qidi", live
    if live in hf["known"]:
        return "older", live
    return "other", live


def apply_edits(data, edits):
    """data with every (old, new) replaced, or None unless each old occurs
    exactly once."""
    for old, new in edits:
        if data.count(old) != 1:
            return None
        data = data.replace(old, new)
    return data


def make_edited(pr, hf, live):
    """Fetch the printer's copy of the "edits" entry hf (sha256 live, which
    is its qidi_sha or fix_sha) and make both versions from it in the cache.
    Returns {fix name: (path, sha, data), qidi name: ...}, or None when the
    edits do not give exactly the other version."""
    dest = os.path.join(cache_dir(), "printer")
    private_mkdir(dest)
    got = os.path.join(dest, "%s.live" % hf["name"])
    pr.get(host_path(hf), got)
    with open(got, "rb") as f:
        data = f.read()
    os.remove(got)
    if hashlib.sha256(data).hexdigest() != live:
        raise Stop("it changed while being read")
    if live == hf["qidi_sha"]:
        qidi, fix = data, apply_edits(data, hf["edits"])
    else:
        fix = data
        qidi = apply_edits(data, [(n, o) for o, n in hf["edits"]])
    if fix is None or qidi is None:
        return None
    out = {}
    for name, body, want in ((hf["fix"], fix, hf["fix_sha"]),
                             (hf["qidi"], qidi, hf["qidi_sha"])):
        digest = hashlib.sha256(body).hexdigest()
        if digest != want:
            return None
        path = os.path.join(dest, name)
        with open(path, "wb") as f:
            f.write(body)
        out[name] = (path, digest, body)
    return out


def host_states(pr, files):
    """[(entry, carried, state, live sha)] for every host file, in
    HOST_FIXES order.  Carried: the release has the file's fix and QIDI's
    original; an "edits" entry is always carried (the updater makes it)."""
    out = []
    for hf in HOST_FIXES:
        state, live = host_state(pr, files, hf)
        out.append((hf, "edits" in hf or hf["fix"] in files, state, live))
    return out


def host_label(state, live):
    return {
        "fix": "installed (this release)",
        "qidi": "not installed (QIDI's original)",
        "older": "an older version of the fix is installed",
        "other": "unknown version (sha256 %s), left alone" % live,
        "missing": "file not found, left alone",
        "unreadable": "could not be read from the printer, left alone",
    }[state]


GROUP_FLAG = {"host": "--host-fix", "purge": "--purge-fix"}


def choose_group(args, term, group, offered, dry_run):
    """Whether to install the group's files named in offered: from the
    flags (--yes, --<group>-fix, --no-<group>-fix), or asked once."""
    flag = GROUP_FLAG[group]
    if getattr(args, "no_%s_fix" % group):
        return False
    wanted = getattr(args, "%s_fix" % group)
    if not offered:
        if wanted:
            say("%s: already installed." % flag)
        return False
    if wanted or args.yes:
        return True
    if not term.ok:
        say("No terminal to ask on: the %s is %s; %s installs it."
            % (GROUP_TITLE[group].lower(),
               "left out of the dry run" if dry_run else "not installed",
               flag))
        return False
    if group == "host":
        a = term.ask("Install the printer host fix (%s)? (y/n)"
                     % ", ".join(offered), "y").lower()
    else:
        a = term.ask("Change the print-start purge to one 60 mm purge "
                     "(QIDI's macro purges 50 + 60 + 60 mm)? (y/n)",
                     "n").lower()
    return a in ("y", "yes")


def check_sudo(pr):
    status, _, _ = pr.run("sudo -n true")
    if status != 0:
        status, _, _ = pr.sudo("true")
    if status != 0:
        raise Stop("sudo does not accept this password on the printer; "
                   "nothing was changed")


def host_restore(pr, recs):
    """Put back every host file this step replaced, the last one first, and
    restart the services.  Never raises Stop; returns (failed, ready): the
    names of the files whose old version is not in place, and whether
    Klipper reported ready afterwards."""
    say("Putting the printer back as it was")
    todo = [r for r in reversed(recs) if r["replaced"]]
    try:
        pr.reconnect()
    except Stop as e:
        say("  cannot reach the printer again (%s).  On the printer run:\n"
            "  %ssudo systemctl restart klipper moonraker qidi-client"
            % (e, "".join("cp %s %s && " % (r["backup"], r["path"])
                          for r in todo)))
        return [r["hf"]["name"] for r in todo], False
    failed = []
    for r in todo:
        new = r["path"] + ".new"
        try:
            status, out, err = pr.run(
                "{ cp %s %s && chmod --reference=%s %s && mv -f %s %s; } || "
                "{ rm -f %s; false; }; sha256sum %s" % tuple(
                    shlex.quote(x) for x in (r["backup"], new, r["backup"],
                                             new, new, r["path"], new,
                                             r["path"])))
            if status != 0 or out.split()[:1] != [r["live"]]:
                raise Stop(err.strip() or "the restored file has a different "
                           "sha256")
            say("  %s restored from %s" % (r["hf"]["name"], r["backup"]))
        except Stop as e:
            failed.append(r["hf"]["name"])
            say("  could not restore %s (%s).  On the printer run: cp %s %s"
                % (r["hf"]["name"], e, r["backup"], r["path"]))
    try:
        pr.sudo("systemctl stop %s" % " ".join(SERVICES_STOP))
    except Stop:
        pass
    if not start_services(pr):
        say("  not every service started; on the printer run:\n"
            "  sudo systemctl start qidi-client moonraker klipper")
        return failed, False
    ready, state = wait_ready(pr)
    say("  Klipper %s" % ("is ready" if ready else
                          "did not report ready (last state %r)" % state))
    return failed, ready


def host_step(pr, action, items, tag):
    """Replace host files on the printer and restart the services once.
    items: [(entry, source path, source sha, live sha)] in HOST_FIXES order;
    action 'install' (the fixes) or 'revert' (QIDI's originals).

    Refused unless the printer is idle, Klipper is ready and no box_flash.py
    runs, so a failure afterwards can only be this step's own; then every
    file already replaced is put back.  Each upload is checked by sha256,
    and, for a "python" file, compiled and executed as a module with the
    printer's own Klipper Python (the host files import only the standard
    library) before anything
    changes."""
    reason = safety_gate(pr)
    if reason:
        raise Stop("not touching the printer: %s" % reason)
    state = klippy_state(pr)
    if state != "ready":
        raise Stop("Klipper is not ready (state %r); the host files are only "
                   "changed on a ready printer, so that a failure afterwards "
                   "is known to be the change's own" % state)
    if flasher_running(pr):
        raise Stop("a box_flash.py is running on the printer, or its state is "
                   "unknown; not restarting anything")
    check_sudo(pr)
    pr.run("mkdir -p %s" % shlex.quote(REMOTE_DIR))
    stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
    check = ("import sys; p = sys.argv[1]; "
             "c = compile(open(p, 'rb').read(), p, 'exec'); "
             "exec(c, {'__name__': 'host_fix_check', '__file__': p})")
    recs = []
    uploads = []
    try:
        for hf, src_path, src_sha, live_sha in items:
            up = "%s/%s" % (REMOTE_DIR, os.path.basename(src_path))
            uploads.append(up)
            pr.put(src_path, up)
            status, out, _ = pr.run("sha256sum %s" % shlex.quote(up))
            if status != 0 or out.split()[:1] != [src_sha]:
                raise Stop("%s arrived on the printer with a different "
                           "sha256; nothing was changed" % up)
            if hf["check"] == "python":
                status, _, err = pr.run("test -x %s && %s -c %s %s" % (
                    shlex.quote(HOST_PYTHON), shlex.quote(HOST_PYTHON),
                    shlex.quote(check), shlex.quote(up)))
                if status != 0:
                    raise Stop("%s does not load with the printer's Klipper "
                               "Python %s (%s); nothing was changed"
                               % (up, HOST_PYTHON,
                                  err.strip()[-300:] or "not found"))
            path = host_path(hf)
            backup = "%s/%s.before-%s-%s" % (REMOTE_DIR, hf["name"], tag,
                                             stamp)
            status, out, _ = pr.run("cp -p %s %s && sha256sum %s" % (
                shlex.quote(path), shlex.quote(backup), shlex.quote(backup)))
            if status != 0 or out.split()[:1] != [live_sha]:
                raise Stop("could not back up %s; nothing was changed"
                           % hf["name"])
            say("%s backed up to %s" % (hf["name"], backup))
            recs.append({"hf": hf, "path": path, "up": up, "sha": src_sha,
                         "backup": backup, "live": live_sha,
                         "replaced": False})
        reason = safety_gate(pr)
        if reason:
            raise Stop("not touching the printer: %s (seen just before "
                       "stopping the services).  Nothing was changed" % reason)

        phase = "stopping the services"
        try:
            say("Stopping %s" % " ".join(SERVICES_STOP))
            status, _, err = pr.sudo("systemctl stop %s"
                                     % " ".join(SERVICES_STOP))
            if status != 0:
                raise Stop("could not stop the services (%s)" % err.strip())
            for r in recs:
                name = r["hf"]["name"]
                new = r["path"] + ".new"
                phase = "replacing %s" % name
                # Counted as replaced before the command: if the connection
                # drops mid-way, putting the backup back over an unchanged
                # file is harmless.
                r["replaced"] = True
                status, _, err = pr.run(
                    "{ cp %s %s && chmod --reference=%s %s && mv -f %s %s; } "
                    "|| { rm -f %s; false; }" % tuple(
                        shlex.quote(x) for x in (r["up"], new, r["path"], new,
                                                 new, r["path"], new)))
                if status != 0:
                    raise Stop("could not replace %s (%s)"
                               % (name, err.strip()))
                status, out, _ = pr.run("sha256sum %s"
                                        % shlex.quote(r["path"]))
                if status != 0 or out.split()[:1] != [r["sha"]]:
                    raise Stop("%s has a different sha256 after the "
                               "replacement" % name)
                say("%s replaced (%s)" % (name, "the fix" if action ==
                                          "install" else "QIDI's original"))
            phase = "starting the services"
            say("Starting %s" % " ".join(SERVICES_START))
            if not start_services(pr):
                raise Stop("not every service started")
            ready, state = wait_ready(pr)
            if not ready:
                raise Stop("Klipper did not report ready within 3 minutes "
                           "after the change (last state %r)" % state)
        except (Stop, KeyboardInterrupt) as e:
            say("FAILED while %s: %s" % (phase, e if isinstance(e, Stop)
                                         else "interrupted"))
            failed, ready = host_restore(pr, recs)
            if isinstance(e, KeyboardInterrupt):
                raise
            if failed:
                raise Stop("the old %s could not be put back; run the "
                           "command shown above on the printer"
                           % " and ".join(failed))
            raise Stop("the host %s not changed; %s" % (
                "files were" if len(recs) > 1 else "file was",
                "the printer is ready on the files it had before" if ready
                else "the old files are back, but Klipper did not report "
                "ready: check the printer's screen"))
    finally:
        if uploads:
            try:
                pr.run("rm -f %s" % " ".join(shlex.quote(u) for u in uploads))
            except BaseException:
                # Never replaces the step's own result or error: a failed
                # or interrupted cleanup only leaves the uploads behind.
                pass


def revert_host(pr, args, tag, files, reason, groups):
    """--revert-host-fix / --revert-purge-fix: put QIDI's original back for
    every file of the chosen groups that the release (or, for an "edits"
    entry, the updater) carries and the printer has a version of the fix
    of.  All of them in one step, one restart."""
    states = [x for x in host_states(pr, files) if x[0]["group"] in groups]
    if "host" in groups and not any(
            carried for hf, carried, _, _ in states if hf["group"] == "host"):
        msg = ("release %s does not carry QIDI's host files; give a "
               "release that has the host fix with --tag" % tag)
        if "purge" not in groups:
            raise Stop(msg)
        # The purge change is the updater's own: it is still put back.
        say("--revert-host-fix: %s.  The purge change is still put back."
            % msg)
        states = [x for x in states if x[0]["group"] != "host"]
    items = []
    unknown = []
    for hf, carried, state, live in states:
        title = GROUP_TITLE[hf["group"]]
        if not carried:
            say("%s (%s): release %s does not carry it; it stays as it is"
                % (title, hf["name"], tag))
            continue
        say("%s (%s): %s" % (title, hf["name"], host_label(state, live)))
        if state in ("fix", "older"):
            path, sha, _ = files[hf["qidi"]]
            items.append((hf, path, sha, live))
        elif state in ("other", "missing", "unreadable"):
            unknown.append(hf["name"])
    if not items:
        if unknown:
            raise Stop("the printer's %s %s not a version this updater "
                       "installs; not touching %s"
                       % (" and ".join(unknown),
                          "is" if len(unknown) == 1 else "are",
                          "it" if len(unknown) == 1 else "them"))
        say("QIDI's original is already in place.  Nothing to do.")
        return 0
    names = " and ".join(hf["name"] for hf, _, _, _ in items)
    if unknown:
        say("Left alone (not a version this updater installs): %s"
            % ", ".join(unknown))
    if reason and not args.dry_run:
        raise Stop("not touching the printer: %s.  Run again when it is "
                   "idle" % reason)
    if args.dry_run:
        say("Would put QIDI's %s back and restart the services." % names)
        say("Dry run: nothing was stopped, uploaded or replaced.")
        return 0
    host_step(pr, "revert", items, tag)
    say("Klipper is ready.  %s %s QIDI's original again."
        % (names, "is" if len(items) == 1 else "are"))
    return 0


# --------------------------------------------------------------- main

def login(args, term):
    """Log in to the printer; return (printer, ip, user, password, source).

    Tried in order, each a real SSH login, the first accepted wins: the
    password in the environment (alone: unattended use never prompts), else
    the saved login for this IP and user, then QIDI's default login, then
    user and password asked up to three times.  Only a refused login moves
    on; an unreachable printer or a changed host key stops at once."""
    cfg = load_config()
    env_pw = os.environ.get(PASSWORD_ENV)
    ip = args.ip or cfg.get("ip")
    if not ip:
        if env_pw or not term.ok:
            raise Stop("no printer IP address saved; pass --ip")
        ip = term.ask("Printer IP address")
        if not ip:
            raise Stop("the printer's IP address is needed")
    saved_user = cfg.get("user") if cfg.get("ip") == ip else None
    if env_pw:
        attempts = [(args.user or saved_user or DEFAULT_USER, env_pw, "env")]
    else:
        attempts = []
        if saved_user and args.user in (None, saved_user):
            pw = saved_password(cfg)
            if pw:
                attempts.append((saved_user, pw, "saved"))
        attempts.append((args.user or DEFAULT_USER, DEFAULT_PASSWORD,
                         "default"))
    tried = set()
    what = {"env": "password from %s" % PASSWORD_ENV, "saved": "saved login",
            "default": "QIDI's default login", "typed": "login as typed"}

    def attempt(user, password, source):
        if (user, password) in tried:
            say("That login was already refused.")
            return None
        tried.add((user, password))
        say("Logging in to %s@%s (%s)" % (user, ip, what[source]))
        pr = Printer(ip, user, password)
        try:
            pr.connect()
            return pr
        except LoginRefused as e:
            say("  %s" % e)
            time.sleep(1)
            return None

    for user, password, source in attempts:
        pr = attempt(user, password, source)
        if pr:
            return pr, ip, user, password, source
    if env_pw:
        raise Stop("the printer refused the password from %s" % PASSWORD_ENV)
    if not term.ok:
        raise Stop("the printer refused the login and there is no terminal "
                   "to ask on; pass --user and set %s" % PASSWORD_ENV)
    for _ in range(3):
        user = term.ask("SSH user name", args.user or DEFAULT_USER)
        password = term.secret("SSH password for %s@%s" % (user, ip))
        if user and password:
            pr = attempt(user, password, "typed")
            if pr:
                return pr, ip, user, password, "typed"
    raise Stop("the printer refused every login tried")


def parse_choice(answer, numbers):
    """The set of Box numbers an answer names, or None when it is not valid.

    "" or "a"/"all" is every Box; otherwise numbers separated by commas or
    spaces, each one listed."""
    a = answer.strip().lower()
    if a in ("", "a", "all"):
        return set(numbers)
    picked = set()
    for part in re.split(r"[,\s]+", re.sub(r"(?:mcu_)?box\s*", "", a)):
        if not part:
            continue
        if not part.isdigit() or int(part) not in numbers:
            return None
        picked.add(int(part))
    return picked or None


def choose_boxes(args, term, numbers, dry_run):
    """Which Box numbers to update: from --all / --box, or asked."""
    if args.all and args.box:
        raise Stop("give either --all or --box, not both")
    if args.box:
        picked = set()
        for b in args.box:
            n = b.lower()
            for prefix in ("mcu_box", "box"):
                if n.startswith(prefix):
                    n = n[len(prefix):]
                    break
            if not n.isdigit() or int(n) not in numbers:
                raise Stop("--box %s: this printer has no such Box (it has "
                           "%s)" % (b, ", ".join("box %d" % x
                                                 for x in numbers)))
            picked.add(int(n))
        return picked
    if args.all:
        return set(numbers)
    if not term.ok:
        if dry_run:
            say("No terminal to ask on: the dry run plans every Box.")
            return set(numbers)
        raise Stop("no terminal to ask which Boxes to update; pass --all or "
                   "--box N")
    if len(numbers) == 1:
        a = term.ask("Update box %d? (y/n)" % numbers[0], "y").lower()
        return set(numbers) if a in ("y", "yes") else set()
    for _ in range(3):
        a = term.ask("Update which Boxes? a = all, or the numbers, e.g. %d"
                     % numbers[-1], "a")
        picked = parse_choice(a, numbers)
        if picked is not None:
            return picked
        say("Not understood: %r.  Answer a, or Box numbers from the list."
            % a)
    raise Stop("no valid answer to which Boxes to update")


def wait_links(pr, chips, limit=LINK_WAIT):
    """Wait until every chip in chips is on USB as a Klipper Box."""
    end = time.time() + limit
    while True:
        if chips <= set(box_links(list_links(pr))):
            return True
        if time.time() >= end:
            return False
        time.sleep(3)


def run(args):
    term = Terminal()
    reverts = [g for g in GROUPS if getattr(args, "revert_%s_fix" % g)]
    if reverts:
        clash = [f for f, on in (("--yes", args.yes), ("--box", args.box),
                                 ("--all", args.all), ("--force", args.force),
                                 ("--host-fix", args.host_fix),
                                 ("--purge-fix", args.purge_fix)) if on]
        if clash:
            raise Stop("%s only put%s QIDI's files back; %s cannot go with "
                       "%s" % (" and ".join("--revert-%s-fix" % g
                                            for g in reverts),
                               "s" if len(reverts) == 1 else "",
                               "it" if len(reverts) == 1 else "they",
                               ", ".join(clash)))
    if args.yes:
        # Never asks: with no terminal, login uses --ip or the saved IP and
        # the environment, saved or default password, and every choice
        # comes from --yes.
        term.ok = False
    # Everything the updater learns about the Boxes comes from the printer,
    # so it logs in first; a refused login stops before any download.
    pr, ip, user, password, source = login(args, term)
    resolve_remote_paths(pr)
    # A password from the environment is for unattended use and is not
    # written anywhere.  A typed one is saved, as asked.  QIDI's default is
    # not saved (it is tried again anyway): only the IP and user are.
    cfg = load_config()
    if source == "typed":
        where = save_config(ip, user, password)
        say("Login saved.  Password stored in %s" % where)
    elif source == "default" and (
            not cfg.get("ip")
            or ((cfg.get("ip"), cfg.get("user")) == (ip, user)
                and saved_password(cfg))):
        # Saved when nothing is saved yet, or when the saved password for
        # this same login was just refused; a one-off --ip or --user does
        # not replace another saved login.
        save_config(ip, user, None)
        say("IP address and user saved; QIDI's default password is not "
            "stored")

    tag, files = download_release(args.tag)
    image_path, image_sha, image_data = files[IMAGE_ASSET]
    flasher_path, flasher_sha, _ = files[FLASHER_ASSET]
    product = image_product_string(image_data)
    build = image_build_versions(image_data)
    say("Image USB product string: %s" % product)
    say("Image build: %s" % build)

    reason = safety_gate(pr)
    if reason:
        say("Safety gate: %s - %s" % ("would refuse" if args.dry_run
                                      else "refuses", reason))
    else:
        say("Safety gate: the printer is idle")
    if reverts:
        return revert_host(pr, args, tag, files, reason, reverts)

    # The Boxes this printer has: the [mcu mcu_boxN] sections of box.cfg,
    # which the printer's own client writes from the USB names.
    text = read_box_cfg(pr)
    cfg = cfg_serials(text)
    if not cfg:
        raise Stop("box.cfg has no [mcu mcu_boxN] section: no Box is "
                   "configured on this printer")
    sections = sorted(cfg, key=box_number)
    names = list_links(pr)
    boxes = box_links(names)
    boots = boot_links(names)
    known = {s for (_, _, s) in cfg.values()}
    for serial, (name, _) in boxes.items():
        if serial not in known:
            raise Stop("Box link %s belongs to no section of box.cfg" % name)
    linked = [s for s in sections if cfg[s][2] in boxes]
    absent = [s for s in sections if s not in linked]
    live_builds = live_build_versions(pr, linked) if linked else {}
    current = set()
    say("Boxes on this printer:")
    for section in sections:
        serial = cfg[section][2]
        if section in linked:
            live = boxes[serial][1]
            lb = live_builds.get(section)
            m = re.search(r"note: (\S+)", lb or "")
            if live == product and lb == build:
                current.add(section)
            say("  box %d  chip %s  running %s, build %s%s"
                % (box_number(section), serial, live,
                   m.group(1) if m else "unknown (klippy not ready)",
                   "  (already this release)" if section in current else ""))
        else:
            say("  box %d  chip %s  not on USB as a Klipper Box"
                % (box_number(section), serial))
    if boots:
        say("Bootloader device on USB: %s" % ", ".join(boots))
    hstates = host_states(pr, files)
    for hf, carried, hstate, hlive in hstates:
        say("%s (%s): %s%s"
            % (GROUP_TITLE[hf["group"]], hf["name"],
               host_label(hstate, hlive),
               "" if carried or hstate == "missing"
               else "; release %s does not carry it" % tag))
    # Per group: offered are the files carried (by the release, or made by
    # the updater) that are QIDI's original or an older fix on this
    # printer, in HOST_FIXES order.  A file in any other state is left
    # alone.
    offered = {}
    carried_by = {}
    for group in GROUPS:
        carried_by[group] = [x for x in hstates
                             if x[1] and x[0]["group"] == group]
        offered[group] = [(hf, hlive)
                          for hf, _, hstate, hlive in carried_by[group]
                          if hstate in ("qidi", "older")]
        if getattr(args, "%s_fix" % group) and not offered[group] and not any(
                x[2] == "fix" for x in carried_by[group]):
            # Asked for explicitly (often unattended): installing nothing
            # when no file of it is in place is a failure, reported before
            # anything is changed.  Files left alone (other, missing) do not
            # count either way, so a run that installed what it could
            # repeats cleanly.  --yes asks for whatever can be installed,
            # so it never fails here.
            raise Stop("%s: the %s cannot be installed here (%s)"
                       % (GROUP_FLAG[group], GROUP_TITLE[group].lower(),
                          "release %s does not carry it" % tag
                          if not carried_by[group] else
                          "; ".join("%s: %s" % (hf["name"],
                                                host_label(st, lv))
                                    for hf, _, st, lv in carried_by[group])))

    # Klipper does not come up with a configured Box it cannot reach, and
    # box_flash.py refuses its normal path while a bootloader device is
    # present; so the only absent Box allowed is the one sitting in the
    # single bootloader device, and it must be among those flashed.
    if len(absent) > 1 or (absent and len(boots) != 1):
        raise Stop("%s not on USB as Klipper%s.  Plug in and power every "
                   "Box box.cfg names, or let the printer's client remove "
                   "the missing one from box.cfg, then run again"
                   % (", ".join("box %d" % box_number(s) for s in absent),
                      "" if not boots else
                      ", and %d bootloader device(s) present" % len(boots)))
    if boots and not absent:
        raise Stop("a bootloader device is on USB (%s) while every Box "
                   "answers as Klipper; box_flash.py refuses to flash "
                   "beside it.  Remove that device, then run again"
                   % ", ".join(boots))
    if reason and not args.dry_run:
        raise Stop("not touching the printer: %s.  Run again when it is "
                   "idle" % reason)

    if current == set(sections) and not args.force:
        say("Every Box already runs this build (--force flashes anyway).")
        chosen = []
    elif args.yes and not args.box:
        # Every Box that does not run this build yet (--force: every Box).
        chosen = [s for s in sections if args.force or s not in current]
    elif ((args.host_fix or args.purge_fix) and not term.ok
          and not args.box and not args.all):
        say("No terminal and neither --box nor --all: only %s %s "
            "considered." % (" and ".join(
                "the %s" % GROUP_TITLE[g].lower() for g in GROUPS
                if getattr(args, "%s_fix" % g)),
                "is" if not (args.host_fix and args.purge_fix) else "are"))
        chosen = []
    else:
        picked = choose_boxes(args, term, [box_number(s) for s in sections],
                              args.dry_run)
        chosen = [s for s in sections if box_number(s) in picked]
        if not chosen:
            say("No Box chosen.")
    # A Box is current only when it reports this image's exact build (its
    # build_versions, which carry the build note) and the same USB product
    # string; anything else, including "klippy not ready", is not current.
    if chosen and set(chosen) <= current and not args.force:
        say("%s already run%s this build (--force flashes anyway)."
            % (", ".join("box %d" % box_number(s) for s in chosen),
               "s" if len(chosen) == 1 else ""))
        chosen = []
    if chosen and absent and absent[0] not in chosen:
        raise Stop("box %d is not on USB and the bootloader device may be "
                   "it; choose box %d as well, or plug it back in"
                   % (box_number(absent[0]), box_number(absent[0])))
    plan = {}
    for section in chosen:
        if section in linked:
            link, live = boxes[cfg[section][2]]
            plan[section] = ("--klipper-port", "%s/%s" % (BYID, link), live)
        else:
            plan[section] = ("--boot-port", "%s/%s" % (BYID, boots[0]), None)
    order = sorted(chosen, key=lambda s: (plan[s][0] != "--boot-port",
                                          -box_number(s)))
    label = ", ".join("box %d" % box_number(s) for s in order)

    # qidiclient re-flashes a Box with QIDI's own image when the numbers it
    # reads from the product string change.  Refuse before anything stops.
    for section, (_, _, live) in plan.items():
        if live is not None and product_base(live) != product_base(product):
            raise Stop("box %d runs %s and the image is %s: the part before "
                       "'-' differs, and the printer's own client would then "
                       "replace the firmware with QIDI's.  Refusing"
                       % (box_number(section), live, product))

    # The files to install, in HOST_FIXES order: those of every group
    # wanted (asked once per group, or from the flags).
    wanted = [g for g in GROUPS
              if choose_group(args, term, g,
                              [hf["name"] for hf, _ in offered[g]],
                              args.dry_run)]
    install = [(hf, hlive) for hf, hlive in
               sorted((x for g in wanted for x in offered[g]),
                      key=lambda x: HOST_FIXES.index(x[0]))]
    if not order and not install:
        say("Nothing to do.")
        return 0

    if args.dry_run:
        for section in order:
            port_arg, port, _ = plan[section]
            say("Would flash box %d through %s %s"
                % (box_number(section), port_arg, port))
        for i, (hf, _) in enumerate(install):
            last = i == len(install) - 1
            say("Would install the %s: %s (sha256 %s) replaces %s%s"
                % (GROUP_TITLE[hf["group"]].lower(), hf["fix"],
                   files[hf["fix"]][1], host_path(hf),
                   "" if not last else ", then the services restart%s"
                   % (" once the Boxes are done" if order else "")))
        say("Dry run: nothing was stopped, uploaded, flashed or replaced.")
        return 0

    if order:
        flash_boxes(pr, order, plan, cfg, known, tag, product, label,
                    image_path, image_sha, flasher_path, flasher_sha)
    if install:
        # Its own step after the Boxes are back, so a printer that does not
        # come up ready is known to be the host change's doing.  All chosen
        # files in one step: one restart, one rollback.
        for g in wanted:
            for hf, _, hstate, hlive in carried_by[g]:
                if hstate in ("other", "missing", "unreadable"):
                    say("%s is left alone (%s)" % (hf["name"],
                                                   host_label(hstate, hlive)))
        items = [(hf, files[hf["fix"]][0], files[hf["fix"]][1], hlive)
                 for hf, hlive in install]
        host_step(pr, "install", items, tag)
        for g in wanted:
            say("Klipper is ready.  The %s is installed (%s): %s."
                % (GROUP_TITLE[g].lower(), tag,
                   ", ".join(hf["name"] for hf, _ in install
                             if hf["group"] == g)))
    return 0


def flash_boxes(pr, order, plan, cfg, known, tag, product, label,
                image_path, image_sha, flasher_path, flasher_sha):
    """Flash the Boxes in 'order', re-point box.cfg and bring the printer
    back to ready; every failure goes through recover()."""
    check_sudo(pr)

    local_dir = os.path.dirname(LOG.path)
    pr.run("mkdir -p %s" % shlex.quote(REMOTE_DIR))
    image_remote = "%s/%s" % (REMOTE_DIR, IMAGE_ASSET)
    flasher_remote = "%s/%s" % (REMOTE_DIR, FLASHER_ASSET)
    pr.put(image_path, image_remote)
    pr.put(flasher_path, flasher_remote)
    for remote, want in ((image_remote, image_sha),
                         (flasher_remote, flasher_sha)):
        status, out, _ = pr.run("sha256sum %s" % remote)
        if status != 0 or out.split()[:1] != [want]:
            raise Stop("%s arrived on the printer with a different sha256; "
                       "nothing was changed" % remote)
    say("Image and flasher uploaded; sha256 on the printer matches")

    stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
    backup = "%s.before-%s-%s" % (BOX_CFG, tag, stamp)
    status, _, _ = pr.run("cp %s %s" % (shlex.quote(BOX_CFG),
                                        shlex.quote(backup)))
    if status != 0:
        raise Stop("could not back up box.cfg; nothing was changed")
    say("box.cfg backed up to %s" % backup)

    # The uploads and checks above take a while; a print started from the
    # printer's screen in the meantime must not be killed by the stop.
    reason = safety_gate(pr)
    if reason:
        raise Stop("not touching the printer: %s (seen just before stopping "
                   "the services).  Nothing was changed" % reason)

    # From here on the printer is out of service.  Every failure, an
    # interrupt included, goes through recover(); 'phase' says whether a
    # box_flash.py may be running, in which case nothing is restarted.
    phase = "stopping the services"
    try:
        say("Stopping %s" % " ".join(SERVICES_STOP))
        status, _, err = pr.sudo("systemctl stop %s"
                                 % " ".join(SERVICES_STOP))
        if status != 0:
            raise Stop("could not stop the services (%s)" % err.strip())
        phase = "flashing"
        for section in order:
            port_arg, port, _ = plan[section]
            flash_one(pr, section, port_arg, port, image_remote,
                      flasher_remote, local_dir)
            time.sleep(3)
        phase = "putting the printer back into service"
        flashed = {cfg[s][2] for s in order}
        if not wait_links(pr, flashed):
            now = box_links(list_links(pr))
            lost = ["box %d (chip %s)" % (box_number(s), cfg[s][2])
                    for s in order if cfg[s][2] not in now]
            stray = [name for serial, (name, _) in now.items()
                     if serial not in known]
            raise Stop("%s did not appear on USB as Klipper within %d s%s"
                       % (", ".join(lost), LINK_WAIT,
                          "" if not stray else "; a Box with a chip box.cfg "
                          "does not name is on USB: %s" % ", ".join(stray)))
        changed, _ = repoint_cfg(pr, read_box_cfg(pr))
        say("box.cfg: %s" % (", ".join(changed) or "serial lines unchanged"))
        say("Starting %s" % " ".join(SERVICES_START))
        if not start_services(pr):
            raise Stop("not every service started")
    except Stop as e:
        say("FAILED while %s: %s" % (phase, e))
        recover(pr, backup, flashing=(phase == "flashing"),
                flashed=(phase != "stopping the services"))
        raise Stop("the update did not complete; see the log")
    except KeyboardInterrupt:
        if phase == "flashing":
            say("INTERRUPTED during a flash.  box_flash.py keeps running on "
                "the printer by design: do not power off the printer or "
                "unplug a Box.")
        recover(pr, backup, flashing=(phase == "flashing"),
                flashed=(phase != "stopping the services"))
        raise
    ok, state = wait_ready(pr)
    if not ok:
        raise Stop("klippy did not report ready within 3 minutes (last "
                   "state %r); check the printer's screen" % state)
    say("Klipper is ready.  %s now run%s %s (%s)."
        % (label, "s" if len(order) == 1 else "", product, tag))
    return 0


def main():
    # No abbreviations: install.sh recognises --yes only as written.
    ap = argparse.ArgumentParser(
        allow_abbrev=False, prog=APP, description=__doc__.split("\n")[0],
        epilog="The password can also be given in the environment variable "
               "%s." % PASSWORD_ENV)
    ap.add_argument("--ip", help="printer IP address")
    ap.add_argument("--user", help="SSH user name")
    ap.add_argument("--tag", help="release tag (default: the newest)")
    ap.add_argument("--dry-run", action="store_true",
                    help="check everything, change nothing")
    ap.add_argument("--all", action="store_true",
                    help="update every Box without asking")
    ap.add_argument("--box", action="append", metavar="N",
                    help="update box N only (mcu_boxN in box.cfg); "
                         "repeat for more than one")
    ap.add_argument("--force", action="store_true",
                    help="flash even when the chosen Boxes already run the "
                         "image")
    host = ap.add_mutually_exclusive_group()
    host.add_argument("--host-fix", action="store_true",
                      help="install the printer host fix (stepper_enable.py, "
                           "gcode.py) without asking")
    host.add_argument("--no-host-fix", action="store_true",
                      help="leave the printer host files alone")
    host.add_argument("--revert-host-fix", action="store_true",
                      help="put QIDI's stepper_enable.py and gcode.py back "
                           "(no Box is touched)")
    purge = ap.add_mutually_exclusive_group()
    purge.add_argument("--purge-fix", action="store_true",
                       help="make the print-start purge one 60 mm purge "
                            "(QIDI's: 50 + 60 + 60 mm) without asking")
    purge.add_argument("--no-purge-fix", action="store_true",
                       help="leave the print-start purge as it is")
    purge.add_argument("--revert-purge-fix", action="store_true",
                       help="put QIDI's print-start purge back (no Box is "
                            "touched)")
    ap.add_argument("--yes", action="store_true",
                    help="never ask: flash every Box that does not run the "
                         "release yet (or those of --box), install the host "
                         "fix and the purge change wherever they can be "
                         "installed; needs --ip on the first run")
    ap.add_argument("--forget", action="store_true",
                    help="delete the saved IP, user, password and host key")
    ap.add_argument("--log", help="transcript file (default: in the cache "
                                  "directory)")
    args = ap.parse_args()
    try:
        ensure_paramiko()       # may re-run this program inside its venv
    except Stop as e:
        print("STOP: %s" % e)
        return 1
    if args.forget:
        forget()
        return 0
    stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
    path = args.log or os.path.join(cache_dir(), "logs",
                                    "update-%s.log" % stamp)
    LOG.open(os.path.abspath(path))
    say("%s - transcript: %s" % (APP, LOG.path))
    try:
        return run(args)
    except Stop as e:
        say("STOP: %s" % e)
        return 1
    except KeyboardInterrupt:
        say("STOP: interrupted")
        return 130
    except Exception as e:
        say("STOP: unexpected error: %r.  If the services were stopped: on "
            "the printer, first check that 'pgrep -f box_flash.py' prints "
            "nothing, then run: sudo systemctl start qidi-client moonraker "
            "klipper" % (e,))
        return 1
    finally:
        say("Transcript: %s" % LOG.path)
        LOG.close()


if __name__ == "__main__":
    sys.exit(main())
