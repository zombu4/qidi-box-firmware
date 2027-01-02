#!/bin/sh
# Build the QIDI Box firmware.
#
# Produces klipper/out/klipper.bin, the firmware image for the QIDI Box's
# STM32F401xC.
#
# The tree under klipper/ is upstream Klipper at commit ae227d485cda
# (committed 2024-06-17) with the QIDI Box modifications applied.  QIDI's base
# narrows to the 64 upstream commits ae227d48..71433b82, which all build the
# same bytes; the Box's own modules live in src/ and are reached through the
# symlink klipper/src/qidi.
#
# Toolchain: the image's own build_versions string names
#   gcc: (GNU Arm Embedded Toolchain 10.3-2021.10) 10.3.1 20210824 (release)
#   binutils: (GNU Arm Embedded Toolchain 10.3-2021.10) 2.36.1.20210621
# so that release is what this builds with. A different gcc produces different
# code; the firmware still builds and runs, but not with the same
# instructions.
#
# The release is published at https://developer.arm.com/downloads/-/gnu-rm
# (gcc-arm-none-eabi-10.3-2021.10). The CI workflow in .github/workflows
# downloads it and pins its SHA-256.
#
# Usage:
#   CROSS_PREFIX=/path/to/arm-none-eabi- ./build.sh        [extra make args]
#   ./build.sh                                            [extra make args]
#   BOX_VARIANT=fixed ./build.sh                          [extra make args]
#
# BOX_VARIANT selects the image: "stock" (the default) builds the tree with
# the fixes switched off, a development reference that is not QIDI's shipped
# image, from .config.box into out/; "fixed" builds the
# QIDI Box defect fixes from .config.box-fixed into out-fixed/, after
# checking that the symbol lines of .config.box-fixed are those of
# .config.box plus the single line CONFIG_QIDI_BOX_FIXES=y (the comments
# differ: the fixed file marks its last line as the build switch).
#
# With no CROSS_PREFIX the script looks for the toolchain unpacked into
# ./toolchain/, and stops with an explanatory message if it is not there.

set -eu

variant=${BOX_VARIANT:-stock}
case "$variant" in
stock|fixed) ;;
*) echo "build.sh: BOX_VARIANT must be stock or fixed" >&2; exit 1 ;;
esac

here=$(cd "$(dirname "$0")" && pwd)
tree="$here/klipper"

if [ -z "${CROSS_PREFIX:-}" ]; then
    cand="$here/toolchain/gcc-arm-none-eabi-10.3-2021.10/bin/arm-none-eabi-"
    if [ -x "${cand}gcc" ]; then
        CROSS_PREFIX=$cand
    fi
fi

if [ -z "${CROSS_PREFIX:-}" ] || [ ! -x "${CROSS_PREFIX}gcc" ]; then
    echo "build.sh: no ARM toolchain found." >&2
    echo >&2
    echo "Set CROSS_PREFIX to the prefix of a GNU Arm Embedded 10.3-2021.10" >&2
    echo "installation, e.g." >&2
    echo >&2
    echo "  CROSS_PREFIX=/opt/gcc-arm-none-eabi-10.3-2021.10/bin/arm-none-eabi- \\" >&2
    echo "      $0" >&2
    echo >&2
    echo "That release is at" >&2
    echo "https://developer.arm.com/downloads/-/gnu-rm" >&2
    echo "and is the one the image itself names in its build_versions string." >&2
    exit 1
fi

have_version=$("${CROSS_PREFIX}gcc" -dumpversion)
if [ "$have_version" != "10.3.1" ]; then
    echo "build.sh: warning: gcc $have_version, not the 10.3.1 the image was" >&2
    echo "built with. The firmware will build, but a byte or instruction" >&2
    echo "comparison against the original image is not meaningful." >&2
fi

# Klipper's scripts/check-gcc.sh calls a bare "readelf", which macOS does not
# have. Without it the script's two comparisons both come back empty, so they
# compare equal and the check silently passes without checking anything. Give
# it the cross toolchain's readelf on PATH so it really runs. The shim lives in
# a temporary directory, removed when the script ends, not in the tree.
shim=$(mktemp -d "${TMPDIR:-/tmp}/box-build-bin.XXXXXX")
cfgdir=
held=
trap 'rm -rf "$shim" ${cfgdir:+"$cfgdir"} ${held:+"$held"}' EXIT
# A signal ends the script through the EXIT trap, which releases the build
# lock.
trap 'exit 130' INT TERM HUP
printf '#!/bin/sh\nexec "%sreadelf" "$@"\n' "$CROSS_PREFIX" > "$shim/readelf"
chmod +x "$shim/readelf"
PATH="$shim:$PATH"
export PATH

cd "$tree"
if [ "$variant" = fixed ]; then
    # The symbol lines (every line that is not a comment) of
    # .config.box-fixed must be those of .config.box plus exactly one line.
    want=$(grep -v '^#' .config.box; printf 'CONFIG_QIDI_BOX_FIXES=y\n')
    have=$(grep -v '^#' .config.box-fixed)
    if [ "$want" != "$have" ]; then
        echo "build.sh: .config.box-fixed symbols are not .config.box +" \
             "CONFIG_QIDI_BOX_FIXES=y" >&2
        exit 1
    fi
    # The fixed build has its own output directory, so it never shares
    # objects with the stock build in out/.
    out=out-fixed/
    config=.config.box-fixed
else
    out=out/
    config=.config.box
fi

# One build of a variant at a time in this checkout: the output directory is
# removed below, which must not happen
# under a running build.  The stock and fixed variants have their own locks.
# held is set only once mkdir succeeded, so a refused run never removes the
# other run's lock.
# The lock is named by the directory's device and inode, so every path spelling
# of one checkout (symlinks included) takes the same lock and checkouts on
# other volumes do not.  The GNU form of stat comes first: its -f means the
# file system.
id=$(stat -L -c '%d-%i' "$here" 2>/dev/null || stat -L -f '%d-%i' "$here")
lockdir=/tmp/box-build-$id-$variant.lock
if ! mkdir "$lockdir" 2>/dev/null; then
    echo "build.sh: another $variant build holds $lockdir; if none is running, remove it" >&2
    exit 1
fi
held=$lockdir

# Each build works on its own copy of its variant's configuration, never on
# the shared klipper/.config: two builds at the same time would otherwise
# overwrite each other's.  The copy is
# in its own directory under /tmp (the Makefile uses the name unquoted, so
# it must hold no space) and not under OUT, which "make clean" removes while
# a later goal of the same run still needs the file.  KCONFIG_CONFIG and OUT
# on make's command line override the Makefile's own settings.
cfgdir=$(mktemp -d /tmp/box-build-cfg.XXXXXX)
cp "$config" "$cfgdir/.config"

# CPP is overridden because Klipper's Makefile hardcodes CPP=cpp, the host
# preprocessor, for the one rule that preprocesses the linker script. On macOS
# /usr/bin/cpp is a shim around clang that rejects that rule's flag set and
# reports "cc: error: no input files". The cross toolchain's own cpp takes them,
# and preprocessing the linker script with the target's preprocessor is the
# more correct thing in any case.
mk() {
    make OUT="$out" KCONFIG_CONFIG="$cfgdir/.config" \
        CROSS_PREFIX="$CROSS_PREFIX" CPP="${CROSS_PREFIX}cpp" "$@"
}

# Every build starts from an empty output directory.  Dropping the board-link
# stamp below makes the Makefile's create-board-link delete every dependency
# (.d) file, after which make no longer knows which headers an object uses:
# an incremental build after a header change linked objects compiled against
# the old header (seen 2027-01-01: box_faults gained a field and the link
# reported -Wlto-type-mismatch).  The whole image builds in seconds, so a
# clean build each time costs nothing.  $out is one of the two fixed names
# set above.
rm -rf "$out"
mk olddefconfig

# .config.box carries only the symbols the image is evidence for, so
# CONFIG_BOARD_DIRECTORY does not exist until olddefconfig has filled it in.
# The Makefile's board-link rule runs during that same invocation and would
# make out/board point at src/ instead of src/stm32. Dropping the stamp file
# makes the link rule run again now that the value is known.
rm -f "${out}board-link"

mk "$@"

# Goals such as clean and distclean leave no image to list.
if [ -f "$tree/${out}klipper.bin" ]; then
    echo
    echo "built: $tree/${out}klipper.bin"
    ls -l "$tree/${out}klipper.bin"
fi
