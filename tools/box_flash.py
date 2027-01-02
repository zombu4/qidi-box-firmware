#!/usr/bin/env python3
"""Flash one QIDI Box (USB, STM32F401) the way qidiclient does it.

Every wire constant below is taken from the qidiclient aarch64 ELF
(sha256 9287c892...41e1d7); the address in each comment is the function
or instruction it comes from.

Sequence for the one Box named with --klipper-port (qidiclient 0x75a730,
type 2, device entry with flag 0):
  1. serial_init(klipper_port, 0)            0x9b4e00 / 0x9b4d60, fd kept open
  2. Klipper identify dict fetch             0x9afb40
  3. inflate + read commands["reset"]        0x9b0330, 0x9b0680, 0x9afb00
  4. serial_init(klipper_port, 0)            0x9b4e00, fd kept open
  5. reset frame loop                        0x9b4900
  6. wait for the bootloader device          0x75a410 (15 x 1 s)
  7. serial_init(boot_port, 0)               0x9b4e00, fd kept open
  8. bootloader session                      0x9b52d0

Sequence for a Box that is already in its bootloader, --boot-port
(qidiclient 0x75a730, device entry with flag 1, "device already in
Bootloader mode, skipping reset"): steps 7 and 8 only (0x9af9e0).

Checks added by box_flash.py.  None of them changes a byte that is sent;
each one refuses to go on:
  * image: SP 4-aligned in 0x20000001..0x20010000, odd reset vector inside
    0x08008000..0x08008000+size, size <= 0x38000, exactly one embedded
    zlib Klipper dict, and that dict names MCU stm32f401xc;
  * the Klipper port resolves to a /dev/serial/by-id link named
    usb-Klipper_QIDI_BOX_* or usb-Klipper_QIDI_MAX4-BOX-* and to no printer
    mainboard link; the live dict names MCU stm32f401xc, equal to the
    image's MCU;
  * systemctl is-active reports none of klipper, moonraker, qidi-client
    active (box_flash.py never stops or starts a service);
  * every port is held with flock(LOCK_EX) and TIOCEXCL;
  * commands["reset"] must be -32..-1 or 1..95 (one-byte encoding); a missing
    or incomplete dict stops the run (qidiclient would send msgid 127);
  * no bootloader device may exist before the reset; after it the Box's
    Klipper link must be gone and exactly one bootloader device must sit
    on the same USB port path as the Box did;
  * where qidiclient's receive scan would read outside its 256-byte buffer
    (stack memory, value unknown) the run stops.

Behaviour added around the bootloader session:
  * SIGINT, SIGHUP, SIGTERM and SIGPIPE are ignored from before the first
    bootloader command until the session has ended;
  * any exception inside the session sends <Abort> the way 0x9b5930 does
    (same frame, 1250 polls x 2 sends) and the run exits with code 12;
    once <End> has gone out, even in part, no <Abort> follows (every page
    is there then);
  * the bytes of the <start> reply are counted across reads;
  * every page ack and every resend is logged, with a summary at the end;
  * reply frames are put together across reads; a page is acknowledged only
    by a reply naming its index; a page write that fails is followed by
    <Abort> (a failed <End> write is not).  The bytes sent when nothing
    fails are unchanged;
  * after <End> is acknowledged, the Box's return as a Klipper device on
    the same USB port is awaited (30 s) and its dict is compared with the
    image's dict.  This report does not change the flash result.

Needs Linux and the Python 3.9 standard library, nothing else.
--dry-run needs neither a port nor Linux.
"""

import argparse
import errno
import fcntl
import fnmatch
import io
import json
import os
import re
import signal
import stat
import struct
import subprocess
import sys
import termios
import time
import traceback
import zlib

# ---------------------------------------------------------------- constants

# open(path, 0x902) in 0x9b4e1c, 0x9afb7c, 0x9b4918, 0x9b6244/0x9b62d4:
# O_RDWR | O_NOCTTY | O_NONBLOCK on Linux aarch64.
OPEN_FLAGS = os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK

# ioctl numbers used by 0x9b4d60 (literal values in the code).
TCGETS2 = 0x802C542A
TCSETS2 = 0x402C542B
# Kernel termios ioctls (what glibc tcgetattr / tcsetattr(TCSANOW) issue).
TCGETS = 0x5401
TCSETS = 0x5402
# Exclusive-use ioctls of the Linux tty layer (asm-generic/ioctls.h).
TIOCEXCL = 0x540C
TIOCNXCL = 0x540D
TCIFLUSH = 0
TCIOFLUSH = 2
F_SETFL = 4

# Where the udev serial links and the tty class live (tests point these at
# a fake tree).
BY_ID = "/dev/serial/by-id"
SYS_CLASS_TTY = "/sys/class/tty"

# Bootloader patterns of the type-2 map entry, second vector (map init
# 0x45c8b8..0x45c8e8, strings 0x596d940, 0x596d970), searched in this order
# by 0x75a410.
BOOT_PATTERNS = (
    "usb-*_Virtual_ComPort_*",
    "usb-*MKS_COLOR*_BOOT*",
)
# Application patterns of the type-2 map entry.
BOX_PATTERNS = (
    "usb-Klipper_QIDI_BOX_*",
    "usb-Klipper_QIDI_MAX4-BOX-*",
)
# Printer mainboard links; a port behind one of these is always refused.
MAIN_PATTERNS = (
    "usb-Klipper_stm32f407xx_*",
    "usb-Klipper_QIDI_MAIN_*",
)

EXPECTED_MCU = "stm32f401xc"
IMAGE_BASE = 0x08008000
IMAGE_MAX_SIZE = 0x38000
SP_LOW_EXCLUSIVE = 0x20000000
SP_HIGH = 0x20010000

SYSTEMCTL = "systemctl"
SERVICES = ("klipper", "moonraker", "qidi-client")
SERVICE_STATES_OK = ("inactive", "failed", "unknown")

POST_CHECK_SECONDS = 30
CODE_EXCEPTION = 12          # box_flash.py's own code: exception, Abort sent

USB_DEVICE_RE = re.compile(r"^[0-9]+-[0-9]+(\.[0-9]+)*$")


# Bootloader frame CRC table, 256 x u16 at 0x59e1510 (file 0x55e1510).
# Identical to the reflected-0xA001 table generated here (checked against
# the binary).
def _make_boot_table():
    table = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
        table.append(c)
    return table


BOOT_CRC_TABLE = _make_boot_table()


class Stop(Exception):
    """Ends the run with a message and an exit status."""

    def __init__(self, message, status=1):
        super().__init__(message)
        self.status = status


class OutsideBuffer(Stop):
    """qidiclient would read stack memory here; its behaviour is unknown."""


# ---------------------------------------------------------------- logging

LOG = {"file": None, "stdout": True}


def log(msg):
    """Write one line to stdout and to the log file.  Never raises."""
    try:
        line = str(msg)
    except Exception:
        line = "<unprintable log message>"
    if LOG["stdout"]:
        try:
            sys.stdout.write(line + "\n")
            sys.stdout.flush()
        except Exception:
            # stdout is gone (closed terminal, broken pipe): stop using it,
            # and point sys.stdout at /dev/null so the interpreter's exit
            # flush cannot fail either.
            LOG["stdout"] = False
            try:
                sys.stdout = open(os.devnull, "w")
            except Exception:
                pass
    f = LOG["file"]
    if f is not None:
        try:
            f.write("%.3f %s\n" % (time.time(), line))
            f.flush()
        except Exception:
            pass


def open_log(path):
    try:
        LOG["file"] = open(path, "a", encoding="utf-8")
    except OSError as e:
        raise Stop("cannot open log file %s: %s" % (path, e))
    log("log file %s" % path)


def default_log_path():
    return "/tmp/box_flash-%s-%d.log" % (time.strftime("%Y%m%d-%H%M%S"),
                                         os.getpid())


# ---------------------------------------------------------------- device I/O
# Every system call that touches a device goes through these names, so the
# simulated-session test can put fake devices behind them.

def _open(path, flags):
    return os.open(path, flags)


def _close(fd):
    os.close(fd)


def _ioctl(fd, request, arg=0):
    return fcntl.ioctl(fd, request, arg)


def _fcntl(fd, cmd, arg):
    return fcntl.fcntl(fd, cmd, arg)


def _flock(fd, op):
    fcntl.flock(fd, op)


def _tcflush(fd, queue):
    termios.tcflush(fd, queue)


def _sleep(seconds):
    time.sleep(seconds)


def _platform_ok():
    return sys.platform.startswith("linux")


# ---------------------------------------------------------------- checksums

def boot_crc(data):
    """CRC of 0x9b5104 / 0x9b51f4: init 0xFFFF, table 0x59e1510, final NOT."""
    crc = 0xFFFF
    for b in data:
        crc = BOOT_CRC_TABLE[(crc ^ b) & 0xFF] ^ (crc >> 8)
    return (~crc) & 0xFFFF


def klipper_crc(data):
    """CRC of 0x9b4af8 / 0x9b4bbc / 0x9afe2c (no final inversion)."""
    crc = 0xFFFF
    for b in data:
        x = (crc ^ b) & 0xFF
        x = (x ^ (x << 4)) & 0xFF
        crc = ((x << 8) | (crc >> 8)) ^ (x >> 4) ^ (x << 3)
        crc &= 0xFFFF
    return crc


# ---------------------------------------------------------------- frames

def boot_frame(cmd, payload):
    """0x9b5104: A5, cmd, len(BE16), payload, CRC(BE16) over cmd..payload."""
    n = len(payload)
    body = bytes([cmd, (n >> 8) & 0xFF, n & 0xFF]) + bytes(payload)
    crc = boot_crc(body)
    return b"\xA5" + body + bytes([crc >> 8, crc & 0xFF])


def boot_parse(buf, n):
    """0x9b51f4.  Returns (rc, cmd, payload_offset, length)."""
    if n < 6:
        return -1, 0, 0, 0
    if buf[0] != 0xA5:
        return -2, 0, 0, 0
    length = (buf[2] << 8) | buf[3]
    if n < length + 6:
        return -3, 0, 0, length
    crc = boot_crc(buf[1:length + 4])
    if ((buf[length + 4] << 8) | buf[length + 5]) != crc:
        return -4, 0, 0, length
    return 0, buf[1], 4, length


# Payloads built on the stack of 0x9b52d0 (strh at 0x9b5324/28/2c and the
# start buffer at 0x9b5320/0x9b5330/0x9b5368).
PAYLOAD_BASIC = b"\x01\x00"          # strh #0x1   -> sp+0x98
PAYLOAD_END = b"\x02\x01"            # strh #0x102 -> sp+0xa0
PAYLOAD_ABORT = b"\x02\x02"          # strh #0x202 -> sp+0xa8
START_PREFIX = b"\x01\x00"           # first 2 bytes of 0x59e1710


def payload_start(file_size):
    return START_PREFIX + struct.pack(">I", file_size & 0xFFFFFFFF)


def frame_basic():
    return boot_frame(0, PAYLOAD_BASIC)


def frame_start(file_size):
    return boot_frame(1, payload_start(file_size))


def frame_end():
    return boot_frame(1, PAYLOAD_END)


def frame_abort():
    return boot_frame(1, PAYLOAD_ABORT)


def frame_page(page_index, data):
    """0x9b5678 (first page, index 0) and 0x9b5910 (later pages)."""
    hdr = struct.pack(">IH", page_index & 0xFFFFFFFF, len(data) & 0xFFFF)
    return boot_frame(2, hdr + data)


def vlq(value):
    """Offset encoding of 0x9afd0c..0x9b02d8."""
    v = value & 0xFFFFFFFF
    low = v & 0x7F

    def hi(shift):
        return ((value >> shift) | 0x80) & 0xFF

    if ((v + 0x20) & 0xFFFFFFFF) <= 0x7F:
        return bytes([low])
    if ((v + 0x1000) & 0xFFFFFFFF) <= 0x3FFF:
        return bytes([hi(7), low])
    if ((v + 0x80000) & 0xFFFFFFFF) <= 0x1FFFFF:
        return bytes([hi(14), hi(7), low])
    if ((v + 0x4000000) & 0xFFFFFFFF) <= 0xFFFFFFF:
        return bytes([hi(21), hi(14), hi(7), low])
    return bytes([hi(28), hi(21), hi(14), hi(7), low])


def identify_frame(seq, offset):
    """0x9afd08..0x9afe8c: len, seq, 0x01, VLQ(offset), 0x28, CRC, 0x7E."""
    body = bytes([0, seq & 0xFF, 0x01]) + vlq(offset) + b"\x28"
    body = bytes([len(body) + 3]) + body[1:]
    crc = klipper_crc(body)
    return body + bytes([crc >> 8, crc & 0xFF, 0x7E])


def reset_frame(seq, msgid_byte):
    """0x9b4b88..0x9b4c10: 07, seq, msgid, F0, CRC, 7E.

    The F0 is byte 3 of the 7-byte template copied from 0x59e0ef0
    (06 10 6e f0 03 7e 00) at 0x9b49b0/0x9b49b4; the code never overwrites
    it, so it is sent as the second payload byte."""
    body = bytes([0x07, seq & 0xFF, msgid_byte & 0xFF, 0xF0])
    crc = klipper_crc(body)
    return body + bytes([crc >> 8, crc & 0xFF, 0x7E])


def reset_msgid_byte(value):
    """0x9afb00..0x9afb10 then strb at 0x9b4bac: low byte of v (v<=0: v+128)."""
    if value <= 0:
        value += 128
    return value & 0xFF


def checked_reset_msgid(value):
    """qidiclient's fix-up, then refuse anything outside 1..0x7F.

    The fixed-up value itself must be in 1..0x7F, so the byte that is sent
    is that value and no truncation to the low byte takes place."""
    fixed = value + 128 if value <= 0 else value
    # The Box reads a first byte below 0x80 as the whole encoded msgid
    # (command_parse_msgid, src/command.c).  A dict id has a one-byte
    # encoding only in -32..95 (parse_int: 0x60..0x7f carry the sign), so
    # an id of 96..127 would arrive as a different, negative id.
    if not (1 <= value <= 95 or -32 <= value <= -1) or not 1 <= fixed <= 0x7F:
        raise Stop("commands['reset'] = %d gives %d after qidiclient's "
                   "fix-up (v<=0: v+128); only ids -32..-1 and 1..95 have "
                   "a one-byte encoding" % (value, fixed))
    return reset_msgid_byte(value)


# ---------------------------------------------------------------- C-like I/O

def c_read(fd, size):
    """read(2) on a non-blocking fd.  Returns (ret, err, data)."""
    try:
        data = os.read(fd, size)
    except OSError as e:
        return -1, e.errno, b""
    return len(data), 0, data


def c_write(fd, data):
    """One write(2) call.  Returns (ret, err)."""
    try:
        return os.write(fd, data), 0
    except OSError as e:
        return -1, e.errno


def rx_buffer(size, data):
    """memset(buf, 0, size) followed by read() into it."""
    buf = bytearray(size)
    buf[:len(data)] = data
    return buf


# ---------------------------------------------------------------- termios

def _tcgets(fd):
    raw = _ioctl(fd, TCGETS, bytes(36))
    i, o, c, l, line, cc = struct.unpack("<IIIIB19s", raw)
    return [i, o, c, l, line, bytearray(cc)]


def _tcsets(fd, t):
    raw = struct.pack("<IIIIB19s", t[0], t[1], t[2], t[3], t[4], bytes(t[5]))
    _ioctl(fd, TCSETS, raw)


def _tcgets2(fd):
    return _ioctl(fd, TCGETS2, bytes(44))


def _tcsets2(fd, raw):
    _ioctl(fd, TCSETS2, raw)


# ---------------------------------------------------------------- ports

KEPT_FDS = []   # serial_init leaves its fd open (0x9af6b0, 0x9af7b4, 0x9af9f8)
LOCKS = {}      # tty realpath -> fd that holds flock(LOCK_EX) and TIOCEXCL


def _tty_key(path):
    return os.path.realpath(path)


def open_tty(path):
    """open(path, 0x902) exactly as qidiclient does.

    When this process already holds the tty exclusively, TIOCEXCL is
    lifted for the duration of this one open and set again right after,
    so the kernel lets this process's own second open through
    (tty_open refuses a TIOCEXCL tty to callers without CAP_SYS_ADMIN)."""
    holder = LOCKS.get(_tty_key(path))
    if holder is None:
        return _open(path, OPEN_FLAGS)
    _ioctl(holder, TIOCNXCL)
    fd = None
    try:
        fd = _open(path, OPEN_FLAGS)
    finally:
        try:
            _ioctl(holder, TIOCEXCL)
        except OSError:
            if fd is not None:
                _close_quiet(fd)
            raise
    return fd


def lock_tty(fd, path):
    """flock(LOCK_EX|LOCK_NB) and TIOCEXCL on the first fd of a tty."""
    try:
        _flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError as e:
        raise Stop("%s is locked by another process (flock: %s); refusing"
                   % (path, os.strerror(e.errno) if e.errno else e))
    try:
        _ioctl(fd, TIOCEXCL)
    except OSError as e:
        raise Stop("TIOCEXCL on %s failed: %s" % (path, e))
    LOCKS[_tty_key(path)] = fd
    log("holding %s exclusively (flock LOCK_EX, TIOCEXCL)" % path)


def release_exclusive():
    """TIOCNXCL on every holder fd; the fds themselves stay open."""
    for fd in list(LOCKS.values()):
        try:
            _ioctl(fd, TIOCNXCL)
        except OSError:
            pass
    LOCKS.clear()


def serial_init_baud0(path):
    """0x9b4e00 with baud 0, as called from 0x9af660, 0x9af790, 0x9af9e0.

    open(0x902); fcntl(F_SETFL, 0); 0 is not 9600/19200/38400/115200, so
    0x9b4d60: TCGETS2, c_cflag = (c_cflag & ~0x100F) | 0x1000,
    c_ispeed = c_ospeed = 0, TCSETS2; tcflush(TCIOFLUSH).  Any failure
    makes qidiclient call exit(1) (0x9b4f10/24/38/4c).

    The first fd opened on a tty also takes the exclusive lock, before
    fcntl, so a refused lock leaves the port untouched."""
    key = _tty_key(path)
    try:
        fd = open_tty(path)
    except OSError as e:
        raise Stop("open serial port failed: %s: %s" % (path, e))
    try:
        if key not in LOCKS:
            lock_tty(fd, path)
        _fcntl(fd, F_SETFL, 0)
        raw = bytearray(_tcgets2(fd))
        cflag = struct.unpack_from("<I", raw, 8)[0]
        cflag = (cflag & ~0x100F & 0xFFFFFFFF) | 0x1000
        struct.pack_into("<I", raw, 8, cflag)
        struct.pack_into("<II", raw, 0x24, 0, 0)
        _tcsets2(fd, bytes(raw))
        _tcflush(fd, TCIOFLUSH)
    except (OSError, Stop) as e:
        if LOCKS.get(key) == fd:
            del LOCKS[key]
        try:
            _close(fd)
        except OSError:
            pass
        if isinstance(e, Stop):
            raise
        raise Stop("serial_init(%s, 0) failed: %s" % (path, e))
    KEPT_FDS.append(fd)
    log("Serial port %s initialized with baudrate: 0" % path)


def close_kept_fds():
    release_exclusive()
    while KEPT_FDS:
        fd = KEPT_FDS.pop()
        try:
            _close(fd)
        except OSError:
            pass


def klipper_termios(fd):
    """0x9afba0..0x9afbe0 and 0x9b4938..0x9b4978 (no speed is set)."""
    t = _tcgets(fd)
    t[0] &= ~0x532 & 0xFFFFFFFF                    # iflag
    t[2] = (t[2] & ~0x170 & 0xFFFFFFFF) | 0x30     # cflag: CS8, no CSTOPB/PARENB
    t[3] &= ~0x1B & 0xFFFFFFFF                     # lflag
    t[5][5] = 0                                    # c_cc[VTIME]
    t[5][6] = 1                                    # c_cc[VMIN]
    _tcsets(fd, t)


def _close_quiet(fd):
    try:
        _close(fd)
    except OSError as e:
        log("close: %s" % e)


# ---------------------------------------------------------------- dict fetch

def _get(buf, i):
    if i < 0 or i >= len(buf):
        raise OutsideBuffer("receive scan would read outside the 256-byte "
                            "buffer (index %d); qidiclient reads stack memory "
                            "there, stopping" % i)
    return buf[i]


def dict_fetch(path):
    """0x9afb40.  Returns (identify data, complete)."""
    seq = 0x10                                     # strb w2(0x10) at 0x9afb78
    try:
        fd = open_tty(path)                        # open(0x902) at 0x9afb7c
    except OSError as e:
        raise Stop("dict fetch: open %s: %s" % (path, e))
    try:
        klipper_termios(fd)
        data = bytearray()                         # dict.bin, fopen "wb" 0x9afc18

        def rd():
            ret, err, d = c_read(fd, 0x100)
            return ret, err, rx_buffer(0x100, d)

        w22 = 0
        w23 = 0
        w28 = 0
        sp68 = 0
        state = 3
        n, err, buf = rd()                         # 0x9afc40
        if n > 0:
            label = "PARSE"
        elif n == 0:
            label = "SEND"
        else:
            label = "ERRCHK"
        while True:
            if label == "ERRCHK":                  # 0x9afc64
                if err != errno.EAGAIN:
                    raise Stop("dict fetch: read: %s" % os.strerror(err))
                label = "COUNT" if state == 5 else "SEND"
            elif label == "COUNT":                 # 0x9afcb4 / 0x9affa8
                sp68 = w28 - 1
                w23 += 1
                if w28 > 0:
                    label = "SLEEP"
                    continue
                if w23 == 1000:                    # 0x9afcc8
                    return bytes(data), False
                n, err, buf = rd()
                if n > 0:
                    w28 = sp68
                    state = 3
                    label = "PARSE"
                else:
                    state = 3
                    if n == 0:
                        label = "SEND"
                    else:
                        w28 = sp68
                        label = "ERRCHK"
            elif label == "SLEEP":                 # 0x9affbc
                _sleep(0.020)
                if w23 == 1000:
                    return bytes(data), False
                n, err, buf = rd()
                w28 = sp68
                state = 5
                if n > 0:
                    label = "PARSE"
                elif n == 0:
                    label = "COUNT"
                else:
                    label = "ERRCHK"
            elif label == "SEND":                  # 0x9afd08
                frame = identify_frame(seq, w22)
                ret, err = c_write(fd, frame)
                if ret < 0:
                    raise Stop("dict fetch: write: %s" % os.strerror(err))
                w19 = w23 + 1                      # 0x9afe98
                if w23 == 999:
                    return bytes(data), False
                n, err, buf = rd()
                if n > 0:
                    w23 = w19
                    w28 = 50
                    state = 5
                    label = "PARSE"
                elif n == 0:                       # 0x9b01a4
                    sp68 = 49
                    w23 = w23 + 2
                    label = "SLEEP"
                else:                              # 0x9afed4
                    w23 = w19
                    w28 = 50
                    state = 5
                    label = "ERRCHK"
            elif label == "PARSE":                 # 0x9afef4
                label = "AFTER"
                for pos in range(n):
                    w10 = _get(buf, pos)
                    w0 = w10 + pos
                    if w0 > n:
                        continue
                    if _get(buf, w0 - 1) != 0x7E:
                        continue
                    w12 = (_get(buf, w0 - 3) << 8) | _get(buf, w0 - 2)
                    if w10 == 3:
                        ok = w12 == 0xFFFF
                    else:
                        cnt = (w10 - 3) & 0xFF
                        blk = bytes(_get(buf, pos + k) for k in range(cnt))
                        ok = w12 == klipper_crc(blk)
                    if not ok:
                        continue
                    seq = _get(buf, pos + 1)       # 0x9b0018/0x9b001c
                    msg = _get(buf, pos + 2)
                    if w10 == 5:                   # 0x9b01c8: restart from 0
                        log("Warning: mcu-ack...")
                        log("Rewrite file...")
                        _sleep(1.0)
                        data = bytearray()
                        w22 = 0
                        label = "SEND"
                        break
                    if msg != 0:
                        label = "AFTER"
                        break
                    w13 = pos + 1 if w22 > 0x50 else pos   # 0x9b0030
                    count = _get(buf, w13 + 4)
                    if count == 0:
                        log("Get dict successfully!")
                        return bytes(data), True
                    w13 += 5
                    data += bytes(_get(buf, w13 + k) for k in range(count))
                    w22 += count
                    w23 = 0
                    label = "SEND"
                    break
            elif label == "AFTER":                 # 0x9affa0
                label = "COUNT" if state == 5 else "SEND"
    finally:
        _close_quiet(fd)


def parse_dict(raw, where):
    """0x9b0330 (inflate, zlib wrapper) and json parse.  Returns the dict."""
    d = zlib.decompressobj()
    try:
        text = d.decompress(raw)
    except zlib.error as e:
        raise Stop("%s: dict does not inflate: %s" % (where, e))
    if not d.eof:
        raise Stop("%s: dict: unexpected end of data" % where)
    try:
        doc = json.loads(text.decode("utf-8"))
    except (UnicodeDecodeError, ValueError) as e:
        raise Stop("%s: dict.json parse error: %s" % (where, e))
    if not isinstance(doc, dict):
        raise Stop("%s: dict is not a JSON object" % where)
    return doc


def dict_mcu(doc):
    cfg = doc.get("config")
    if isinstance(cfg, dict) and isinstance(cfg.get("MCU"), str):
        return cfg["MCU"]
    return None


def reset_value(doc):
    """0x9b0680: commands -> reset, as cJSON valueint."""
    cmds = doc.get("commands")
    if not isinstance(cmds, dict):
        raise Stop("'commands' key not found or not an object")
    v = cmds.get("reset")                          # key "reset" at 0x5998d40
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        raise Stop("'reset' key not found or not a number")
    if isinstance(v, float):                       # cJSON valueint
        v = 2147483647 if v >= 2147483647 else (-2147483648 if v <= -2147483648 else int(v))
    return v


# ---------------------------------------------------------------- reset

RESET_SEQ = [0x10]   # global 0x5b793e0, initial value 0x10 in .data


def reset_box(path, msgid_byte):
    """0x9b4900.  Returns 0 or 1 like qidiclient (the caller ignores it)."""
    try:
        fd = open_tty(path)                        # open(0x902) at 0x9b4918
    except OSError as e:
        raise Stop("reset: open %s: %s" % (path, e))
    try:
        klipper_termios(fd)
        w21 = 0
        state = 3
        cnt60 = 0
        w19 = 0
        label = "READ"
        while True:
            if label == "READ":                    # 0x9b49c0
                n, err, d = c_read(fd, 0x100)
                buf = rx_buffer(0x100, d)
                if n > 0:
                    label = "SCAN"
                elif n == 0 or err == errno.EAGAIN:
                    label = "NODATA"
                else:
                    log("read: %s" % os.strerror(err))
                    w19 = 1
                    label = "INCEXIT"
            elif label == "SCAN":                  # 0x9b4aa8
                label = "NODATA"
                for pos in range(n):
                    w8 = _get(buf, pos)
                    w0 = w8 + pos
                    if w0 > n or _get(buf, w0 - 1) != 0x7E:
                        w21 += 0xFA                # 0x9b4c7c
                        log("Unknown, pass...")
                        continue
                    w10 = _get(buf, pos + 1)
                    w9 = (_get(buf, w0 - 3) << 8) | _get(buf, w0 - 2)
                    if w8 == 3:
                        RESET_SEQ[0] = 0
                        ok = w9 == 0xFFFF
                    else:
                        cnt = (w8 - 3) & 0xFF
                        blk = bytes(_get(buf, pos + k) for k in range(cnt))
                        RESET_SEQ[0] = 0
                        ok = w9 == klipper_crc(blk)
                    if not ok:
                        continue
                    RESET_SEQ[0] = w10             # 0x9b4ca0
                    if w8 == 5:
                        log("Warning: mcu-ack...")
                        label = "SEND"
                    elif state != 4:
                        label = "SEND"
                    else:
                        log("Reset successfully!")
                        w19 = 0
                        label = "INCEXIT"
                    break
            elif label == "NODATA":                # 0x9b4b48
                if state == 4:
                    old = cnt60
                    state = 3
                    cnt60 = old - 1
                    if old > 0:
                        _sleep(0.020)
                        state = 4
                    label = "INCLOOP"
                else:
                    label = "SEND"
            elif label == "SEND":                  # 0x9b4b88
                frame = reset_frame(RESET_SEQ[0], msgid_byte)
                ret, err = c_write(fd, frame)
                if ret < 0:
                    log("write: %s" % os.strerror(err))
                    w19 = 1
                    label = "INCEXIT"
                    continue
                log("Write[%d]: %s" % (ret, frame.hex(" ")))
                cnt60 = 50
                state = 4
                label = "INCLOOP"
            elif label == "INCLOOP":               # 0x9b4b74
                w21 += 1
                if w21 <= 999:
                    label = "READ"
                else:
                    w19 = 0
                    label = "CHECK"
            elif label == "INCEXIT":               # 0x9b4a14
                w21 += 1
                label = "CHECK"
            elif label == "CHECK":                 # 0x9b4a18
                if w21 > 1000:
                    log("Timeout, break...")
                    w19 = 1
                return w19
    finally:
        _close_quiet(fd)


# ---------------------------------------------------------------- devices

def boot_globs():
    return tuple(BY_ID + "/" + p for p in BOOT_PATTERNS)


def by_id_names():
    try:
        return sorted(os.listdir(BY_ID))
    except OSError:
        return []


def _matches(name, patterns):
    return any(fnmatch.fnmatchcase(name, p) for p in patterns)


def boot_devices():
    """glob() of each bootloader pattern, in order, flags 0 (sorted)."""
    found = []
    names = by_id_names()
    for pat in BOOT_PATTERNS:
        for n in names:
            p = BY_ID + "/" + n
            if fnmatch.fnmatchcase(n, pat) and p not in found:
                found.append(p)
    return found


def usb_port_path(tty_path):
    """Sysfs path of the USB device the tty belongs to.

    /sys/class/tty/<tty>/device resolves to the USB interface directory
    (name contains ':', e.g. 1-1.3:1.0); its parent is the USB device,
    named <bus>-<port>[.<port>...] (e.g. 1-1.3)."""
    tty = os.path.basename(os.path.realpath(tty_path))
    dev = os.path.join(SYS_CLASS_TTY, tty, "device")
    if not os.path.exists(dev):
        raise Stop("%s: %s does not exist" % (tty_path, dev))
    p = os.path.realpath(dev)
    while p not in ("", "/") and ":" in os.path.basename(p):
        p = os.path.dirname(p)
    if not USB_DEVICE_RE.match(os.path.basename(p)):
        raise Stop("%s: no USB device directory above %s"
                   % (tty_path, os.path.realpath(dev)))
    return p


def box_link_for(port):
    """The one Box by-id link name that resolves to the same tty as port."""
    real = os.path.realpath(port)
    box, main = [], []
    for n in by_id_names():
        if os.path.realpath(os.path.join(BY_ID, n)) != real:
            continue
        if _matches(n, MAIN_PATTERNS):
            main.append(n)
        elif _matches(n, BOX_PATTERNS):
            box.append(n)
    if main:
        raise Stop("%s is the printer mainboard (%s); refusing"
                   % (port, ", ".join(main)))
    if len(box) != 1:
        raise Stop("%s (%s) is not reached by exactly one %s link "
                   "matching %s (found: %s); refusing"
                   % (port, real, BY_ID, " or ".join(BOX_PATTERNS),
                      ", ".join(box) or "none"))
    return box[0]


def check_services():
    """Refuse unless none of klipper, moonraker, qidi-client is active."""
    cmd = [SYSTEMCTL, "is-active"] + list(SERVICES)
    try:
        p = subprocess.run(cmd, stdout=subprocess.PIPE,
                           stderr=subprocess.PIPE, universal_newlines=True,
                           timeout=30)
    except (OSError, subprocess.SubprocessError) as e:
        raise Stop("cannot run %s: %s" % (" ".join(cmd), e))
    states = p.stdout.split()
    if len(states) != len(SERVICES):
        raise Stop("%s printed %r; expected one state per service"
                   % (" ".join(cmd), p.stdout))
    bad = []
    for svc, st in zip(SERVICES, states):
        log("service %s: %s" % (svc, st))
        if st not in SERVICE_STATES_OK:
            bad.append("%s=%s" % (svc, st))
    if bad:
        raise Stop("services not stopped: %s.  Stop them first: "
                   "sudo systemctl stop qidi-client moonraker klipper"
                   % ", ".join(bad))


def wait_bootloader(klipper_link, usb_path):
    """0x75a410: 15 x (nanosleep 1 s, glob the bootloader patterns).

    When a bootloader device shows up, it is accepted only if it is the
    only one, the Box's Klipper link has gone, and it sits on the USB port
    path the Box had."""
    for _ in range(15):
        _sleep(1.0)
        found = boot_devices()
        if not found:
            continue
        if len(found) > 1:
            raise Stop("more than one bootloader device: %s; refusing"
                       % ", ".join(found))
        link = os.path.join(BY_ID, klipper_link)
        if os.path.lexists(link):
            raise Stop("bootloader device %s appeared but %s still exists; "
                       "refusing" % (found[0], link))
        boot_usb = usb_port_path(found[0])
        if boot_usb != usb_path:
            raise Stop("bootloader device %s is on USB port %s, the Box was "
                       "on %s; refusing" % (found[0], boot_usb, usb_path))
        log("bootloader device %s on USB port %s" % (found[0], boot_usb))
        return found[0]
    return ""


# ---------------------------------------------------------------- bootloader

class BootPort:
    """0x9b61d4 open / 0x9b6444 close."""

    def __init__(self, path):
        if not path.startswith("/dev/"):           # strncmp(.., "/dev/", 5)
            log('Default add "/dev/".')
            path = "/dev/" + path
        self.rxbuf = bytearray()                   # recv_frame()'s bytes
        # True once <End> went out:
        # no <Abort> may follow it.
        self.end_sent = False
        self.fd = open_tty(path)                   # open(0x902) at 0x9b6244
        try:
            self.saved = _tcgets(self.fd)          # tcgetattr -> 0x7b894a8
        except OSError:
            _close_quiet(self.fd)
            raise
        try:
            self._set_speed_115200()
        except OSError as e:                       # 0x9b635c: puts, close, exit(1)
            _close_quiet(self.fd)
            raise Stop("Cannot set baudrate to 115200: %s" % e)
        try:
            self._set_8n1()
        except OSError as e:                       # 0x9b6378: puts, close, exit(1)
            _close_quiet(self.fd)
            raise Stop("Set Parity Error: %s" % e)

    def _set_speed_115200(self):
        """0x9b6100: table 0x5b793e8 {9600,19200,38400,57600,115200},
        codes 0x5b79400 {0xd,0xe,0xf,0x1001,0x1002}; tcflush(TCIOFLUSH)
        for each entry passed and once more for the match."""
        t = _tcgets(self.fd)
        for _ in range(4):
            _tcflush(self.fd, TCIOFLUSH)
        _tcflush(self.fd, TCIOFLUSH)
        t[2] = (t[2] & ~0x100F & 0xFFFFFFFF) | 0x1002   # cfset[io]speed(B115200)
        _tcsets(self.fd, t)

    def _set_8n1(self):
        """0x9b5ed0(fd, 8, 1, 'N')."""
        t = _tcgets(self.fd)
        t[2] &= ~0x30 & 0xFFFFFFFF
        t[2] |= 0x30                                # CS8
        t[2] &= ~0x100 & 0xFFFFFFFF                 # 'N': PARENB off
        t[3] &= ~0x2 & 0xFFFFFFFF                   #      ICANON off
        t[0] &= ~0x190 & 0xFFFFFFFF                 #      INPCK|IGNCR|ICRNL off
        t[2] &= ~0x40 & 0xFFFFFFFF                  # 1 stop bit
        t[0] |= 0x10                                # INPCK
        t[5][5] = 10                                # c_cc[VTIME]
        t[5][6] = 0                                 # c_cc[VMIN]
        _tcflush(self.fd, TCIFLUSH)
        t[0] &= ~0x532 & 0xFFFFFFFF
        t[1] &= ~0x1 & 0xFFFFFFFF                   # OPOST
        t[3] &= ~0x1B & 0xFFFFFFFF
        _tcsets(self.fd, t)

    def send(self, frame):
        """0x9b63d0."""
        ret, err = c_write(self.fd, frame)
        if ret < len(frame) and err == errno.EAGAIN:
            ret = 0
        return ret, err

    def recv(self):
        """memset(buf,0,100) + 0x9b6420 read(fd, buf, 100)."""
        n, err, d = c_read(self.fd, 100)
        return n, err, rx_buffer(100, d)

    def clear_rx(self):
        """Forget received bytes that belong to no reply still awaited."""
        self.rxbuf = bytearray()

    def recv_frame(self):
        """One whole reply frame, in the shape recv() returns.

        A reply may arrive split over several reads, or two in one read.
        A frame already buffered is returned without reading; else one read(fd,
        buf, 100) is added.
        With no whole frame yet: (-1, EAGAIN, zeros).  A read error other
        than EAGAIN is passed through as recv() reports it."""
        frame = self._take_frame()
        if frame is None:
            n, err, d = c_read(self.fd, 100)
            if n < 0 and err != errno.EAGAIN:
                return n, err, rx_buffer(100, b"")
            if n > 0:
                self.rxbuf += d
                frame = self._take_frame()
        if frame is None:
            return -1, errno.EAGAIN, rx_buffer(100, b"")
        return len(frame), 0, rx_buffer(100, frame)

    def _take_frame(self):
        """Cut the first complete frame with a good CRC out of rxbuf."""
        buf = self.rxbuf
        while True:
            start = buf.find(0xA5)
            if start < 0:
                if buf:
                    log("ignored %d bytes outside a frame" % len(buf))
                    del buf[:]
                return None
            if start:
                log("ignored %d bytes outside a frame" % start)
                del buf[:start]
            if len(buf) < 4:
                return None
            total = ((buf[2] << 8) | buf[3]) + 6
            if total <= 100 and len(buf) >= total:
                frame = bytes(buf[:total])
                rc = boot_parse(frame, total)[0]
                if rc == 0:
                    del buf[:total]
                    return frame
                log("ERROR: parse_recvBuf() = %d." % rc)
                del buf[:1]                     # resync on the next 0xA5
                continue
            if total > 100:
                log("ERROR: reply length %d does not fit the buffer" % total)
                del buf[:1]
                continue
            # Incomplete.  When a whole good frame already follows, the
            # start found here is a truncated reply: drop it.
            later = buf.find(0xA5, 1)
            while later > 0:
                if len(buf) - later >= 6:
                    n = ((buf[later + 2] << 8) | buf[later + 3]) + 6
                    if (later + n <= len(buf) and boot_parse(
                            bytes(buf[later:later + n]), n)[0] == 0):
                        break
                later = buf.find(0xA5, later + 1)
            if later < 0:
                return None
            log("ignored %d bytes of a truncated frame" % later)
            del buf[:later]

    def close(self):
        """0x9b6444: restore the saved termios, close.

        A Box that has left the bus after <End> makes both calls fail;
        that is logged and does not change the result."""
        try:
            _tcsets(self.fd, self.saved)
        except OSError as e:
            log("restore termios on the bootloader port: %s" % e)
        try:
            _close(self.fd)
        except OSError as e:
            log("close bootloader port: %s" % e)


class FlashStats:
    """Page counts, resends and ack observations of one session."""

    def __init__(self):
        self.pages = 0
        self.resend_data_error = 0
        self.resend_overtime = 0
        self.acks = 0
        self.anomalies = []

    def ack(self, page_index, frame, payload6, status, length):
        self.acks += 1
        header = bytes(frame[4:10])
        notes = []
        if payload6 != header:
            notes.append("payload[0:6] %s differs from the page header sent %s"
                         % (payload6.hex(" "), header.hex(" ")))
        if status not in (1, 2):
            notes.append("payload[6] = 0x%02X (neither 1 nor 2)" % status)
        if notes:
            self.anomalies.append("page %d, len %d: %s"
                                  % (page_index, length, "; ".join(notes)))

    def report(self):
        log("summary: pages sent %d, resends %d (data_error %d, overtime %d), "
            "page acks %d, ack payload anomalies %d"
            % (self.pages, self.resend_data_error + self.resend_overtime,
               self.resend_data_error, self.resend_overtime, self.acks,
               len(self.anomalies)))
        for a in self.anomalies:
            log("  anomaly: %s" % a)


class SignalsIgnored:
    """SIG_IGN for SIGINT, SIGHUP, SIGTERM, SIGPIPE; restored on exit."""

    SIGNALS = (signal.SIGINT, signal.SIGHUP, signal.SIGTERM, signal.SIGPIPE)

    def __enter__(self):
        self.saved = []
        for s in self.SIGNALS:
            self.saved.append((s, signal.signal(s, signal.SIG_IGN)))
        log("SIGINT, SIGHUP, SIGTERM, SIGPIPE ignored until the session ends")
        return self

    def __exit__(self, *exc):
        for s, h in self.saved:
            signal.signal(s, h if h is not None else signal.SIG_DFL)
        log("signal handling restored")
        return False


def flash(boot_path, image_path, image_data, stats):
    """0x9b52d0.  Returns qidiclient's result code (0 = done), or
    CODE_EXCEPTION when an exception ended the session (Abort sent, unless
    <End> had already gone out).

    The pages are read from image_data, the bytes that check_image
    accepted; the file's fstat size must still equal their length."""
    with SignalsIgnored():
        try:
            ffd = os.open(image_path, os.O_RDONLY)     # 0x9b4f50
            st = os.fstat(ffd)
            os.close(ffd)
            fsize = (st.st_size if stat.S_ISREG(st.st_mode) else 0) & 0xFFFFFFFF
        except OSError:
            fsize = 0
        if fsize == 0:
            log("> Error Reading firmware file: %s[0]" % image_path)
            return 2
        if fsize != len(image_data):
            log("> image size changed since the check: %d, checked %d"
                % (fsize, len(image_data)))
            return 2
        log("Test: fileSize = %d." % fsize)
        img = io.BytesIO(image_data)
        log("> Trying to open the [%s]..." % boot_path)
        try:
            port = BootPort(boot_path)
        except OSError as e:                        # 0x9b54fc
            log("> Unable to open the [%s]: %s" % (boot_path, e))
            return 3
        code = 0
        try:
            try:
                code = _flash_session(port, img, fsize, stats)
            except BaseException as e:
                code = CODE_EXCEPTION
                log("EXCEPTION in the bootloader session: %r" % (e,))
                for line in traceback.format_exc().splitlines():
                    log("  " + line)
                # After <End> an
                # <Abort> could discard a complete image.
                if port.end_sent:
                    log("<End> was sent: no Abort")
                else:
                    try:
                        r = _end_or_abort(port, frame_abort(), "Abort",
                                          CODE_EXCEPTION)
                        log("Abort after exception: result %d" % r)
                    except BaseException as e2:
                        log("EXCEPTION while sending Abort: %r" % (e2,))
        finally:
            port.close()
            log("> Finish")
            stats.report()
        return code


def _flash_session(port, img, fsize, stats):
    log("> Sending <basic> command...")
    frame = frame_basic()
    tries = 2
    port.clear_rx()
    while True:                                     # 0x9b53f0
        ret, err = port.send(frame)
        if ret < len(frame):
            log("> Error while sending %d <bootloader> command." % ret)
            return 4
        got = False
        for _ in range(0x4E2):
            _sleep(0.002)
            n, err, buf = port.recv_frame()
            if n > 0:
                rc, cmd, off, length = boot_parse(buf, n)
                if rc < 0:
                    log("ERROR: parse_recvBuf() = %d." % rc)
                elif cmd == 0 and (length & 0xFF) == 2:
                    log("Model = 0x%02X." % buf[off + 1])
                    got = True
                    break
                elif cmd == 0 and (length & 0xFF) == 4:
                    log("NEW: Model = 0x%02X, Version = V%u.%u."
                        % (buf[off + 1], buf[off + 2], buf[off + 3]))
                    got = True
                    break
            elif n == -1 and err != errno.EAGAIN:
                log("ERROR: RS232_Receive() failed...")
        if got:
            break
        if tries == 1:
            log("> Error, no ok receive, timeout(5s) and exit!!!")
            return 5
        tries = 1

    log("> Sending <start> command...")
    frame = frame_start(fsize)
    tries = 2
    port.clear_rx()
    while True:                                     # 0x9b55ac
        ret, err = port.send(frame)
        if ret < len(frame):
            log("> Error while sending %d <start> command." % ret)
            return 6
        # The two bytes may arrive in
        # separate reads, so they are counted across them; the count starts
        # again when <start> is sent again.  Nothing sent differs.
        got, seen = False, 0
        for _ in range(0x4E2):
            _sleep(0.002)
            n, err, buf = port.recv()
            if n > 0:
                seen += n
            if seen > 1:                            # 0x9b5604: no parse
                got = True
                break
        if got:
            break
        if tries == 1:
            log("> Error, no ok receive, timeout(5s) and exit!!!")
            return 7
        tries = 1

    port.clear_rx()             # the <start> reply was not parsed
    log("> Flashing firmware...")
    log("> Sending <file> command...")
    data = img.read(0x400)
    frame = frame_page(0, data)
    code = 0
    if len(data) == 0:
        log("> Done!")
        return _end_or_abort(port, frame_abort(), "Abort", code)
    page = 0
    while True:                                     # 0x9b56a8
        page += 1
        stats.pages = page
        ret, err = port.send(frame)
        if ret < len(frame):
            log("> Error while flashing firmware data.")
            return _abort_keep_code(port, 8)
        log("Has sent %d Bytes" % (page * 1024))
        resent = False
        i = 0
        nxt = False
        while True:                                 # 0x9b56f4
            _sleep(0.002)
            n, err, buf = port.recv_frame()
            if n > 0:
                rc, cmd, off, length = boot_parse(buf, n)
                if rc < 0:
                    log("ERROR: parse_recvBuf() = %d." % rc)
                elif cmd == 2 and (length & 0xFF) > 6:
                    v = buf[off + 6]
                    ack6 = bytes(buf[off:off + 6])
                    log("page %d ack: payload[0:6] %s, payload[6] 0x%02X, "
                        "len %d" % (page - 1, ack6.hex(" "), v, length))
                    stats.ack(page - 1, frame, ack6, v, length)
                    # A reply counts only for the page it names: the
                    # big-endian index that starts the page header.  A late
                    # or repeated ack of an earlier page must not advance.
                    if v == 1:
                        if ack6[:4] == bytes(frame[4:8]):
                            nxt = True
                            break
                        log("page %d: ack for another page ignored"
                            % (page - 1))
                    # data_error resend, unless it names an older page
                    elif (v == 2
                          and int.from_bytes(ack6[:4], "big") >= page - 1):
                        r2, e2 = port.send(frame)
                        stats.resend_data_error += 1
                        log("page %d resend (data_error reply): write %d"
                            % (page - 1, r2))
                        if r2 < len(frame):
                            log("> Error while flashing firmware data.")
                            return _abort_keep_code(port, 8)
            if i > 0x9C3 and not resent:            # overtime resend
                r2, e2 = port.send(frame)
                stats.resend_overtime += 1
                if r2 < len(frame):
                    log("> Error while flashing firmware data.")
                    return _abort_keep_code(port, 8)
                i += 1
                resent = True
                log("Test: RS232_SendNBytes_page_data-overtime-resend(size: %d,"
                    " pkg_cnt: %d)." % (r2, page))
            else:
                i += 1
            if i == 5000:
                log("> Error, no ok receive, timeout(10s) and exit!!!")
                log("> Done!")
                return _end_or_abort(port, frame_abort(), "Abort", 9)
        if nxt:                                     # 0x9b58b8
            data = img.read(0x400)
            n = len(data)
            if n == 0:
                log("Test: fread() finish(0).")
                log("> Done!")
                return _end_or_abort(port, frame_end(), "End", code)
            if ((n + 0xC) & 0x3F) == 0:
                log("NOTICE: fix read_byte[%d] + 1 byte 0xFF, for the mcu "
                    "bootloader in lower version." % n)
                data = data + b"\xFF"
            frame = frame_page(page, data)


def _abort_keep_code(port, code):
    """Send <Abort> after a page write that failed once <start> had gone
    out, and return code whatever the Abort does.  Never used after a failed
    <End>: every page is there then,
    and an Abort could discard a complete image."""
    try:
        _end_or_abort(port, frame_abort(), "Abort", code)
    except BaseException as e:
        log("EXCEPTION while sending Abort: %r" % (e,))
    return code


def _end_or_abort(port, frame, name, code):
    """0x9b5930 / 0x9b5b20 .. 0x9b5ab8."""
    log("> Sending <%s> command..." % name)
    tries = 2
    port.clear_rx()
    if name == "End":
        # Set before the write, so a partly written <End> counts as sent.
        port.end_sent = True
    while True:
        ret, err = port.send(frame)
        if ret < len(frame):
            log("> Error while sending %d <End/Abort> command." % ret)
            return 10
        for _ in range(0x4E2):
            _sleep(0.002)
            n, err, buf = port.recv_frame()
            if n > 0:
                rc, cmd, off, length = boot_parse(buf, n)
                if rc < 0:
                    log("ERROR: parse_recvBuf() = %d." % rc)
                elif cmd == 1 and (length & 0xFF) == 2 and buf[off] == 2:
                    log("<%s> acknowledged" % name)
                    return code
        if tries == 1:
            log("> Error, no ok receive, timeout(5s) and exit!!!")
            return 11
        tries = 1


# ---------------------------------------------------------------- image check

def find_image_dicts(data):
    """Every offset where a zlib stream inflates to a Klipper data dict.

    Candidates are offsets holding a valid zlib header (CMF 0x78, header
    check (CMF*256+FLG) % 31 == 0); a candidate counts when it inflates to
    the end of its stream and the result is a JSON object with "config"
    and "commands" objects.  Returns [(offset, compressed bytes, doc)]."""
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
            end = len(data) - len(d.unused_data)
            found.append((off, bytes(data[off:end]), doc))
    return found


def check_image(path):
    """Box application image checks.  Returns a dict describing it."""
    try:
        with open(path, "rb") as f:
            data = f.read()
    except OSError as e:
        raise Stop("cannot read image %s: %s" % (path, e))
    size = len(data)
    if size < 8:
        raise Stop("image shorter than 8 bytes: %s" % path)
    if size > IMAGE_MAX_SIZE:
        raise Stop("image is %d bytes, more than 0x%X" % (size, IMAGE_MAX_SIZE))
    sp, rv = struct.unpack("<II", data[:8])
    if sp & 3 or not (SP_LOW_EXCLUSIVE < sp <= SP_HIGH):
        raise Stop("first word 0x%08X is not a 4-aligned stack pointer in "
                   "0x%08X < SP <= 0x%08X" % (sp, SP_LOW_EXCLUSIVE, SP_HIGH))
    if not (rv & 1) or not (IMAGE_BASE <= (rv & ~1) < IMAGE_BASE + size):
        raise Stop("second word 0x%08X is not a Thumb reset vector inside "
                   "0x%08X..0x%08X" % (rv, IMAGE_BASE, IMAGE_BASE + size))
    dicts = find_image_dicts(data)
    if len(dicts) != 1:
        raise Stop("image holds %d embedded Klipper dicts (offsets %s); "
                   "exactly one is required"
                   % (len(dicts), ", ".join("0x%x" % d[0] for d in dicts)))
    off, blob, doc = dicts[0]
    mcu = dict_mcu(doc)
    if mcu != EXPECTED_MCU:
        raise Stop("image dict at 0x%x names MCU %r, not %r"
                   % (off, mcu, EXPECTED_MCU))
    return {"data": data, "size": size, "sp": sp, "rv": rv,
            "dict_off": off, "dict_blob": blob, "doc": doc, "mcu": mcu,
            "version": doc.get("version")}


# ---------------------------------------------------------------- dry run

def dry_run(args):
    info = check_image(args.image)
    sp, rv, size = info["sp"], info["rv"], info["size"]
    out = []
    out.append("# box_flash.py --dry-run: no port is opened")
    out.append("# image %s, %d bytes, SP 0x%08X, reset vector 0x%08X"
               % (args.image, size, sp, rv))
    if args.boot_port is None:
        out.append("# step 1  serial_init(%s, 0): open O_RDWR|O_NOCTTY|O_NONBLOCK, "
                   "F_SETFL 0, TCSETS2 BOTHER speed 0, tcflush(TCIOFLUSH), fd kept"
                   % args.klipper_port)
        out.append("# step 2  identify (dict fetch) on %s; first frame, seq 0x10, "
                   "offset 0; later frames carry the seq of the last valid reply "
                   "and the offset reached" % args.klipper_port)
        out.append("TX klipper identify(seq=0x10, offset=0): "
                   + identify_frame(0x10, 0).hex(" "))
        out.append("# step 3  commands['reset'] from the inflated dict")
        out.append("# step 4  serial_init(%s, 0), fd kept" % args.klipper_port)
        if args.dry_run_msgid is None:
            out.append("# step 5  reset frame: 07 seq msgid F0 crc_hi crc_lo 7E "
                       "(give --dry-run-msgid to print it)")
        else:
            b = checked_reset_msgid(args.dry_run_msgid)
            out.append("# step 5  reset frame, first send (seq 0x10), dict value %d "
                       "-> msgid byte 0x%02X" % (args.dry_run_msgid, b))
            out.append("TX klipper reset(seq=0x10, msgid=0x%02X): " % b
                       + reset_frame(0x10, b).hex(" "))
        out.append("# step 6  wait: 15 x (1 s sleep, glob %s)"
                   % " , ".join(boot_globs()))
    out.append("# step 7  serial_init(<bootloader port>, 0), fd kept")
    out.append("# step 8  bootloader session at 115200 8N1")
    out.append("TX boot basic: " + frame_basic().hex(" "))
    out.append("TX boot start(size=%d): " % size + frame_start(size).hex(" "))
    f = io.BytesIO(info["data"])
    data = f.read(0x400)
    out.append("TX boot page 0 (%d data bytes): " % len(data)
               + frame_page(0, data).hex(" "))
    page = 0
    while True:
        page += 1
        data = f.read(0x400)
        if not data:
            break
        note = ""
        if ((len(data) + 0xC) & 0x3F) == 0:
            data += b"\xFF"
            note = ", +1 byte 0xFF"
        out.append("TX boot page %d (%d data bytes%s): "
                   % (page, len(data), note) + frame_page(page, data).hex(" "))
    out.append("TX boot end: " + frame_end().hex(" "))
    out.append("# sent instead of <End> only after a page timeout (code 9), "
               "a failed page write (code 8), when the first read returns 0 "
               "bytes, or after an exception inside the session:")
    out.append("TX boot abort: " + frame_abort().hex(" "))
    print("\n".join(out))
    return 0


# ---------------------------------------------------------------- post check

def post_flash_check(usb_path, info):
    """Wait for the Box to come back as Klipper on usb_path and compare its
    dict with the image's.  Only reports; never changes the result."""
    log("post-flash check: waiting up to %d s for a Klipper Box link on "
        "USB port %s" % (POST_CHECK_SECONDS, usb_path))
    release_exclusive()
    link = None
    for _ in range(POST_CHECK_SECONDS):
        _sleep(1.0)
        cands = []
        for n in by_id_names():
            if not _matches(n, BOX_PATTERNS):
                continue
            try:
                if usb_port_path(os.path.join(BY_ID, n)) == usb_path:
                    cands.append(n)
            except Stop:
                continue
        if len(cands) == 1:
            link = os.path.join(BY_ID, cands[0])
            break
        if len(cands) > 1:
            log("RESULT post-flash check: more than one Box link on %s: %s"
                % (usb_path, ", ".join(cands)))
            return False
    if link is None:
        log("RESULT post-flash check: no Klipper Box link appeared on %s "
            "within %d s" % (usb_path, POST_CHECK_SECONDS))
        return False
    log("post-flash check: Box is back as %s" % link)
    try:
        serial_init_baud0(link)
        raw, complete = dict_fetch(link)
        if not complete:
            log("RESULT post-flash check: dict fetch from %s did not "
                "complete" % link)
            return False
        doc = parse_dict(raw, link)
    except Stop as e:
        log("RESULT post-flash check: %s" % e)
        return False
    mcu, ver = dict_mcu(doc), doc.get("version")
    log("post-flash check: running firmware version %r, MCU %r" % (ver, mcu))
    log("post-flash check: image dict version %r, MCU %r"
        % (info["version"], info["mcu"]))
    same_blob = raw == info["dict_blob"]
    log("post-flash check: identify data %s the image's embedded dict"
        % ("is byte-identical to" if same_blob else "differs from"))
    ok = mcu == info["mcu"] and ver == info["version"] and same_blob
    log("RESULT post-flash check: %s" % ("MATCH" if ok else "MISMATCH"))
    return ok


# ---------------------------------------------------------------- main

def _common_checks(args):
    info = check_image(args.image)
    log("image %s: %d bytes, SP 0x%08X, reset vector 0x%08X, dict at 0x%x, "
        "version %r, MCU %r" % (args.image, info["size"], info["sp"],
                                info["rv"], info["dict_off"], info["version"],
                                info["mcu"]))
    if not _platform_ok():
        raise Stop("flashing needs Linux (termios2 ioctls)")
    check_services()
    return info


def _flash_and_check(boot, args, info, usb):
    stats = FlashStats()
    log("flashing firmware to %s" % boot)
    serial_init_baud0(boot)
    code = flash(boot, args.image, info["data"], stats)
    log("result code %d" % code)
    if code == 0:
        # Report only: nothing raised in the check may change the result.
        try:
            post_flash_check(usb, info)
        except BaseException as e:
            log("RESULT post-flash check: ended by %r; flash result stays 0"
                % (e,))
    else:
        log("flash did not finish; the Box stays in its bootloader.  Recover "
            "with: box_flash.py --boot-port %s --image %s" % (boot, args.image))
    return code


def run(args):
    info = _common_checks(args)
    port = args.klipper_port
    link = box_link_for(port)
    usb = usb_port_path(port)
    log("Klipper port %s: link %s, USB port %s" % (port, link, usb))
    pre = boot_devices()
    if pre:
        raise Stop("bootloader device(s) already present: %s; refusing"
                   % ", ".join(pre))
    serial_init_baud0(port)
    raw, complete = dict_fetch(port)
    if not complete:
        raise Stop("dict fetch did not complete (1000-poll limit)")
    doc = parse_dict(raw, port)
    live_mcu = dict_mcu(doc)
    log("live dict: version %r, MCU %r" % (doc.get("version"), live_mcu))
    if live_mcu != EXPECTED_MCU:
        raise Stop("live dict on %s names MCU %r, not %r; refusing"
                   % (port, live_mcu, EXPECTED_MCU))
    if live_mcu != info["mcu"]:
        raise Stop("live MCU %r differs from the image MCU %r; refusing"
                   % (live_mcu, info["mcu"]))
    value = reset_value(doc)
    msgid = checked_reset_msgid(value)
    log("reset command id = %d (0x%02X)" % (value, msgid))
    serial_init_baud0(port)
    reset_box(port, msgid)                          # result unused (0x75b4c4)
    boot = wait_bootloader(link, usb)
    if not boot:
        raise Stop("timeout: no bootloader device", 2)
    release_exclusive()                             # the Klipper tty is gone
    return _flash_and_check(boot, args, info, usb)


def run_boot_port(args):
    info = _common_checks(args)
    found = boot_devices()
    if len(found) != 1:
        raise Stop("exactly one bootloader device is required, found %d: %s"
                   % (len(found), ", ".join(found) or "none"))
    if os.path.realpath(found[0]) != os.path.realpath(args.boot_port):
        raise Stop("--boot-port %s is not the bootloader device present "
                   "(%s); refusing" % (args.boot_port, found[0]))
    boot = found[0]
    usb = usb_port_path(boot)
    log("Device already in bootloader mode, skipping reset: %s on USB port %s"
        % (boot, usb))
    return _flash_and_check(boot, args, info, usb)


HELP_EPILOG = """\
operator procedure (on the printer, over ssh):

  1. Copy box_flash.py and the image to the printer, e.g. /home/qidi/.
     Only the Python 3.9 standard library is used:
       /usr/bin/python3  or  /home/qidi/klippy-env/bin/python

  2. Stop the services (box_flash.py refuses while any is active and never
     stops them itself):
       sudo systemctl stop qidi-client moonraker klipper
       systemctl is-active klipper moonraker qidi-client
     All three lines must read inactive (or failed).

  3. Find the Box link (never the mainboard, usb-Klipper_stm32f407xx_* or
     usb-Klipper_QIDI_MAIN_*, which is refused):
       ls -l /dev/serial/by-id/

  4. Check the frames without opening a port:
       python3 box_flash.py --klipper-port X --image FILE --dry-run

  5. Flash under nohup, so a lost ssh session does not end the run (there
     is no tmux or screen on the printer).  The user needs read/write
     access to the tty (root, through sudo, has it):
       sudo nohup /usr/bin/python3 /home/qidi/box_flash.py \\
           --klipper-port /dev/serial/by-id/usb-Klipper_QIDI_BOX_... \\
           --image /home/qidi/FILE --log /home/qidi/box_flash.log \\
           > /home/qidi/box_flash.out 2>&1 &
       tail -f /home/qidi/box_flash.log
     Exit status 0 and "result code 0" mean <End> was acknowledged; the
     log then ends with the post-flash check (RESULT ... MATCH/MISMATCH).

  6. Recovery.  If a run stops after the reset (the Box then shows only a
     *_Virtual_ComPort_* link in /dev/serial/by-id), flash it again from
     its bootloader:
       sudo nohup /usr/bin/python3 /home/qidi/box_flash.py \\
           --boot-port /dev/serial/by-id/usb-..._Virtual_ComPort_... \\
           --image /home/qidi/FILE --log /home/qidi/box_flash-recover.log \\
           > /home/qidi/box_flash-recover.out 2>&1 &
     Exactly one bootloader device must be present.

  7. Put stock back: run step 5 (or step 6 from the bootloader) with
       --image QD_MAX4_BOX_02.03.01.21_20260124.bin
     from the QD_MAX4_01.01.07.02 firmware bundle.

  8. Point the two serial: lines of box.cfg at the Boxes' new
     /dev/serial/by-id names (the chip serial stays with its section),
     then start the services again, in this order:
       sudo systemctl start qidi-client
       sudo systemctl start moonraker
       sudo systemctl start klipper

exit status: 0 done; 2..11 qidiclient's flash result codes; 12 exception
in the session, Abort sent; 1 refused or stopped before the bootloader
session (2 also for "no bootloader device").  Exit status 0 is the flash
result only: the post-flash check is report-only, so read the last
"RESULT post-flash check:" line of the log as well.
"""


def main(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__.split("\n")[0],
        epilog=HELP_EPILOG,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    which = ap.add_mutually_exclusive_group(required=True)
    which.add_argument("--klipper-port",
                       help="/dev/serial/by-id/usb-Klipper_QIDI_BOX_... of "
                            "the one Box to flash")
    which.add_argument("--boot-port",
                       help="/dev/serial/by-id/<bootloader link> of a Box "
                            "already in its bootloader (recovery)")
    ap.add_argument("--image", required=True, help="Box application image")
    ap.add_argument("--log", help="log file (default /tmp/box_flash-"
                                  "<date>-<time>-<pid>.log)")
    ap.add_argument("--dry-run", action="store_true",
                    help="print the frames as hex, open no port")
    ap.add_argument("--dry-run-msgid", type=int,
                    help="with --dry-run: dict value of commands['reset'] "
                         "to print the reset frame for")
    args = ap.parse_args(argv)
    if args.dry_run_msgid is not None and not args.dry_run:
        ap.error("--dry-run-msgid needs --dry-run")
    try:
        if args.dry_run:
            return dry_run(args)
        open_log(args.log or default_log_path())
        log("box_flash.py, Python %s, argv %s"
            % (sys.version.split()[0], " ".join(sys.argv if argv is None
                                                 else argv)))
        if args.boot_port is not None:
            return run_boot_port(args)
        return run(args)
    except Stop as e:
        log("STOP: %s" % e)
        return e.status
    except KeyboardInterrupt:
        log("STOP: interrupted (outside the bootloader session)")
        return 130
    except OSError as e:
        log("STOP: %s" % e)
        return 1
    finally:
        close_kept_fds()
        f = LOG["file"]
        if f is not None:
            try:
                f.close()
            except Exception:
                pass
            LOG["file"] = None


if __name__ == "__main__":
    sys.exit(main())
