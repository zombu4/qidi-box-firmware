# QIDI Box firmware

Fixed firmware for the QIDI Box, the filament unit of the QIDI Max 4, plus a one-command
updater that installs it. It fixes faults in the version QIDI ships (02.03.01.21). The fixed
version shows as `02.03.01.21-F8` in the printer's settings menu.

> Flashing firmware to a device is done at your own risk.

## Install / update

Run this on your computer, not on the printer.

**macOS or Linux**

```sh
curl -fsSL https://raw.githubusercontent.com/zombu4/qidi-box-firmware/main/install.sh | bash
```

**Windows PowerShell**

```powershell
irm https://raw.githubusercontent.com/zombu4/qidi-box-firmware/main/install.ps1 | iex
```

- It asks for your printer's IP address and uses QIDI's default login (`qidi` / `qiditech`).
  It asks for another login only if the printer refuses that one, and remembers it.
- It finds your Boxes and asks which ones to update.
- Later, run `qidi-box-update` to flash the newest firmware. To get a newer updater itself, run
  the install command again.
- You need Python 3.8 or newer. On Windows, if none is found, the installer adds Python 3.13.17
  for your user only (no administrator rights needed).
- Tested from macOS. The Linux and Windows paths have not been run there yet.

## What the updater does

1. Checks that the printer is not printing, paused or busy, and that every Box is connected.
2. Downloads the newest release and checks every file against its checksums.
3. Stops the printer's services.
4. Flashes the chosen Boxes and checks that each one restarts with the new firmware.
5. Updates the Boxes' USB names in `box.cfg`.
6. Restarts the services and waits for the printer to be ready.

If something goes wrong, it puts the printer back into service and prints the recovery steps.
If a flash may still be running, it leaves the services stopped and tells you so.

## Options

| Option | What it does |
|---|---|
| `--dry-run` | Check everything, change nothing |
| `--all` | Update every Box without asking which |
| `--box N` | Update Box N only (repeat for more than one) |
| `--force` | Flash even if the Box already has this version |
| `--yes` | Never ask: update the Boxes and install both printer fixes where possible |
| `--host-fix` / `--no-host-fix` | Install or skip the printer host fix |
| `--revert-host-fix` | Put QIDI's original host files back (no Box is touched) |
| `--purge-fix` / `--no-purge-fix` | Apply or skip the purge change |
| `--revert-purge-fix` | Put QIDI's purge back (no Box is touched) |
| `--ip ADDRESS` | Printer IP address |
| `--user NAME` | SSH user name |
| `--tag TAG` | Use a specific release (default: newest) |
| `--forget` | Delete the saved IP, login and host key |
| `--log FILE` | Where to write the log |

The password can also be given in the `QIDI_BOX_PASSWORD` environment variable.

To run without any questions straight from the installer (the first run needs `--ip`):

```sh
curl -fsSL https://raw.githubusercontent.com/zombu4/qidi-box-firmware/main/install.sh | bash -s -- --yes --ip 192.168.1.50
```

```powershell
& ([scriptblock]::Create((irm https://raw.githubusercontent.com/zombu4/qidi-box-firmware/main/install.ps1))) --yes --ip 192.168.1.50
```

The PowerShell form has not been run on Windows yet.

## Optional printer fixes

The updater also offers two changes to the printer itself. It asks before making either one,
keeps a backup, and leaves alone any file that a QIDI software update has changed.

- **Host fix:** stops `Timer too close` messages (seen gone during homing; not yet checked for a
  Box feed after idle) and an error traceback in `klippy.log`.
- **Purge change:** at the start of a print with the Box, purge once (60 mm) instead of three
  times (50 + 60 + 60 mm). Off unless you say yes or use `--yes`.

## What is fixed

- A Box dropping off USB ("Lost communication with MCU") with no reason given.
- Errors on the Box ending in a silent reset instead of a reported cause.
- Auto-feed stopping mid-feed, failing without an error, or losing track of its steps.
- RFID returning the previous spool's data, skipping authentication after a card write, or
  freezing the Box.
- Heaters and outputs staying on when the printer stops sending updates.
- Sensor communication failures being reported as good readings.
- Lost or wrong button presses and stepper position reports.
- Timing problems being hidden instead of reported.

A few minor items are not fixed; they are listed, with the technical details of every fault, in
[DEFECTS.md](DEFECTS.md).

The fixed firmware has been flashed to two Boxes and connects normally. Loading, unloading,
RFID and drying on it have not been checked yet.

## Safety

- **Do not start a print, edit `box.cfg` or unplug a Box while the updater runs.**
- It refuses to run while the printer is printing, paused or busy.
- Only one update at a time can run against a printer.
- A Box left in bootloader mode is recovered automatically only if the updater can identify it.
  Otherwise nothing is flashed and it prints the command to run on the printer.

## Flashing by hand

`qidi-box-update` normally does this for you. `tools/box_flash.py` runs **on the printer**, with
the `klipper`, `moonraker` and `qidi-client` services stopped. The image, `box-fixed.bin`, is on
the [releases page](../../releases).

```sh
python3 box_flash.py --klipper-port /dev/serial/by-id/usb-Klipper_QIDI_BOX_... --image box-fixed.bin
```

For a Box that is already in its bootloader:

```sh
python3 box_flash.py --boot-port /dev/serial/by-id/<bootloader link> --image box-fixed.bin
```

After a flash by hand the Box has a new USB name: change its `serial:` line in `box.cfg` to the
new `/dev/serial/by-id/usb-Klipper_QIDI_BOX_...` name before starting the services, or Klipper
will not connect. A Box can also be flashed or recovered with an SWD probe. QIDI's own Box image is in
`/home/qidi/update/` on the printer.

## Building from source

You need GNU Arm Embedded **10.3-2021.10**
([download](https://developer.arm.com/downloads/-/gnu-rm)). Unpack it into `./toolchain/`, or
point `CROSS_PREFIX` at it:

```sh
CROSS_PREFIX=/path/to/gcc-arm-none-eabi-10.3-2021.10/bin/arm-none-eabi- BOX_VARIANT=fixed ./build.sh
```

The firmware is written to `klipper/out-fixed/klipper.bin`.

Without `BOX_VARIANT=fixed`, the build has the fixes switched off. That is for development only:
it is **not** QIDI's original firmware and is not a way back to stock.

## Licence

GNU GPL version 3. The Box runs Klipper, which is GPLv3, so this is a derivative of it and
carries the same licence — including the obligation on anyone who redistributes it, or an image
built from it, to pass on the corresponding source. See [NOTICE](NOTICE).
