# QIDI Box firmware

Firmware source for the QIDI Box, the filament unit of the QIDI Max 4, with fixes for the
faults in the version QIDI ships (02.03.01.21).

The Box is an STM32F401xC running Klipper, with six QIDI modules on top: auto-feed, stepper
extensions, interrupt buttons, static outputs, EXTI dispatch and an FM17550 RFID reader.

`BOX_VARIANT=fixed ./build.sh` builds the firmware, `klipper/out-fixed/klipper.bin`, which
reports its USB product string as `QIDI_BOX_V2_1.2.1-F6`. The prebuilt image is on the
[releases page](../../releases).

## Updating the Boxes

Linux or macOS:

```sh
curl -fsSL https://raw.githubusercontent.com/zombu4/qidi-box-firmware/main/install.sh | bash
```

Windows PowerShell:

```powershell
irm https://raw.githubusercontent.com/zombu4/qidi-box-firmware/main/install.ps1 | iex
```

It asks for the printer's IP address once and logs in with QIDI's default SSH login (`qidi` /
`qiditech`). Only if the printer refuses that does it ask for the user and password; a typed
password is remembered (in the system keyring, or in a file readable only by you where there is
none). After that, run
`qidi-box-update` to update to the newest release; `--dry-run` checks everything and changes
nothing.

It finds the Boxes itself: after logging in it reads the printer's `box.cfg`, which has one
`[mcu mcu_boxN]` section per Box, lists each one with its chip serial, the firmware it runs and
whether it already runs the release, and asks whether to update all of them or particular ones
(one Box: yes or no). `--all` or `--box N` answers that without asking.

What it does: logs in, downloads the newest release and checks every file against its
`SHA256SUMS`; refuses while the printer is printing, paused or busy, or while a configured Box
is missing from USB; stops the printer's services; flashes the chosen Boxes, highest number
first, on the printer with `tools/box_flash.py`, accepting a Box only when the flash succeeded
and the restarted Box reports the image's own identify data; points `box.cfg` at the Boxes' new
USB names; starts the services and waits for Klipper. On a failure it points `box.cfg` at whichever
Boxes are on USB, puts the printer back into service and prints the recovery steps — except
while a flash may still be running, when it leaves the services stopped and says so, because
the printer's own client must not meet a Box mid-flash. Needs Python 3.8 or newer on your computer.
Tested from macOS; the Linux and Windows paths are written but have not been run there yet.

### Printer host fix

The same run also offers a fix for the printer itself, not the Boxes. QIDI's
`klippy/extras/stepper_enable.py` on the printer turns a motor on 300 ms before it moves. When the
printer has been idle, Klipper schedules the move only 0.25 s ahead (a homing move about 0.15 s),
so that moment has already passed when the command reaches the controller: the mainboard logs
`Timer too close`, and the fixed Box firmware counts the command as a late timer (`box_fault t=`).
The fixed file keeps QIDI's 300 ms whenever there is time for it, otherwise schedules the enable
0.1 s ahead of the controller's present time and of that motor's last disable, and never after
the move. On the printer it removed the `Timer too close` lines from homing; a Box feed after idle
was not yet observed with it.

The second file is Klipper's `klippy/gcode.py`. Klipper writes every g-code reply into a
pseudo-terminal (`~/printer_data/comms/klippy.serial`) that nothing on the Max 4 reads; once its
buffer is full, the write fails and `klippy.log` gets a `BlockingIOError` traceback, once per
Klipper start. The fixed file catches that case, logs one line ("g-code pty not read; replies
paused until input") and pauses the replies until something writes g-code into the terminal, as
Klipper already did after the first failure. On the printer, a flood of replies gave that line
and no traceback, and g-code written into the terminal afterwards still got its reply.

The updater lists each file's state (QIDI's original, installed, an older version of the fix, or
an unknown version) and asks once whether to install the files that can be; `--host-fix` or
`--no-host-fix` answers that. It writes a file only over QIDI's original or an older version of
its fix, recognised by sha256, so a file changed by a QIDI software update is reported and left
alone. It does so only on an idle printer whose Klipper is ready, after the Boxes if any are
flashed in the same run: it checks each upload's sha256, compiles and loads it with the printer's
own Klipper Python, keeps a backup of each file in `~/qidi-box-update`, replaces the files,
restarts the printer's services once and waits for Klipper. If Klipper does not come back ready,
every replaced file is put back. Being ready shows the files load; the motor timing itself only
runs when a motor moves. `qidi-box-update --revert-host-fix` puts QIDI's originals back (the
release carries them as `stepper_enable.qidi.py` and `gcode.qidi.py`). When a fix changes, the
sha256 of its previous version goes into `HOST_FIXES` in `tools/update_boxes.py`, so the updater
still recognises it.

### Print-start purge (optional)

QIDI's `CHECK_HOTEND_AND_FLUSH` macro (`~/printer_data/config/klipper-macros-qd/filament.cfg`)
purges three times in a row at the start of a print with the Box: 50 mm, then 60 mm twice. The
updater offers, as its own question (default no), to make that one purge of 60 mm. It changes
exactly two lines of the printer's own file, and only when that file is QIDI's (checked by
sha256); the result must have the expected sha256 too, so a file changed by a QIDI update is
reported and left alone. No QIDI file is published for this: the updater makes the changed file
from the printer's. It is installed like the host fix (backup, one restart, put back if Klipper
does not come up ready). `--purge-fix` or `--no-purge-fix` answers the question;
`qidi-box-update --revert-purge-fix` puts QIDI's two lines back.

### Everything without asking

`--yes` never asks: it flashes every Box that does not run the release yet (or those named with
`--box`), and installs the host fix and the purge change wherever they can be installed;
`--no-host-fix` or `--no-purge-fix` still leaves that part out. The first run needs `--ip`, as
nothing is saved yet. From the one-liners:

```sh
curl -fsSL https://raw.githubusercontent.com/zombu4/qidi-box-firmware/main/install.sh | bash -s -- --yes --ip 192.168.1.50
```

```powershell
& ([scriptblock]::Create((irm https://raw.githubusercontent.com/zombu4/qidi-box-firmware/main/install.ps1))) --yes --ip 192.168.1.50
```

With `--yes` the Linux/macOS installer also runs without a terminal (cron, ssh without a tty).
The PowerShell form has not been run on Windows yet.

The one-liner trusts this repository and GitHub's TLS; everything it downloads after that is
checked against the release's checksums.

The default `./build.sh` builds the same tree with the fixes switched off. That is a
development reference for comparing behaviour; it is **not** QIDI's shipped image and is not a
way back to stock firmware, so it is not published.

## What was defective, and how it is fixed

Addresses and the machine code behind each entry are in [DEFECTS.md](DEFECTS.md).

| | Defect | Fix |
|---|---|---|
| **A** | A move-queue overflow returned with `PRIMASK` still set. Every interrupt stayed masked, so the Box stopped answering USB and vanished from the host with no reason reported — while the main loop kept kicking the watchdog, so it never reset either. The auto-feed queues moves the host does not know about, so the host's `move_count` budget cannot prevent it. | The queue is split by construction: auto-feed draws from its own pool, every entry returns to the pool it came from, and the host is told the size of its own pool only. A feed starts only with a full pool. An empty pool is reported as `MCB_ERROR code=9`. `move_alloc` waits with interrupts open and never in interrupt context. |
| **B** | The shutdown handler ran its restore block outside the `foreach_oid` loop, with the loop variable at zero: it read through NULL and could loop back into itself, ending in a watchdog reset instead of a reported reason. | The restore runs per oid, inside the loop. Shutdowns report their cause. |
| **C** | One card write set an authentication-skip flag that nothing ever cleared, so every later RFID read ran unauthenticated until the Box was reset. | The flag is cleared after the write it belongs to. |
| **D** | RFID replies carried the previous card's bytes, or a stale length; the transceive helper copied as many bytes as the reader's FIFO reported into 2–16 byte buffers; a dead register still passed the presence check. | Every failure answers zeroed data with a set length, and a success needs a selected, authenticated and read tag; reads are bounded to the caller's buffer. A SAK answer of the wrong length is counted (`sak=`), not acted on. The presence check is still the stock one, so a single dead register still passes it; a reader fault is now caught and recovered. |
| **E** | Auto-feed: `mcb_query` deleted the feed timer without re-arming it, killing a running feed; the `v == 0` and `lmax == 0` paths reported no error; `v`, `a` and `lmax` had no upper bound; one shared set of saved-stepper globals meant a second oid corrupted the first one's restore state. | The timer is re-armed, every error path sends `MCB_ERROR`, the parameters are bounded, and the saved state is per oid. At the end of a feed the stepper's clock is restored as soon as it is idle, also while the previous report is still being sent; steps still queued are dropped only after 10 s (was 2 s), and `MCB_DONE` counts only steps that moved. The feed is supplied as stock supplies it, one chunk of at most 128 steps per timer period, so it runs at stock's speed (F5 supplied up to 16 chunks per period, so the Box fed at the host's full 100 mm/s, where stock's supply works out at about 65 mm/s: 128 steps per 8.4 ms period at 13.6/3200 mm per step. On an unload from the extruder the extruder pulls back at 65 mm/s; on F5 the Box pulled at 100 mm/s, faster than the extruder let go, and the filament tightened and jammed. With F6, unload, load and eject work on the printer.) |
| **F** | `get_last_step_dir` returned the *next* direction and sent no response at all; `stepper_abort` left `position` over-reported and the waketime stale; `check_queue_empty` reported empty while the loaded move was still stepping. | The correct flag is returned and answered, `stepper_abort` corrects the position and frees every queued move (it does not set the needs-reset flag, which would silently discard the host's next `queue_step`), and the emptiness test covers the loaded move. |
| **G** | The EXTI tables were indexed by pin number within the port, so PA3 and PB3 both claimed line 3 and the second configuration silently disabled the first. The press count was cleared with interrupts enabled, losing presses. `config_irq_button` never called `oid_alloc`. | The STM32 has one EXTI line per pin number, so two such buttons cannot both work; a second pin on an occupied line is now reported (`EXTI line N reassigned`) instead of silent. The count is cleared with interrupts masked, duplicate oids are warned about rather than refused, and a shutdown handler masks every configured EXTI line. |
| **H** | A static output ignored its `default_value`, `max_duration` and `clock`: it switched the moment the command arrived and held its level through a shutdown. Used by QIDI's air-core heater module. | The change is scheduled for its clock, a pin left away from its default past `max_duration` returns to it and is counted (`sout=`/`soid=`), and a shutdown handler returns every static output to its default. |
| **I** | `reset_reason_get` never wrote RMVF, so the reset flags accumulated and the answer described everything since the Box was last unplugged, not the last reset. | **Not fixed.** `RCC->CSR` is captured once at boot and reported from that copy, but RMVF is still not written, so the flags still accumulate until a power-on reset. Clearing them is held back because it is not established whether QIDI's bootloader reads them. |
| **J** | Three timing faults that upstream Klipper reports were replaced by silent clamps: a timer scheduled into the past, a reschedule far behind, and a soft-I²C NACK that let the transfer continue and still reported success. | Each is reported and counted; the NACK fails the transfer. |
| **K** | A timed-out hardware I²C transfer was reported as a success: `command_i2c_read` answered with an uninitialised stack buffer, and `modify_bits` wrote that buffer back to the device. | The failure reaches the host. A slave holding SDA low is recovered by a bus clear (`clr=`, `clrs=`). |
| **M** | `max_duration` did nothing on a hardware-PWM output: once the host stopped queueing updates the last value stayed applied for as long as the Box had power. A late soft-PWM update shut the Box down instead — the failure that stops a print with "Missed scheduling of next digital out event". | A late refresh puts the pin to its default (heater off), counts it (`dout=`/`doid=`, `pwm=`/`poid=`) and applies the next update. The hard-PWM safety timeout is armed as upstream arms it. The host's 5 s window is raised to 10 s on the Box, so a busy printer does not drop the heater; over-temperature protection is the Box's own thermistor range check, whose limit the printer sends at start-up (130 °C in its `box.cfg`) and which keeps working when the host goes quiet. |
| **N** | The RFID transceive wait had no counter and no time limit, and never tested the chip's error bit. With an unresponsive reader it spun inside a task, stopping the watchdog kick with it, so the Box took a watchdog reset. | The wait is bounded, with a limit that stays correct across the 32-bit clock wrap. |

`L` needs no fix: `sensor_bulk_status` and `sensor_bulk_data` are declared in the protocol
dictionary but the linker dropped their encoders, so the firmware cannot send them.

The rule behind the fixes: correct the cause; where a fault can still happen, recover and keep
printing with it reported; shut down only where carrying on would be unsafe. The counters
appear in the `box_fault`, `box_fault2` and `box_fault3` lines in the host's `klippy.log`.

The command set, and the meaning of every stock response, is unchanged. One response is added,
`MCB_ERROR oid=%c code=%c`, plus the report lines above.

### Version reported to the printer

The fixed build reports `QIDI_BOX_V2_1.2.1-F6`, so the settings menu shows `02.03.01.21-F6`.
`qidiclient` compares the four numbers with its newest Box update file and re-flashes a Box that
differs; it parses each field with `std::stoi`, which stops at the `-`, so the numbers still
match and the stock image is not pushed back. Because `qidiclient` writes `box.cfg` from the
`/dev/serial/by-id` names, the `serial:` lines of the Box MCUs change with the tag.

## Building

Toolchain: GNU Arm Embedded **10.3-2021.10** (gcc 10.3.1), the release the stock image names in
its own `build_versions` string. Another gcc builds working firmware, but not the same
instructions.

```sh
CROSS_PREFIX=/path/to/gcc-arm-none-eabi-10.3-2021.10/bin/arm-none-eabi- ./build.sh
CROSS_PREFIX=... BOX_VARIANT=fixed ./build.sh
```

Unpack the toolchain into `./toolchain/` instead and `./build.sh` finds it. The release is at
<https://developer.arm.com/downloads/-/gnu-rm>.

CI builds both variants from a clean checkout on every push. On a `v*` tag it publishes a
release with the fixed image, `tools/update_boxes.py`, `tools/box_flash.py`, the four printer
host files from `host/` (checked against their pinned sha256 first) and their `SHA256SUMS`.

## Flashing

The Box is flashed from the printer over QIDI's bootloader protocol (`tools/box_flash.py`,
which `qidi-box-update` runs for you), or over SWD. A Box that does not come back is
recovered through its bootloader (`box_flash.py --boot-port`) or with an SWD probe; QIDI's own
Box image is in `/home/qidi/update/` on the printer.

Flashing firmware to a device is done at your own risk.

## Layout

```
build.sh      builds either variant
install.sh    one-line installer of the updater (Linux, macOS)
install.ps1   one-line installer of the updater (Windows)
tools/        update_boxes.py (the updater) and box_flash.py (per-Box flasher, runs on the printer)
host/         printer host fix: stepper_enable.py, gcode.py (fixed) and their .qidi.py (QIDI's)
src/          the six QIDI Box modules
klipper/      upstream Klipper (ae227d485cda) with the Box modifications
DEFECTS.md    the defects, with addresses
NOTICE        authorship, provenance, why the licence is GPLv3
```

## Licence

GNU GPL version 3. The Box runs Klipper, which is GPLv3, so this is a derivative of it and
carries the same licence — including the obligation on anyone who redistributes it, or an image
built from it, to pass on the corresponding source. See [NOTICE](NOTICE).
