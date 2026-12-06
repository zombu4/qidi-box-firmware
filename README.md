# QIDI Box firmware

Firmware source for the QIDI Box, the filament unit of the QIDI Max 4, with fixes for the
faults in the version QIDI ships (02.03.01.21).

The Box is an STM32F401xC running Klipper, with six QIDI modules on top: auto-feed, stepper
extensions, interrupt buttons, static outputs, EXTI dispatch and an FM17550 RFID reader.

`BOX_VARIANT=fixed ./build.sh` builds the firmware, `klipper/out-fixed/klipper.bin`, which
reports its USB product string as `QIDI_BOX_V2_1.2.1-F4`. The prebuilt image is on the
[releases page](../../releases).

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
| **D** | RFID replies carried the previous card's bytes, or a stale length; the transceive helper copied as many bytes as the reader's FIFO reported into 2–16 byte buffers; a dead register still passed the presence check. | Buffers are cleared and lengths set on every path, reads are bounded to the caller's buffer, the SAK is checked, and the presence check tests both registers. |
| **E** | Auto-feed: `mcb_query` deleted the feed timer without re-arming it, killing a running feed; the `v == 0` and `lmax == 0` paths reported no error; `v`, `a` and `lmax` had no upper bound; one shared set of saved-stepper globals meant a second oid corrupted the first one's restore state. | The timer is re-armed, every error path sends `MCB_ERROR`, the parameters are bounded, and the saved state is per oid. |
| **F** | `get_last_step_dir` returned the *next* direction and sent no response at all; `stepper_abort` left `position` over-reported and the waketime stale; `check_queue_empty` reported empty while the loaded move was still stepping. | The correct flag is returned and answered, `stepper_abort` corrects the position and sets the needs-reset flag, and the emptiness test covers the loaded move. |
| **G** | The EXTI tables were indexed by pin number within the port, so PA3 and PB3 both claimed line 3 and the second configuration silently disabled the first. The press count was cleared with interrupts enabled, losing presses. `config_irq_button` never called `oid_alloc`. | Line ownership is per port, the count is cleared with interrupts masked, duplicate oids are counted and warned about rather than refused, and a shutdown handler disables EXTI. |
| **H** | A static output held its level through a shutdown — nothing de-energised it. | A shutdown handler returns the pin to its default. |
| **I** | `reset_reason_get` never wrote RMVF, so the reset flags accumulated and the answer described everything since the Box was last unplugged, not the last reset. | The flags are cleared once they have been read. |
| **J** | Three timing faults that upstream Klipper reports were replaced by silent clamps: a timer scheduled into the past, a reschedule far behind, and a soft-I²C NACK that let the transfer continue and still reported success. | Each is reported and counted; the NACK fails the transfer. |
| **K** | A timed-out hardware I²C transfer was reported as a success: `command_i2c_read` answered with an uninitialised stack buffer, and `modify_bits` wrote that buffer back to the device. | The failure reaches the host. A slave holding SDA low is recovered by a bus clear (`clr=`, `clrs=`). |
| **M** | `max_duration` did nothing on a hardware-PWM output: once the host stopped queueing updates the last value stayed applied for as long as the Box had power. A late soft-PWM update shut the Box down instead — the failure that stops a print with "Missed scheduling of next digital out event". | A late refresh puts the pin to its default (heater off), counts it (`dout=`/`doid=`, `pwm=`/`poid=`) and applies the next update. The hard-PWM safety timeout is armed as upstream arms it. |
| **N** | The RFID transceive wait had no counter and no time limit, and never tested the chip's error bit. With an unresponsive reader it spun inside a task, stopping the watchdog kick with it, so the Box took a watchdog reset. | The wait is bounded, with a limit that stays correct across the 32-bit clock wrap. |

`L` needs no fix: `sensor_bulk_status` and `sensor_bulk_data` are declared in the protocol
dictionary but the linker dropped their encoders, so the firmware cannot send them.

The rule behind the fixes: correct the cause; where a fault can still happen, recover and keep
printing with it reported; shut down only where carrying on would be unsafe. The counters
appear in the `box_fault`, `box_fault2` and `box_fault3` lines in the host's `klippy.log`.

The command set, and the meaning of every stock response, is unchanged. One response is added,
`MCB_ERROR oid=%c code=%c`, plus the report lines above.

### Version reported to the printer

The fixed build reports `QIDI_BOX_V2_1.2.1-F4`, so the settings menu shows `02.03.01.21-F4`.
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

CI builds both variants from a clean checkout on every push, and attaches them to a release on
a `v*` tag.

## Flashing

The Box is flashed from the printer over QIDI's bootloader protocol, or over SWD. Keep a copy of
the image currently on the Box. A Box that does not come back is recovered through its
bootloader or with an SWD probe.

Flashing firmware to a device is done at your own risk.

## Layout

```
build.sh      builds either variant
src/          the six QIDI Box modules
klipper/      upstream Klipper (ae227d485cda) with the Box modifications
DEFECTS.md    the defects, with addresses
NOTICE        authorship, provenance, why the licence is GPLv3
```

## Licence

GNU GPL version 3. The Box runs Klipper, which is GPLv3, so this is a derivative of it and
carries the same licence — including the obligation on anyone who redistributes it, or an image
built from it, to pass on the corresponding source. See [NOTICE](NOTICE).
