# QIDI Box firmware 02.03.01.21 — defects

This is the list of faults found in the firmware QIDI ships on the Box (version 02.03.01.21),
plus those found by a code review on 2027-01-01. The fixed firmware (F8, `box-fixed.bin`)
fixes most of them. What it does not fix comes first. The letters and FW numbers point to
the [technical details](#technical-details) further down.

## Not fixed

### To be fixed

| Item | What you would notice | Notes |
|---|---|---|
| E, open item 1: ending one feed can switch off a shared motor enable | Nothing with the Box's own `box.cfg`: its four motors have four separate enable pins | A fix would add a hold that can leave a motor driver powered |
| E, open item 2: a sensor read without a register prefix is retried after a bus error | Possibly one lost reading; whether the Box's humidity sensor reads this way is not known | That sensor's printer-side driver is not in this repository |
| F: the "last step direction" command returns the next direction and sends no reply | Nothing in normal use | Nothing in normal use depends on it |

### Left as QIDI has it, on purpose

| Item | What you would notice | Why it is kept |
|---|---|---|
| D: the tag type is never checked | A tag of another type fails to read | The fixed build counts the odd answer instead of changing the reply |
| D: the reader check passes when only one of its two tests fails | A partly failing tag reader can pass as working | Kept as QIDI has it |
| E: one motion chunk per timer tick | Auto-feed runs at about 65 mm/s (calculated), not the printer's 100 mm/s | Feeding faster jammed the filament on unload |
| G: two buttons on the same pin number share one interrupt | The first button stops working; the fixed build now warns | Kept so the same button setup works as with QIDI's firmware |
| I: the reset-reason flags are never cleared | "Why did the Box reset" can give an old or unknown reason | Clearing them could change what the bootloader sees |
| L: two sensor messages are declared but never sent | Nothing | The Box has none of the sensors that send them |

### Fixed in part

| Item | What you would notice | What is left |
|---|---|---|
| E: limits on feed speed, acceleration and length | Nothing in normal use | Speed is capped and an over-long feed is refused; there is no separate acceleration or length limit |
| G: button setup is not registered | Nothing with the Box's buttons | A repeated setup is warned about, not refused, so an existing printer setup keeps working |
| H: only one static-output change can wait at a time | Nothing: the Max 4 does not use static outputs | This limit is kept |
| J: four timing faults are smoothed over silently | A late Box carries on | The fault is now counted in the log, but the Box does not stop |
| FW-26 | In two rare cases a motor can stay powered after the printer stops talking | Left to the printer's own motor-off or shutdown |
| FW-37 | A rare failed spool-tag read | Keeping the tag data would change what the transfer routine returns |

## Fixed in F8

| Area | Items | What you would have noticed |
|---|---|---|
| USB drop-out | A, B | The Box drops off USB and Klipper says "Lost communication with MCU", or the Box resets silently; motors could stay powered |
| Spool tags (RFID) | C, D (no-reader data, length, overflow, write result), N, FW-15, FW-21, FW-28 to FW-31 | Tags stop reading after a write, the previous spool is shown, garbage tag data, or the Box freezes and resets |
| Auto-feed | E (status query, silent errors, ramp table, printer silence, shared state), FW-1 to FW-3, FW-6 to FW-8, FW-23, FW-24, FW-27, FW-34 to FW-36 | Auto-feed stops or never starts, fails without a message, the motor keeps turning, or the fed length is wrong |
| Stepper commands | F (set step clock, abort, queue empty), FW-4, FW-5 | The reported position is off |
| Buttons | G (lost press, query, range check, after shutdown), FW-10 to FW-12, FW-16, FW-18, FW-19 | Missed or false button presses, or a button stuck in the wrong state |
| Static output | H, FW-17, FW-20 | Nothing on a Max 4 (not used) |
| Sensor bus (I²C) | J (missing answer ignored), K, FW-13, FW-22, FW-32 | A wrong temperature or humidity shown as a good one |
| Heater and fan outputs | M, FW-25, FW-33 | An output stays on after the printer stops talking, or switches off at once |
| Messages | FW-9 | Nothing: this build never reaches it |

FW-14 (the card write result) was examined; the fix under D already covers it.

---

## Technical details

Each entry gives the address in the image and what the machine code does there. Entries
marked **re-checked** were read instruction by instruction against the image after the
module analysis reported them; the rest come from the recovered source and carry the
address to check.

Two of these explain a symptom seen on the Max 4: a Box drops off the USB bus
and the host's Klipper reports only "Lost communication with MCU", never a reason.

The source comments also cite defect letters past N (for example O and V). Those are
findings of the later line-by-line audit of the whole firmware rather than entries of this
list; each is described in full in the comment at the site that fixes it.

Items numbered FW-n come from a code review of 2027-01-01. They are described from the
source, not re-checked against the image. "Stock" means the code as QIDI ships it, which the
default build keeps; "F6" means the previous fixed build. The fixes are in the fixed build
F8 (build note `qidi-box-fixes-8`) only.

---

## A. Move-queue overflow masks interrupts permanently — re-checked

`move_alloc`, `0x080095e4`.

Upstream Klipper at the firmware's base commit:

```c
move_alloc(void)
{
    irqstatus_t flag = irq_save();
    struct move_node *mf = move_free_list;
    if (!mf)
        shutdown("Move queue overflow");
    move_free_list = mf->next;
    irq_restore(flag);
    return mf;
}
```

QIDI replaced the `shutdown()` with an `output()` and a NULL return. The image:

```
080095e6  mrs  r2, PRIMASK        ; irq_save
080095ea  cpsid i
080095ee  ldr  r4, [r3, #0]       ; mf = move_free_list
080095f0  cbz  r4, 0x80095fe      ; if (!mf) goto overflow
080095f6  msr  PRIMASK, r2        ; irq_restore   <-- the only restore
080095fa  mov  r0, r4
080095fc  pop  {r4, pc}
080095fe  ldr  r0, [pc, #12]      ; the "Move queue overflow" output encoder, 0x080102b0
08009600  bl   0x80083a4          ; command_sendf: buffers the message, sends nothing
08009604  b.n  0x80095fa          ; <-- jumps PAST the irq_restore
```

The overflow branch returns NULL **with `PRIMASK` still set**. Every interrupt stays
masked from that moment on, so the OTG_FS interrupt never fires again and the USB device
stops answering the host. The "Move queue overflow" message cannot get out either:
`command_sendf` only fills the transmit buffer and sets a wake flag, and the USB interrupt
that would drain it is masked. The host therefore sees the device vanish with no reason
given — which is what the printer's log shows.

The firmware's own protocol dictionary corroborates the change independently: "Move queue
overflow" is listed as an **output** message (id −27), not among the 47 `static_string_id`
shutdown strings where upstream's `shutdown()` would have put it.

QIDI also had to patch the two callers, because upstream's `move_alloc` cannot return at
all. Both now test for NULL and return silently — re-checked in the image:

* `command_queue_digital_out`, `0x0800a8f6`: `cbz r0, 0x800a912`, and `0x0800a912` is the
  function's `pop` epilogue. The scheduled pin change is dropped with no message.
* `command_queue_step`, `0x0800b52a`: `cbz r0, 0x800b572`, likewise the epilogue. The whole
  step block is dropped, so the position the host tracks and the position the motor
  reached diverge by that block's step count, and nothing says so.

One more site exists, and it is a second copy of the defect rather than a caller of it.
Upstream's `pwmcmds.c` also calls `move_alloc`; here the compiler inlined it into
`command_queue_pwm_out` (`0x0800d4ec`), so that function carries its own overflow path —
re-checked in the image:

```
0800d50e  mrs  r1, PRIMASK
0800d512  cpsid i
0800d516  ldr  r4, [r2, #0]       ; mf = move_free_list
0800d518  cbz  r4, 0x800d572      ; if (!mf) goto overflow
0800d51e  msr  PRIMASK, r1        ; the only restore
...
0800d572  ldmia.w sp!, {r3,r4,r5,lr}
0800d576  ldr  r0, [pc, #32]      ; the same output encoder, 0x080102b0
0800d578  b.w  0x80083a4          ; tail call to command_sendf
```

Same shape, same consequence: the overflow branch never reaches the `msr PRIMASK, r1`.
So a hard PWM update can mask interrupts permanently just as a stepper move can.
`bl 0x80095e4` — the out-of-line `move_alloc` — appears at `0x0800a8f2` and `0x0800b526`
and nowhere else.

The watchdog does not rescue the Box here. `PRIMASK` masks interrupts but not thread
execution, so the main loop keeps running and keeps kicking the watchdog
(`IWDG->KR = 0xAAAA` at `0x0800880e`, inside `run_tasks`). The Box stays powered and
apparently alive while being deaf on USB.

### Why the overflow is reachable at all — re-checked

Upstream Klipper makes that overflow unreachable by accounting, not by luck. The MCU
reports how many move slots it has in the `config` response (`move_count`), and the host
never has more moves in flight than that: `klippy/mcu.py` hands `move_count` to
`steppersync_alloc` and the step compressor respects it. So on stock firmware the free
list cannot run dry.

Two QIDI changes break that accounting.

1. **The queue now takes all of free SRAM.** `command_finalize_config` (`0x08009690`)
   raises upstream's slot cap from 1024 to 8192 — `cmp.w r2, #8192` at `0x080096ba`,
   against upstream's `alloc_chunks(move_item_size, 1024, &move_count)`. The loop also
   stops when the next slot would pass `dynmem_end`, the literal `0x2000fe00` at
   `0x080096f8`, and on 64 KiB of SRAM that limit is what it hits first, so the cap of
   8192 is never reached and the move queue claims every remaining byte of the heap. The
   count that survives is stored with `strh r4, [r6, #0]` at `0x080096ca` and is what the
   host is told.

2. **The Box queues moves the host did not send.** `mcb_feed_queue` (`0x0800b5cc`,
   recovered as `src/box_autofeed.c`) calls `command_queue_step` itself, from a
   Box timer, once per `rest_ticks` — 5 ms by default (`0x08009e4c`) — and each call hands
   over a chunk covering 40 ms of motion (`0x0800a168`). The profile is pushed into the
   stepper's move queue far ahead of real time, up to `MCB_MAX_CHUNKS` = 1024 chunks
   (`0x08009f9e`), and every one of those takes a slot out of the same `move_free_list`.
   The host has no idea they exist; its `move_count` budget does not cover them.

So on a Box that is running auto-feed, the host can be well inside its budget while the
free list is empty. The overflow then fires inside a timer callback, and the Box is deaf
from that instant.

There is a second effect in the same path: when `command_queue_step` takes the NULL branch
at `0x0800b52a` it returns without queuing, but `mcb_feed_queue` still credits
`m->sched_ticks` and `m->steps` as though the chunk had been queued, and still advances
`m->chunk_read`. The feed therefore believes it fed steps that were never queued.

## B. The MCB shutdown handler dereferences NULL — re-checked

`mcb_shutdown`, `0x08009090`, QIDI's `DECL_SHUTDOWN` body inlined into `run_shutdown`.

The restore block sits *after* the `foreach_oid` loop rather than inside it, so it runs
once with the loop variable at zero:

```
080090b6  movs   r4, #0                 ; r4 = NULL
080090ba  ldrb   r2, [r4, #17]          ; read a byte from absolute address 0x11
080090c4  bl     0x800bb9c              ; set_last_step_clk(that byte as an oid, ...)
080090da  bl     0x8009bd0              ; set_next_step_dir(...)
080090de  ldrb.w r2, [r4, #100]         ; read absolute 0x64
080090e2  ldrd   r1, r3, [r4, #92]      ; read absolute 0x5c and 0x60
080090ea  str    r3, [r1, #24]          ; store through *(uint32_t *)0x5c
```

Consequences, in order of severity:

1. The oid handed to `set_last_step_clk` comes from flash address `0x11`, inside the
   32 KiB bootloader area that is not part of this image. If it is not an allocated
   stepper oid, both calls take `oid_lookup.part.0` (`0x08009708`,
   `sched_shutdown(11)`), which longjmps back into `run_shutdown` — which reaches this
   same block again. That is an endless shutdown loop with interrupts masked, ending in a
   watchdog reset after about 512 ms.
2. The final store writes a word through whatever `*(uint32_t *)0x5c` happens to hold.
3. The Box's slot enable pins are not reliably de-energised on shutdown, because the real
   per-oid restore never runs.

So *any* shutdown condition on the Box — a heater fault, a scheduling miss, an emergency
stop — can end as a silent watchdog reset instead of a reported reason.

**Not yet settled:** whether the loop actually triggers depends on the byte at flash
`0x11`, which needs a dump of `0x08000000`–`0x08007fff` from the Box. Reading that byte
decides between "every shutdown becomes a silent reset" and "most shutdowns report
normally". Worth doing before drawing conclusions about how often this fires.

## C. RFID: one write disables authentication for good

`fm17550_write_card_cb`, `0x0800b228`, sets a flag at `0x200003aa` to 1. The only other
reference to that address in the whole image is the test in the block-read helper
(`0x0800fb9c`), which skips MIFARE authentication when it is set. Nothing clears it.
After one card write, every later tag read runs unauthenticated until the Box is reset.
Re-checked: those are the only two references to `0x200003aa` in all 168 functions.

## D. RFID: stale and over-long tag data

* `0x0800b148` — the "reader did not answer" path (status 2) transmits the data buffer
  without clearing it, so the host receives the previous card's bytes.
* `0x0800b1f4` — the select-failure path zeroes the buffer but leaves `data_len` alone.
  After a register dump it is still 32, so 16 zeros plus 16 bytes of whatever follows the
  buffer are sent.
* A tag that is not MIFARE Classic never has its SAK examined; authentication is
  attempted, fails quietly, and the reply still says status 1 with stale data.
* `0x0800ac5c`, `0x0800abf6` — the transceive helper copies as many bytes as the reader's
  FIFO level reports, with no bound, into caller buffers of 2 to 16 bytes. A MIFARE READ
  answers 18 bytes into a 16-byte buffer, so the two CRC bytes land on the status field at
  offset `0xf6` and the status the host is told is a CRC byte.
* `0x0800b134`, `0x0800b28c` — the reader presence check uses `&&` where `||` is meant, so
  one dead register still passes as healthy.
* `fm17550_write_card_cb` reports status 1 before the write happens, so a failed
  authentication, a missing ACK or a NAK all still report success. Its "no reader" path
  sends a `fm17550_read_card_return` (encoder `0x080102d0`) instead of a write return.

Further findings of the 2027-01-01 review:

* **FW-14** (card write reporting success): examined, not changed. The fixed build's
  `command_fm17550_write_card_cb` (`src/box_rfid.c`) already needs an ACK, a read-back and
  a matching `memcmp` before it answers OK.
* **FW-15** (stock and F6): `fm17550_task` cleared a reader's request flag after the tag
  select, wiping one the timer raised during it, and it stopped its scan at the first idle
  reader. **Fix** (`src/box_rfid.c`): the flag is cleared before the select, an idle reader
  is skipped, and only the timer asks for a pass; `command_query_fm17550` deletes the timer
  and clears the flag, so a cancelled query does not scan.
* **FW-28** (F6): in the card write, a SPI wait timeout during the register dump did not stop
  the write, and a card written and read back was then answered "no reader". **Fix**
  (`command_fm17550_write_card_cb`): such a timeout ends the command before the select, and a
  status of OK is kept when a fault comes later; the recovery still runs.

## E. MCB auto-feed

* `mcb_query`, `0x08009dc0`–`0x08009e36`, deletes the feed timer and writes a new waketime
  but never calls `sched_add_timer`. Sent during a feed it kills the feed permanently,
  leaving the stepper queue only partly fed. And since `rest_ticks` is only ever set here,
  `mcb_auto_start` without a preceding `mcb_query` leaves the oid armed forever.
* `MCB_ERR` is not sent on the `v == 0` and `lmax == 0` paths (`0x08009efa`, `0x08009f02`):
  they jump past the `MCB_ERR` at `0x08009fa4` straight to the state store, so the host
  gets state 4 and no error message. Only chunk-array overflow reports `MCB_ERR`.
* No upper bound on `v`, `a` or `lmax`; only `v != 0` and `lmax != 0` are checked.
* Accel/decel remainders of 1 to 7 steps underflow the 8-step floor (`0x0800a070`,
  `0x0800a2e4`) and burn all 1024 chunks.
* When the host stops talking for 5 s mid-feed the timer restores the stepper and
  de-energises, but does not abort the steps already queued, so the motor keeps running
  until the move queue drains.
* One shared set of saved-stepper globals (`0x20000250`, `0x2000024c`), so a second MCB oid
  corrupts the first one's restore state.

Not a defect, and kept as stock: `mcb_feed_queue` hands the stepper one chunk (at most 128
steps) per timer period (`0x0800b64e`, return at `0x0800b698`–`0x0800b6a8`). With the host's
period of 8.4 ms (`default_ticks` 8400 µs) that holds a feed to 128 steps per 8.4 ms, about
65 mm/s by calculation (13.6/3200 mm per step), below the host's `v_feed` of 100 mm/s. F5
treated the limit as a defect and supplied up to 16 chunks per period, so the Box fed at the
full 100 mm/s. On an unload from the extruder the extruder pulls back at 65 mm/s, so on F5 the
Box pulled faster than the extruder let go and the filament tightened and jammed. F6 supplies
one chunk per period again; unload, load and eject work with it on the printer.

Further findings of the 2027-01-01 review (`src/box_autofeed.c` unless another file is
named):

* **FW-1** (F6): a host step command tested whether a feed owned the stepper with interrupts
  on, so the feed's timer could take the stepper between the test and the write. **Fix:**
  `mcb_claim_stepper()` returns with interrupts off and no feed owning the stepper;
  `command_queue_step`, `command_set_next_step_dir`, `command_reset_step_clock`
  (`klipper/src/stepper.c`) and `command_stepper_abort` (`src/box_stepper_ext.c`) do their
  work before interrupts are enabled again.
* **FW-2** (stock and F6): two MCB objects may be started with the same enable pin, and the
  start or end of one switched the pin off under the other's running feed. **Fix:** the pin
  is driven to its disabled level only when no other feed is using it (`mcb_enable_user`,
  `mcb_deenergise`, `command_mcb_auto_start`).
* **FW-3** (stock and F6): steps dropped by a trsync stop stayed in the feed's count, so
  `MCB_DONE` and `mcb_query` reported steps that never ran. **Fix:** `stepper_stop`
  (`klipper/src/stepper.c`) counts what it drops and `mcb_steps_dropped` takes it out of the
  owning feed's count.
* **FW-6** (stock and F6): the limit A debounce added a rounded number of milliseconds per
  timer tick (a flat 5 for a period below 1 ms), so short periods started a feed early.
  **Fix:** `mcb_event_body` stores the clock at which the level was first seen and compares
  the elapsed time.
* **FW-7** (stock and F6): after the lead-in step, the rest of the first chunk was queued
  with the chunk's start interval rather than the interval of the step it resumes at.
  **Fix:** `mcb_feed_queue` starts the remainder at `interval + skip * add` and counts its
  time from that value.
* **FW-8** (stock and F6): `mcb_query` converted the period to ticks without a bound, so a
  large value wrapped 32 bits or broke the signed timer comparison. **Fix:**
  `command_mcb_query` limits the period to 1 s (`MCB_MAX_REST`) before the multiply, and the
  reply reports the period in force.
* **FW-23** (stock and F6): when `lmax` was too short for a full trapezoid,
  `mcb_auto_start` cleared its local copy of `v`, so the ramp had no speed cap. **Fix:**
  `command_mcb_auto_start` keeps `v` as the cap.
* **FW-24** (F6): `mcb_preempt_stepper` read the feed's state with its timer still able to
  run, which could lose an `MCB_DONE` or act on a state that had already changed. **Fix:**
  the state read and the timer removal are one interrupts-off section, and an object with no
  feed keeps its timer.
* **FW-26** (F6): after a host step command preempted a feed, `mcb_auto_abort` or
  `mcb_auto_start` switched off the enable pin under the host's own move. **Fix:** the preempt
  marks the object, and both commands then leave the pin alone; `mcb_config_stepper` keeps the
  mark, and a feed start, host silence, shutdown and a pin setup clear it. A preempted object
  that is aborted while armed, or a preempt that ends in `IDLE`, has no timer, so host silence
  does not de-energise the driver: a host disable, shutdown or a later feed does, as for an
  ordinary `stepper_enable` output.
* **FW-27** (stock and F6): two feeds sharing one enable pin with opposite polarity: the start
  of the second drove the pin to the level that disables the first. **Fix:**
  `mcb_event_body` treats this as a busy stepper, so the second waits and then reports
  `MCB_E_BUSY`.
* **FW-34** (F6): `mcb_query` read the state and stored the period with the feed timer able to
  run in between. **Fix:** both are one interrupts-off section.
* **FW-35** (stock and F6): a low and a high `set_limit_a` between two timer ticks were not
  seen, so the debounce did not restart and the low did not end the hold after a preempt.
  **Fix** (`command_set_limit_a`): a change of level is marked for the next tick, and a low
  clears the hold at once.
* **FW-36** (F6): `mcb_claim_stepper` reported a preempted feed when the feed had already
  ended by itself. **Fix:** `mcb_preempt_stepper` returns whether it ended one.
* **FW-37** (F6, came in with FW-21): a spool-tag block already read and checked was replaced
  with zeros and "no reader" when only the halt after it hit an SPI timeout. **Fix**
  (`command_fm17550_read_card_cb`): the SPI failure counter is noted before the halt; a failure
  in the halt alone still marks the reader faulty but keeps the block. **Limit:** an SPI timeout
  in the clean-up of the block read's last transfer, after its answer passed the SPI check,
  still discards the block; keeping it would change what the transfer routine returns.
* **To be fixed:**
  * A feed object that ends or aborts drives the shared enable pin inactive while another feed
    object on the same pin has handed its stepper to the host. The Box's `box.cfg` gives its
    four steppers four different enable pins; that the host makes one feed object per Box MCU
    rests on the host program's strings, not on its code. A fix would add a hold that can leave
    a driver energised.
  * A hardware I²C read with no register prefix is retried after a bus error in its data
    phase, so a device whose read pops a FIFO would lose the first attempt's bytes. The Box's
    only hardware I²C device is the AHT20; its host driver is not in this repository, so
    whether it reads with a prefix (FW-32 then stops the retry) is not known.

## F. Stepper extensions

* `get_last_step_dir`, `0x08009c20`, returns the *next* direction flag, not the last
  (`ubfx r0, r0, #1, #1` at `0x08009c44`), and sends no response at all although it is
  registered as command 40 — the dictionary declares no matching message, so the host
  receives nothing.
* `set_last_step_clk`, `0x0800bb9c`, writes only `next_step_time`: no `waketime`, no
  clearing of the needs-reset flag, no check that the stepper is idle. With
  `STEPPER_BOTH_EDGE = 1` a single-scheduled stepper never reads `next_step_time`, so for
  such a stepper the command only changes what `get_last_step_clk` reports. It also reads
  the cycle counter twice (`0x0800bbce`, `0x0800bbd0`), so the `diff` it reports is not
  `next_s - now`.
* `stepper_abort`, `0x0800bd84`, zeroes the step count at `0x0800bdb6` without correcting
  `position` at offset `0x30`, so `stepper_get_position` over-reports by the unexecuted
  steps of the loaded move. It sets no needs-reset flag and leaves the waketime stale, so
  a following `queue_step` without a reset runs from a waketime in the past.
* `check_queue_empty`, `0x0800bb08`, uses `cpsid`/`cpsie` rather than save/restore, and
  tests only the queue head, so it reports empty while the loaded move is still stepping.

Further findings of the 2027-01-01 review (`src/box_stepper_ext.c`):

* **FW-4** (F6): `set_last_step_clk` was accepted on an idle stepper that a feed owned, and
  the end of the feed then wrote its saved clock over the new one. **Fix:**
  `command_set_last_step_clk` refuses it with the "stepper busy" warning while a feed owns
  the stepper, and the feed keeps running.
* **FW-5** (stock and F6): for a single-scheduled (both edge) stepper, `get_last_step_clk`
  reported `next_step_time`, which the next move does not count from. **Fix:**
  `command_get_last_step_clk`, and the reply of `set_last_step_clk`, report the clock the
  next move counts from (`stepper_get_last_step_time`).

## G. Interrupt buttons

* The EXTI tables are indexed by the pin number within its port, so PA3 and PB3 both claim
  line 3. The second configuration overwrites the SYSCFG line selection and the handler
  table, and the first button silently stops working with no error.
* The button task (inlined at `0x08008738`–`0x08008768`) latches the count, sends the
  report, then clears it **with interrupts enabled** — unlike upstream's button task in
  the same function, which guards this. A press recorded while the report is being sent is
  zeroed and never reported.
* `config_irq_button`, `0x0800e950`, never calls `oid_alloc`, so the oid is unregistered
  and untyped and duplicates are accepted. The button count is never cleared and the
  command table has no `config_reset`, so a ninth configuration shuts the MCU down
  (shutdown string 35, "Too many irq buttons").
* `irq_button_query`, `0x0800d408`, reads the raw pin, bypassing the debounce, the latched
  state and the invert flag. On an unknown oid it returns silently instead of shutting
  down, so the host gets no response at all.
* `buttons_read`, `0x0800d678` (`buttons_read oid=%c pos=%u`), has no bounds check on
  `pos` — upstream checks it in `buttons_add` — and dereferences `base + pos*8 + 0x20` as a
  GPIO input struct.
* No shutdown handler, so EXTI stays live after a shutdown.

Further findings of the 2027-01-01 review:

* **FW-10** (stock and F6): the debounce timer preempts the EXTI handler, and between the
  handler's stores of the sample and the deadline it could report a new level without
  debounce. **Fix** (`irq_button_isr`, `src/box_irq_button.c`): the sample and the state
  update run with interrupts off.
* **FW-11** (stock and F6): `report_count` was cleared although `console_sendf` drops a
  message that does not fit, so the reports were lost. **Fix** (`irq_buttons_task`): the
  reports stay queued until the transmit buffer has room, and the task wakes itself until
  then.
* **FW-12** (stock and F6): with the report queue full the newest level was discarded, which
  could leave the host at the opposite level. **Fix** (`irq_button_event`): the newest
  queued level is removed instead, so the queue ends at the present level, at the cost of
  one press and release pair.
* **FW-16** (stock and F6): `buttons_read` narrowed `pos` to a byte before any range check,
  so `pos=256` read pin 0. **Fix** (`command_buttons_read`, `klipper/src/buttons.c`): the
  full value is checked.
* **FW-18** (stock and F6): the same narrowing let `config_buttons` with a count of 256 make
  an object with no pins, and `buttons_add` with `pos=256` set up pin 0. **Fix**
  (`command_config_buttons`, `command_buttons_add`, `klipper/src/buttons.c`): the full
  value is checked.
* **FW-19** (stock and F6): an `irq_button_query` reply that did not fit the transmit buffer
  was dropped while the host waited for it. **Fix** (`command_irq_button_query`,
  `irq_buttons_task`): the reply is held and sent once there is room.

## H. Static output

`config_static_out`, `0x08009654`, accepts `default_value` and `max_duration` and uses
neither; `queue_static_out`, `0x08009710`, accepts `clock` and discards it, writing the
pin immediately. The object is 12 bytes of which 4 are never touched. Upstream's
`digital_out` is still present and unchanged at `0x0800a85c`. The point of the separate
command appears to be a pin write that needs no move slot — so it cannot hit defect A —
and that works before `finalize_config`. The price is that the pin holds its level through
a shutdown, because neither command is marked as runnable in shutdown and there is no
shutdown handler.

Static outputs are used by QIDI's air-core heater module (`heater_air_core`), not by the
standard Max 4 configuration.

**Fix** (`src/box_static_out.c`, fixed build only): `default_value` and `max_duration` are
stored; `queue_static_out` schedules the change for its `clock` on the object's own timer,
or applies it at once when the clock has passed; a newer change replaces one still pending.
When the pin is left away from its default for longer than `max_duration`, it goes to the
default and the event is counted (`sout=`/`soid=` in `box_fault3`) — no shutdown. A
shutdown handler returns every static output to its default. Still no move slot is used.

Further findings of the 2027-01-01 review:

* **FW-17** (F6): the fault report left `sout_late` out of the sum that starts a report, so
  a static output timeout on its own was not reported. **Fix** (`box_fault_report_task`,
  `src/box_fix_report.c`): it is included.
* **FW-20** (F6): a level set by `config_static_out` away from `default_value` got no
  `max_duration` window and stayed on while the host sent no update. **Fix**
  (`command_config_static_out`, `src/box_static_out.c`): the window is armed at
  configuration. This guards a path that nothing on the present printer configures.

## I. The reset flags are never cleared

`command_reset_reason_get`, `0x0800d46c`, reads `RCC->CSR` (RCC base `0x40023800` from the
literal at `0x0800dabc`, `ldr r3, [r3, #116]`) and tests, in this order, LPWRRSTF,
WWDGRSTF, IWDGRSTF, SFTRSTF, PORRSTF, PINRSTF, reporting "LowPower",
"WindowWatchdog", "IndependentWatchdog", "Software", "PowerOn", "NRST_Pin" or
"Unknown". It never writes `RCC->CSR`, so RMVF is never set — and no other code in the
image writes it either: the RCC base appears as a literal at six addresses
(`0x080091b0`, `0x0800d4c8`, `0x0800dabc`, `0x0800de38`, `0x0800e794`, `0x0800eb38`) and
the only `str` instructions at offset `0x74` that objdump shows are at `0x080106f2`,
`0x08010832` and `0x080111b0`, all inside string and table data that its linear sweep
disassembled as code — `0x080111a0` onwards is the UTF-16 text of these very reset-reason
strings.

So the flags accumulate from one reset to the next until power is actually removed. Once
the Box has taken one watchdog reset, every later `reset_reason_get` answers
`IndependentWatchdog`, whatever caused the most recent reset. BORRSTF (bit 25) is never
tested at all, so a brown-out with no other flag set answers "Unknown".

This matters for diagnosis more than for operation: the answer tells you what has
happened to this Box since it was last unplugged, not what happened last.

## J. Timing faults are silently papered over

Upstream Klipper reports a timing fault rather than hiding it, because a micro-controller
that quietly runs late produces a print that is quietly wrong. This firmware removes three
of those reports and replaces each with a clamp. All three removals are corroborated by
the dictionary, which does not carry the corresponding shutdown strings while it does
carry their neighbours from the same source files.

* `sched_add_timer`, `0x08008240`. Upstream calls `try_shutdown("Timer too close")` when a
  timer is scheduled into the past. Here the test at `0x08008254` reads `DWT->CYCCNT`
  (base `0xe0001000`, literal at `0x080082a8`), and if `waketime - now - 2` is negative it
  reads the counter again and writes `now + 2` into the caller's own `add->waketime`. The
  late timer is moved about 2 ticks into the future and nothing is reported. "Timer too
  close" is not among the firmware's 47 shutdown strings.
* The SysTick timer dispatch, `0x0800dad0`, with `timer_dispatch_many`, `timer_set_diff`
  and `sched_timer_dispatch` inlined. Upstream's `try_shutdown("Rescheduled timer in the
  past")` is gone: between the `tru` test and the busy branch (`0x0800dbbc`–`0x0800dbe8`)
  there is no compare against the 1000 µs threshold and no shutdown call. A reschedule
  that has fallen that far behind is no longer reported. The string is absent from the
  dictionary.
* `i2c_software_send_byte`, `0x0800e064`. The ACK bit *is* read — SDA is sampled from
  `GPIOx_IDR` at `0x0800e178` and tested by `cbnz r4, 0x800e238` at `0x0800e1d2` — but
  upstream's `shutdown("soft_i2c NACK")` is replaced by a tail call to `command_sendf` at
  `0x0800e240` with the `!!warnning:%s` encoder (`0x080103b8`) and the text "soft_i2c
  NACK" (`0x080111e0`). The transfer then continues as though the byte had been
  acknowledged, and the command still reports success. "soft_i2c NACK" is not among the
  47 shutdown strings; the only trace is one warning line in the host log.

Two step-timing clamps come with them:

* `stepper_load_next`, `0x0800b400`. Single-scheduled: `waketime` is raised to
  `CYCCNT + 0xaf` if the move would start earlier (`0x0800b424`–`0x0800b43c`).
  Double-scheduled: `next_step_time += interval` is stored unclamped and only `waketime`
  is raised, to `CYCCNT + s->step_pulse_ticks` (`0x0800b458`–`0x0800b476`). A late first
  step of a move is silently delayed.
* The inlined `stepper_event_edge` at `0x0800db1c`–`0x0800db3e` raises the next waketime to
  `CYCCNT + 175` the same way. 175 ticks at 84 MHz is about 2.1 µs, so a stepper asked for
  a shorter interval is silently rate-limited instead of running at the interval the host
  asked for. With "Rescheduled timer in the past" removed, nothing reports the slip.

`stepper_event_full` still carries the "Stepper too far in past" shutdown at `0x0800b4ee`,
but with `stepper_load_next` clamping against a later counter read it is hard to see how
that check can still fire from the load path. That is read off the order of the
instructions, not from a run, and it is worth confirming on hardware before relying on it.

## K. A failed I²C transfer is reported as a successful one

Upstream's hardware I²C shuts the MCU down on any timeout. This firmware resets the
peripheral and carries on, and the failure never reaches the host as a failure.

`i2c_start` (`0x0800edcc`) makes three attempts (`r1 = 3` at `0x0800ede0`, decremented at
`0x0800ee3a`). Each failed attempt — SB timeout, ADDR timeout or a clear MSL — runs an
inline peripheral reset: `CR1 = 0`, `CR1 = 0x8000` (SWRST), `CR1 = 0`, then `CR2 = 42`,
`CCR = 210`, `TRISE = 43`, `CR1 = 1`. The same seven stores appear in seven places
(`0x0800ee2e`, `0x0800ee66`, `0x0800f850`, `0x0800f8e8`, `0x0800f8fe`, `0x0800f97c`,
`0x0800f9b0`). After the third failure it sends one `!!warnning:i2c timeout` line
(string at `0x08011210`) and returns −1. The deadline is not recomputed between attempts,
so all three retries share the first attempt's deadline.

`i2c_read` (`0x0800f7f4`) and `i2c_write` (`0x0800f924`) do test that return value and
give up at once. Their callers do not:

* `command_i2c_read`, `0x0800cad2`: `bl 0x800f7f4` is followed immediately by
  `bl 0x80083a4` at `0x0800cade` — `command_sendf` with the `i2c_read_response` encoder —
  with no test of `r0` in between. Re-checked in the image. So a read that never happened
  is answered with a normal `i2c_read_response` whose payload is the uninitialised stack
  buffer at `sp+8`. The host cannot tell this from a real reading.
* `command_i2c_modify_bits`, `0x0800cb8a` and `0x0800cc24`: same, except that the
  unfilled buffer is then written **back to the device**. A read-modify-write over a
  timed-out bus writes whatever was on the stack.
* `command_i2c_write`, `0x0800ca6e`: the result is ignored; nothing is reported.

The byte-level timeouts are quieter still — they reset the peripheral and send nothing at
all. The RXNE timeout path even goes on to read `DR` and store the result
(`0x0800f8a4`), so a byte that was never received is delivered as data.

On this printer the hardware I²C bus is where the heater's AHT20 sits
(`BUS_PINS_i2c3 = PA8,PC9`), so a marginal sensor connection shows up as plausible but
wrong temperature and humidity readings rather than as an error.

Further findings of the 2027-01-01 review:

* **FW-13** (F6): the fixed build's write retry also ran after a failure in the data phase,
  sending again bytes the device had already taken. **Fix** (`i2c_write_once`,
  `klipper/src/stm32/i2c.c`; `i2c_software_write_once`, `klipper/src/i2c_software.c`): a
  write is not retried once the data phase has begun. The register-read retry is kept.
* **FW-22** (stock and F6): software I²C set both lines up as outputs driven high, against a
  slave that might be holding one low. **Fix** (`command_i2c_set_software_bus`,
  `klipper/src/i2c_software.c`): both lines start released (input with pull-up) and are only
  ever driven low. This guards a path that nothing on the present printer configures.
* **FW-32** (F6): a register read whose device had taken a prefix byte was sent again after a
  later NACK or bus error, repeating the prefix. **Fix** (`i2c_read_once`,
  `klipper/src/stm32/i2c.c`; `i2c_software_read_once`, `klipper/src/i2c_software.c`): no retry
  once a prefix byte has been sent. An address NACK before it is still retried, as is a read
  without a prefix.

## L. Declared but never sent

`sensor_bulk_status` and `sensor_bulk_data` are in the protocol dictionary but their
encoder structs are absent from the image — the linker dropped them as unreferenced. This
firmware can never send them.

## M. `max_duration` does nothing on a hard PWM output

`pwm_event`, `0x0800d2f8`. This is the timer callback of a `config_pwm_out` object, and it
is reached only through the timer list, so it is never called by name.

Upstream, when the update queue drains, the callback arms a safety timeout:

```c
if (move_queue_empty(&p->mq)) {
    if (value == p->default_value || !p->max_duration)
        return SF_DONE;
    p->timer.waketime += p->max_duration;   /* start the safety timeout */
    p->timer.func = pwm_end_event;
    return SF_RESCHEDULE;
}
```

`pwm_end_event` then calls `shutdown("Missed scheduling of next hard pwm event")`, which
is how `max_duration` makes a host that stops talking turn the output off.

The image keeps none of it:

```
0800d30c  ldr   r2, [r0, #24]    ; reload p->mq.first
0800d30e  str   r3, [r1, #0]     ; move_free_list = mn
0800d310  cbnz  r2, 0x800d316    ; queue not empty -> schedule next update
0800d312  mov   r0, r2           ; r2 is zero here
0800d314  pop   {r4, pc}         ; return SF_DONE
```

No test of `default_value` or `max_duration`, no store to `timer.func`, and the function's
literal pool holds no pointer to `pwm_end_event`. So once the host stops queueing updates,
whatever value was last written stays applied for as long as the Box has power. The rest
of `pwm_event` is unchanged: the non-empty path at `0x0800d316`–`0x0800d334` still carries
the `max_duration` check and its shutdown (id 27).

`pwm_end_event` is still in the image at `0x0800becc` and its shutdown string is still in
the dictionary, but nothing can arm it: its address occurs only in the comparison inside
`command_queue_pwm_out`. The soft-PWM path in `gpiocmds.c` still has its equivalent check
— the dictionary carries both "Missed scheduling of next digital out event" and "Scheduled
digital out event will exceed max_duration" — so the hole is specific to outputs on a
hardware timer channel.

Worth knowing which Box pins those are before judging how much this matters; the firmware
declares `config_pwm_out` but the pin is chosen by the host's config, not by the firmware.

A related finding of the 2027-01-01 review:

* **FW-25** (stock and F6): an initial value away from the default, given to
  `config_digital_out` or `config_pwm_out`, had no `max_duration` limit until the first
  queued update. **Fix** (`klipper/src/gpiocmds.c`, `klipper/src/pwmcmds.c`): the safety
  timeout is armed at configuration. The host (upstream klippy `mcu.py`) already refuses
  such a configuration.
* **FW-33** (stock and F6): `max_duration` had no upper bound, so a window of 2^31 ticks
  (25.57 s) or more ahead compared as past. **Fix** (`box_floor_max_duration`,
  `src/box_fixes.h`): it is limited to `0x60000000` ticks (19.17 s) for digital, hard PWM and
  static outputs.

## N. RFID: the transceive wait has no bound of its own

`fm17550_transceive` (`0x0800a970`) waits for the reader chip in a loop that starts at
`0x0800aa38`: it reads the interrupt-request register (address byte `0x88`, a read of
register 4) over SPI and tests the bits. The loop has no counter and no time check; every
back edge goes to `0x0800aa38` (`0x0800aa68`, `0x0800aa7c`, `0x0800aa82`, `0x0800aafe`,
`0x0800abe0`, `0x0800abec`, `0x0800ac2c`). It leaves only on:

* bit 0 (the chip's timer interrupt), for every command (`ands.w r7, r4, #1; bne` at
  `0x0800aa5c`);
* bit 4 (idle), for the authentication command 14 only (`0x0800aafc`);
* bit 5 (receive), for the transceive command 12 only, through the read path at
  `0x0800aa84`.

Bit 1, the chip's error interrupt, is never tested in the loop. So the wait ends only
when the chip itself raises one of those bits; the firmware does not limit it. The chip's
timer is started by the transmission (`TAuto`, `0x0800aa10`), so with a working chip the
timer bit ends the wait. If the chip never sets those bits - the image does not show
what the SPI read returns with the reader absent or unresponsive - the loop never exits.

The loop runs inside a task: `fm17550_task` calls `fm17550_select_tag`, which calls
`fm17550_transceive` (`src/box_rfid.c`), and `command_fm17550_write_card_cb` calls
it from the command dispatch, which also runs inside `run_tasks`. While it spins, no other
task runs: USB receive stops, and the watchdog kick inside `run_tasks` (`IWDG->KR =
0xAAAA` at `0x0800880e`) stops with it, so the outcome is a watchdog reset of the Box
(defect B's timing) rather than a hang. This was first reported in third-party
community notes and is confirmed here from the image.

A further finding of the 2027-01-01 review, on the layer below:

* **FW-21** (stock and F6): both status waits of the hardware SPI transfer had no limit, so
  a stuck SPI peripheral held the caller until the watchdog reset the Box. This is defence
  in depth: the Box is the SPI master, and only a peripheral fault hangs such a wait.
  **Fix** (`spi_transfer`, `klipper/src/stm32/spi.c`): each wait is bounded; on a timeout
  the peripheral is reset and the bytes not received read as `0xff`. `src/box_rfid.c` then
  marks the reader faulty, starts no partly loaded frame and returns no data read across
  the failure. The `rfid=` value of `box_fault` now also counts SPI wait timeouts, one per
  failed transfer (`src/box_fix_report.c`).

Further findings of the same review on those timeouts (`src/box_rfid.c`, fixed build):

* **FW-29** (F6): a read-modify-write wrote the `0xff` of a timed-out read back into the
  register, which for `BitFramingReg` starts a send with the wrong bit count. **Fix:**
  `fm17550_set_bits`, `fm17550_clear_bits`, `fm17550_set_timeout_ms` and the end of
  `fm17550_transceive` skip the write and mark the reader faulty.
* **FW-30** (F6): a timed-out FIFO level read was used as a level. **Fix:** it counts as
  nothing received, and the discard loop of `fm17550_read_fifo_bounded` ends.
* **FW-31** (F6): a timeout during chip setup did not mark the reader faulty. **Fix:**
  `command_config_fm17550` and `command_fm17550_init_cb` mark it, so the next card command
  answers "no reader" and runs the recovery.

## Message encoder: one byte past the message limit

* **FW-9** (stock and F6): `command_encodef` (`klipper/src/command.c`) did not count the
  length byte of a buffer, so a cut buffer ran one byte past `max_size`, and a string with no
  room left did the same. The encoders this build generates do not reach either case.
  **Fix:** the length byte is counted, and with no room for it the message is a "Message
  encode error".

---

## What this means for the two-Box problem

Nothing here needs two Boxes. Both A and B are reachable with one, which matches the
community reports of the same disconnect on single-Box Max 4s.

What matters is which Box runs auto-feed. When `box.cfg` puts `box_extras` and
`box_autofeed` on `mcu_box2`, box2 is the Box whose own timer pushes `queue_step`
moves that the host's `move_count` budget does not account for — and box2 is the one that
dropped, three times out of three. That is the connection between "more than one Box" and
the fault: the second Box is the one given the auto-feed job.

Defect A is the better fit for the printer's logs: the Box goes silent with
`bytes_invalid = 0`, the host's `upcoming_bytes` climbs while `bytes_read` stays frozen,
and no reason is ever reported. That is a Box that has stopped servicing USB, not one
sending corrupt data.

To tell A and B apart on the real machine: after the next drop, read `dmesg` on the
printer. Defect A leaves the device gone with no re-enumeration and no reset; defect B
resets the chip after about 512 ms, so the device re-appears by itself. The printer's
`reset_reason_get` command (`0x0800d46c`) reads `RCC->CSR` at `0x40023874` and can report
`IndependentWatchdog`, which would settle it directly — the stock host never sends that
command, but it is in the protocol. Read defect I before relying on that answer: the Box
never clears the reset flags, so the reply tells you what has happened to that Box since
it was last unplugged, not what happened at the last reset. Query it once before the drop
and once after, and it is the change that means something.
