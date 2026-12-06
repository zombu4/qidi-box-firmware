// QIDI "static out" GPIO commands (recovered from firmware)
//
// Recovered from QD_MAX4_BOX_02.03.01.21_20260124.bin, a Klipper
// micro-controller build for stm32f401xc (CLOCK_FREQ 84000000) linked at
// 0x08008000.  The vendored Klipper tree is upstream commit ae227d485cda; the
// image narrows QIDI's base to the 64 upstream commits ae227d48..71433b82,
// which all build the same bytes.
//
// Neither command exists in any upstream Klipper version.  They are a
// stripped-down parallel to upstream src/gpiocmds.c's digital_out object:
// an output pin that is written the instant the command arrives, with no
// timer, no move queue, no soft PWM and no max_duration safety.
//
// Command ids and parser flags, read out of the command table at
// 0x0801122c (16-byte records {u16 msg_id; u8 num_args; u8 flags;
// u8 num_params; pad; const u8 *param_types; void (*func)(uint32_t*);},
// header at func-12):
//   queue_static_out    msg_id 13  num_args 3  flags 0  func 0x08009711
//   config_static_out   msg_id 14  num_args 5  flags 0  func 0x08009655
// flags == 0 on both: neither carries HF_IN_SHUTDOWN, so neither can be
// used to put a pin in a safe state once the MCU has shut down.  Nor is
// there a DECL_SHUTDOWN for this object type - searching the whole
// decompilation for the type key 0x08009655 finds exactly two users, the
// two commands below - so a static_out pin keeps whatever level it last
// had across an MCU shutdown.

#include "basecmd.h" // oid_alloc
#include "board/gpio.h" // gpio_out_setup
#include "command.h" // DECL_COMMAND


/****************************************************************
 * How this differs from upstream digital_out, and why it exists
 ****************************************************************/

// Upstream src/gpiocmds.c is present in this image unchanged
// (config_digital_out at 0x0800a85c allocates 0x34 bytes and writes pin
// at 0x18, max_duration at 0x20, mq at 0x28/0x2c, flags at 0x30, which
// is upstream struct digital_out_s field for field).  Upstream gives an
// output pin:
//   - a struct timer and a digital_load_event/digital_toggle_event pair,
//   - a move queue, so "queue_digital_out oid clock on_ticks" schedules
//     the change for an absolute MCU clock,
//   - a cycle_time, so on_ticks < cycle_time becomes software PWM,
//   - max_duration plus DF_CHECK_END, so a pin left away from its
//     default_value for too long triggers
//     shutdown("Scheduled digital out event will exceed max_duration"),
//   - DF_DEFAULT_ON and a DECL_SHUTDOWN that drives the pin back to its
//     default_value when the MCU shuts down.
//
// QIDI's static_out keeps only the pin.  What changed, each point read
// off the machine code:
//
//  1. The object is 12 bytes, not 52: config_static_out calls
//     oid_alloc(args[0], command_config_static_out, 0xc) at 0x08009672.
//     Only the 8-byte struct gpio_out is ever stored into it
//     (the ldm/stm pair of two words at 0x08009678/0x0800967c); the
//     remaining 4 bytes are never touched and stay zero from oid_alloc's
//     memset.
//     So the original struct has at least one more member after the
//     pin (a single uint8_t already makes sizeof 12 with alignment
//     padding).  Nothing reads or writes it, so the image does not show
//     its type or name; it is spelled below as an unused byte so that
//     sizeof matches the allocation.
//
//  2. config_static_out ignores default_value (args[3]) and
//     max_duration (args[4]) completely.  The handler loads only args[1]
//     and args[2] ("ldrd r1, r2, [r0, #4]" at 0x08009656) and never
//     touches args[3] or args[4].  The two parameters are parsed and
//     discarded; there is nothing in the object for them to go into.
//
//  3. queue_static_out ignores clock (args[1]) completely and writes the
//     pin immediately.  The handler loads only args[2] ("ldr r2, [r0, #8]"
//     at 0x08009730) and never reads args[1].  There is no move_alloc,
//     no move_queue_push and no sched_add_timer anywhere in its 54 bytes.
//
//  4. on_ticks is used only for its truth value: non-zero drives the pin
//     high, zero drives it low.  The handler writes the pin's bit mask
//     to the port's BSRR (offset 0x18) for high and bit<<16 for low
//     (0x08009738 / 0x0800973c..0x0800973e), which is exactly what
//     gpio_out_write() compiles to.  There is no cycle_time, so no PWM.
//
// Why a separate command exists, read off those four points: this pin is
// written straight from the command handler, so it needs no move slot
// (it can never provoke "Move queue overflow"), it works before
// finalize_config has sized the move queue, it can never provoke
// "Missed scheduling of next digital out event" or the max_duration
// shutdown, and it costs 12 bytes of dynamic memory instead of 52.  The
// price is that the host cannot time the change: the pin flips whenever
// the command is parsed, with no relation to the clock it passes.

// The recovered object.  Field offsets: pin at 0x00 (regs 0x00, bit
// 0x04); total size 12.
struct static_out_s {
    struct gpio_out pin;
    // The 4-byte tail the firmware allocates and never uses (point 1
    // above).  Present only so sizeof(struct static_out_s) == 12, the
    // size config_static_out passes to oid_alloc.
    uint8_t unused;
};

// Configure a static output pin.
// Image: 0x08009654, 48 bytes.
//
// Argument order: gpio_out_setup at 0x08009668 and oid_alloc at
// 0x08009672, the same order as upstream config_digital_out; the pin is
// therefore driven to 'value' even if oid_alloc then shuts down (design
// v4 section 3, G1-8 wording).
//
void
command_config_static_out(uint32_t *args)
{
    struct gpio_out pin = gpio_out_setup(args[1], !!args[2]);
    struct static_out_s *so = oid_alloc(args[0], command_config_static_out
                                        , sizeof(*so));
    so->pin = pin;
    // args[3] (default_value) and args[4] (max_duration) are parsed by
    // the command dispatcher and then dropped on the floor - see note 2
    // above.  They are not stored and have no effect.
}
DECL_COMMAND(command_config_static_out, "config_static_out oid=%c pin=%u"
             " value=%c default_value=%c max_duration=%u");

// Set a static output pin now.
// Image: 0x08009710, 54 bytes.
//
// args[1] (clock) is accepted and ignored - see note 3 above.  The pin
// changes as soon as this command is parsed, so the host has no way to
// time the change; sending it with a future clock does not delay it.
void
command_queue_static_out(uint32_t *args)
{
    struct static_out_s *so = oid_lookup(args[0], command_config_static_out);
    // No irq_disable: a single BSRR store, which by construction of BSRR
    // cannot disturb the other bits of the same port.
    gpio_out_write(so->pin, !!args[2]);
}
DECL_COMMAND(command_queue_static_out,
             "queue_static_out oid=%c clock=%u on_ticks=%u");
