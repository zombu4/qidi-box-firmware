// QIDI interrupt-driven EXTI plumbing (recovered from firmware)
//
// Recovered from QD_MAX4_BOX_02.03.01.21_20260124.bin, a Klipper
// micro-controller build for stm32f401xc (CLOCK_FREQ 84000000) linked at
// 0x08008000.  The vendored Klipper tree is upstream commit ae227d485cda; the
// image narrows QIDI's base to the 64 upstream commits ae227d48..71433b82,
// which all build the same bytes.
//
// The chip-specific half of the interrupt button feature: the EXTI line
// handler tables, the pin-to-line / port-select / EXTICR-and-mask setup, the
// NVIC enable and the seven EXTI vectors.  The command surface that uses it
// (config_irq_button, irq_button_query, irq_button_ack, the debounce timer
// and the task) is in box_irq_button.c.
//
// Why this is a separate file linked among the stm32 board files.  The
// original's static string ids number the four shutdowns of this module 38
// to 41, between gpio.c's 36 and 37 and adc.c's 42, while 'Too many irq
// buttons' (35) is the last string of the generic files.  So the object
// holding these four strings was linked after stm32/gpio.c and before
// stm32/adc.c, and 'Too many irq buttons' stayed with the commands.  The
// source order below - Invalid GPIO bitmask, EXTI line not supported,
// Unsupported GPIO port, Invalid EXTI line - is the reverse of ids 38..41,
// which is why the setup function comes first in the file and exti_dispatch
// after it.

#include "board/gpio.h" // struct gpio_in
#include "board/internal.h" // GPIOA, EXTI, RCC, SYSCFG
#include "command.h" // shutdown
#include "generic/armcm_boot.h" // DECL_ARMCM_IRQ
#include "sched.h" // shutdown
#include "autoconf.h" // CONFIG_QIDI_BOX_FIXES
#line 31


/****************************************************************
 * EXTI line dispatch tables
 ****************************************************************/

// QIDI's own EXTI plumbing.  Two parallel 16-entry tables: the handler table
// at 0x200003c0 (EXTI0_IRQHandler, 0x0800d1a8 in the original image, loads
// its handler from the literal pool word holding that address) and the
// argument table at 0x20000400.  The two bases are 0x40 apart, exactly 16
// words, so the arrays are adjacent in .bss, and exti_setup refuses any line
// above 15, so 16 entries is the whole range that can ever be indexed.
//
// Why the argument table is named exti_params and not exti_args: gcc places
// -fdata-sections .bss objects in alphabetical order of section, hence of
// variable, name within each -flto=auto partition (checked in the link map
// out/klipper.map: this partition runs exti_* then receive_buf, receive_pos,
// sync_state.0, in alphabetical order).  With the pair named
// exti_handlers/exti_args the handler table lands at 0x20000400 and the
// argument table at 0x200003c0, the other way round from the original.  So
// the original's handler-table name sorts before its argument-table name,
// and both sort before "receive_buf".  Which identifiers QIDI actually used
// the image cannot show - only their order - and this pair satisfies it.
typedef void (*exti_handler_t)(void *arg);
static void *exti_params[16];
static exti_handler_t exti_handlers[16];


/****************************************************************
 * EXTI line setup
 ****************************************************************/

// Route one input pin to its EXTI line and make 'handler(arg)' run on every
// edge.  Called by config_irq_button (box_irq_button.c) with the pin that
// gpio_in_setup returned, the button's edge callback and its object.  This
// is the second half of the image's config_irq_button (0x0800e950): the
// code from the pin bit-mask scan onwards.
void
exti_setup(struct gpio_in pin, exti_handler_t handler, void *arg)
{
    // Derive the EXTI line from the pin's bit mask.  gpio_in_setup
    // returns bit = 1 << (pin % 16), so this recovers the pin number
    // within its port.
    int line = 0;
    while (!(pin.bit & (1 << line))) {
        line++;
        if (line == 32)
            // static_string_id 41.  Unreachable in practice: a mask
            // returned by gpio_in_setup is never zero.
            shutdown("Invalid GPIO bitmask");
    }
    if (line > 15)
        // static_string_id 40.  Also unreachable, for the same reason:
        // the mask never has a bit above 15.
        shutdown("EXTI line not supported");

    // SYSCFG holds the port multiplexer for the EXTI lines.  The image
    // ORs 1<<14 into RCC->APB2ENR (0x40023844), which is SYSCFGEN, with a
    // plain load / orr / store (0x0800e9ee, 0x0800e9f2, 0x0800e9f6 in
    // command_config_irq_button) - no PRIMASK save and no APB2RSTR pulse,
    // so this is not Klipper's enable_pclock() but a direct write.  The
    // line test above is signed (bgt.w at 0x0800e9e6), so line is an int.
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;

    // Select which port drives this line.  The image compares the
    // pin.regs pointer against the five port bases in turn
    // (0x40020000, 0x40020400, 0x40020800, 0x40020c00, 0x40021000) and
    // shuts down on anything else, so only GPIOA..GPIOE can carry an
    // interrupt button on this part.
    uint32_t port;
    void *regs = pin.regs;
    if (regs == GPIOA)
        port = 0;
    else if (regs == GPIOB)
        port = 1;
    else if (regs == GPIOC)
        port = 2;
    else if (regs == GPIOD)
        port = 3;
    else if (regs == GPIOE)
        port = 4;
    else
        // static_string_id 39
        shutdown("Unsupported GPIO port");
    // The image addresses this as 0x40013808 + (line & ~3), which is the
    // same word as EXTICR[line/4], and updates it with two separate
    // read-modify-writes: clear the line's field and store (0x0800ea3c,
    // 0x0800ea3e, 0x0800ea42), then load again, OR in the port and store
    // (0x0800ea44..0x0800ea48).
    SYSCFG->EXTICR[line >> 2] &= ~(0xf << ((line & 3) * 4));
    SYSCFG->EXTICR[line >> 2] |= port << ((line & 3) * 4);

    // Trigger on both edges, so that press and release both report.
    uint32_t bit = 1 << line;
    EXTI->IMR |= bit;
    EXTI->FTSR |= bit;
    EXTI->RTSR |= bit;
    // Discard any edge latched while the line was being set up.
    EXTI->PR = bit;

    // Install the dispatch entry.  This happens AFTER EXTI->IMR was
    // unmasked, which is the ordering the exti_dispatch NULL test covers
    // (see there).  It happens before the NVIC is enabled, so for a line
    // whose vector is not yet enabled there is no window at all.
#if CONFIG_QIDI_BOX_FIXES
    // Defect G1 (DEFECTS.md G; the table writes in exti_setup):
    // the overwrite is kept, so the same button keeps working as in stock.
    // Fixed: a second pin on an occupied EXTI line is reported at
    // configuration time.  Task context (config command).
    if (exti_handlers[line] && exti_params[line] != arg)
        output("!!warnning:EXTI line %u reassigned, first button on it is dead"
               , line);
#endif
#line 135
    exti_handlers[line] = handler;
    exti_params[line] = arg;

    // Enable the vector at NVIC priority 6 (the image stores 0x60 to the
    // NVIC IP byte, and this core has 4 priority bits).  Priority 6 is
    // below Klipper's stm32 timer interrupt (priority 2), so the step
    // timer always wins and sched_add_timer from irq_button_isr cannot
    // delay it.
    //
    // DEFECT, and the reason the switch looks like this: the handler
    // tables are indexed by EXTI line only, and the EXTI line is the pin
    // number within its port.  Two interrupt buttons on the same pin
    // number of different ports - PA3 and PB3, say - both want line 3.
    // The second config_irq_button overwrites SYSCFG->EXTICR for that
    // line and overwrites exti_handlers[3]/exti_params[3], so the first
    // button is silently disconnected and never reports again.  Nothing
    // detects or reports the collision.  The hardware allows at most 16
    // lines, so at most 16 distinct pin numbers, while MAX_IRQ_BUTTONS
    // is 8 - the 8-button limit is reached first, but the collision can
    // happen with as few as two buttons.
    switch (line) {
    case 1:
        NVIC_SetPriority(EXTI1_IRQn, 6);
        NVIC_EnableIRQ(EXTI1_IRQn);
        break;
    case 2:
        NVIC_SetPriority(EXTI2_IRQn, 6);
        NVIC_EnableIRQ(EXTI2_IRQn);
        break;
    case 3:
        NVIC_SetPriority(EXTI3_IRQn, 6);
        NVIC_EnableIRQ(EXTI3_IRQn);
        break;
    case 4:
        NVIC_SetPriority(EXTI4_IRQn, 6);
        NVIC_EnableIRQ(EXTI4_IRQn);
        break;
    case 5 ... 9:
        NVIC_SetPriority(EXTI9_5_IRQn, 6);
        NVIC_EnableIRQ(EXTI9_5_IRQn);
        break;
    case 10 ... 15:
        NVIC_SetPriority(EXTI15_10_IRQn, 6);
        NVIC_EnableIRQ(EXTI15_10_IRQn);
        break;
    default:
        // Line 0.  The image really does put line 0 in the switch's
        // default arm rather than in a case of its own.
        NVIC_SetPriority(EXTI0_IRQn, 6);
        NVIC_EnableIRQ(EXTI0_IRQn);
        break;
    }
}
#if CONFIG_QIDI_BOX_FIXES
#line 50001

// Defect G6 (DEFECTS.md G): stock has no shutdown handler for
// the EXTI lines, so button interrupts keep arriving after a shutdown.
// Fixed: every configured line is masked on shutdown.  Runs from the
// shutdown list.
void
exti_shutdown(void)
{
    uint32_t line;
    for (line = 0; line < 16; line++)
        if (exti_handlers[line])
            EXTI->IMR &= ~(1u << line);
}
DECL_SHUTDOWN(exti_shutdown);
#endif
#line 188


/****************************************************************
 * EXTI interrupt handlers
 ****************************************************************/

// Service one EXTI line: clear its pending bit, then call its handler if
// one has been installed.  The NULL test is not decoration - see the
// ordering note in exti_setup: a line can be unmasked a few
// instructions before its handler pointer is stored, and a shared
// EXTI9_5 / EXTI15_10 vector already enabled for a different button will
// walk over the new line in that window.  The event is then dropped,
// which is better than a jump through a null pointer.
static inline void
exti_dispatch(uint32_t line)
{
    // static_string_id 38 in the original firmware, "Invalid EXTI line".
    //
    // The original's protocol dictionary declares that string, and no code in
    // the image reaches it: the whole disassembly has no "movs r0, #38" before
    // a call to sched_shutdown (0x0800831c), while id 40, "EXTI line not
    // supported", is reached from 0x0800c544 and 0x0800eb10.  A static string
    // gets its dictionary entry when the compiler emits the shutdown() that
    // names it, so QIDI's source holds a shutdown("Invalid EXTI line") whose
    // call the optimiser removed as dead - as the linker removed the unused
    // sensor_bulk_status and sensor_bulk_data encoders.
    //
    // What fixes it to this file and this place among the file's shutdowns:
    // buildcommands.py numbers static strings in link order, object by object,
    // so ids 38 to 41 falling between gpio.c's 36-37 and adc.c's 42 put all
    // four in this object, and their order among themselves is fixed by their
    // order in the source.  A build with the statement here gives the
    // original's dictionary with every id unchanged, and the seven EXTI
    // vectors byte for byte as in the image.
    //
    // What the image cannot show is which statement of this file carries it,
    // since the call is removed wherever it is; that stays an open question.
    // Here it bounds the table index, which every
    // caller passes as a constant 0..15, so gcc drops the test at each inlined
    // site.
    if (line > 15)
        shutdown("Invalid EXTI line");

    if (!(EXTI->PR & (1 << line)))
        return;
    // Clear-by-write-one.  Done before the callback so that an edge
    // arriving during the callback is not lost.
    EXTI->PR = 1 << line;
    exti_handler_t h = exti_handlers[line];
    if (h)
        h(exti_params[line]);
}

// The seven EXTI vectors, at image addresses 0x0800d1a8, 0x0800d1d0,
// 0x0800d1f8, 0x0800d220, 0x0800d248, 0x0800d270 and 0x0800d2a8, sitting
// in vector table slots 22, 23, 24, 25, 26, 39 and 56 (IRQ numbers
// 6, 7, 8, 9, 10, 23 and 40).  The five single-line handlers are 26
// bytes each and test exactly their own pending bit; the two shared
// handlers are 42 bytes each and loop over their line range, re-reading
// EXTI->PR on every iteration.
void
EXTI0_IRQHandler(void)
{
    exti_dispatch(0);
}
DECL_ARMCM_IRQ(EXTI0_IRQHandler, EXTI0_IRQn);

void
EXTI1_IRQHandler(void)
{
    exti_dispatch(1);
}
DECL_ARMCM_IRQ(EXTI1_IRQHandler, EXTI1_IRQn);

void
EXTI2_IRQHandler(void)
{
    exti_dispatch(2);
}
DECL_ARMCM_IRQ(EXTI2_IRQHandler, EXTI2_IRQn);

void
EXTI3_IRQHandler(void)
{
    exti_dispatch(3);
}
DECL_ARMCM_IRQ(EXTI3_IRQHandler, EXTI3_IRQn);

void
EXTI4_IRQHandler(void)
{
    exti_dispatch(4);
}
DECL_ARMCM_IRQ(EXTI4_IRQHandler, EXTI4_IRQn);

void
EXTI9_5_IRQHandler(void)
{
    uint32_t line;
    for (line = 5; line < 10; line++)
        exti_dispatch(line);
}
DECL_ARMCM_IRQ(EXTI9_5_IRQHandler, EXTI9_5_IRQn);

void
EXTI15_10_IRQHandler(void)
{
    uint32_t line;
    for (line = 10; line < 16; line++)
        exti_dispatch(line);
}
DECL_ARMCM_IRQ(EXTI15_10_IRQHandler, EXTI15_10_IRQn);
