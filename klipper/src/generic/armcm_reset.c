// Generic reset command handler for ARM Cortex-M boards
//
// Copyright (C) 2019  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.
//
// QIDI MODIFICATION: command_reset_reason_get was recovered as a separate
// module (src/box_reset_reason.c) and is now declared here, directly before
// the existing 'reset' command.  This is where the id ordering places it: in
// the firmware's dictionary reset is id 92 and reset_reason_get id 93, adjacent
// and in that order, which means both are in one object with reset_reason_get
// declared first in the source.  generic/armcm_reset.c is contributed by the
// board Makefile, which is why no separate module can produce that adjacency.
// The comment block that follows is the recovered module's own header.
//
// QIDI "reset_reason_get" command (recovered from firmware)
//
// Recovered from QD_MAX4_BOX_02.03.01.21_20260124.bin, a Klipper
// micro-controller build for stm32f401xc (CLOCK_FREQ 84000000) linked at
// 0x08008000.  The vendored Klipper tree is upstream commit ae227d485cda; the
// image narrows QIDI's base to the 64 upstream commits ae227d48..71433b82,
// which all build the same bytes.
//
// The command does not exist in upstream Klipper.  It reports why the
// MCU last reset, by decoding the reset flags in RCC_CSR and sending the
// result to the host as one short text.
//
// Command table record, read from the image at 0x080117ec (the record
// whose func word at 0x080117f8 is 0x0800d46d, Thumb bit set; bytes
// 5d 00 01 01 01 00 00 00 58 10 01 08 6d d4 00 08):
//   reset_reason_get   msg_id 93  num_args 1  flags 1  num_params 1
//                      param_types 0x08011058 = {04}  (PT_byte, command.h)
//                      func 0x0800d46c
// flags == 1 is HF_IN_SHUTDOWN (command.h line 17), so the host can
// ask for the reset reason even after the MCU has shut down.
//
// Response, from the encoder at 0x080103c0 (bytes 89 00 40 02 98 10 01
// 08 = encoded_msgid 0x89 = 137, max_size 0x40, num_params 2,
// param_types 0x08011098 = {04, 05}  = PT_byte, PT_string):
//   reset_reason_return oid=%c reason=%s     (dictionary id 137)
// Both format strings are the dictionary entries in
// QD_MAX4_BOX_02.03.01.21_20260124.bin.dict.json.
//
// How RCC_CSR is decoded.  The handler reads RCC_CSR at 0x40023874
// (RCC base 0x40023800 from the literal at 0x0800d4c8, offset 0x74 in
// "ldr r3, [r3, #116]" at 0x0800d470).  RM0368 gives the RCC_CSR reset
// flags at these positions (also stm32f401xc.h in the vendored tree,
// RCC_CSR_*RSTF_Pos):
//   bit 31 LPWRRSTF   low-power management reset
//   bit 30 WWDGRSTF   window watchdog reset
//   bit 29 IWDGRSTF   independent watchdog reset
//   bit 28 SFTRSTF    software reset
//   bit 27 PORRSTF    POR/PDR reset
//   bit 26 PINRSTF    NRST pin reset
//   bit 25 BORRSTF    BOR reset
// The flags are tested in this fixed order, the first one found set
// decides the text (the code at 0x0800d46c..0x0800d4c6):
//   0x0800d472 cmp r3,#0 / blt          bit 31 -> "LowPower"
//   0x0800d476 lsls r0,r3,#1 / bmi      bit 30 -> "WindowWatchdog"
//   0x0800d47a lsls r2,r3,#2 / bmi      bit 29 -> "IndependentWatchdog"
//   0x0800d47e lsls r0,r3,#3 / bmi      bit 28 -> "Software"
//   0x0800d482 lsls r2,r3,#4 / bmi      bit 27 -> "PowerOn"
//   0x0800d48a tst.w r3,#0x4000000      bit 26 -> "NRST_Pin", else "Unknown"
// The strings sit in the image at 0x08011188 "PowerOn", 0x08011190
// "Unknown", 0x08011198 "LowPower", 0x080111a4 "WindowWatchdog",
// 0x080111b4 "IndependentWatchdog", 0x080111c8 "Software",
// 0x080111d4 "NRST_Pin" (literal pool 0x0800d4cc..0x0800d4e8).
//
// The order is what the code does: PORRSTF is tested before PINRSTF.
// The image does not show whether a power-on reset also sets PINRSTF
// (that is a property of the chip, RM0368); if it does, this order is
// what makes a power-up report "PowerOn" rather than "NRST_Pin".

#include "armcm_reset.h" // try_request_canboot
#include "autoconf.h" // CONFIG_FLASH_APPLICATION_ADDRESS
#include "board/internal.h" // NVIC_SystemReset
#include "board/irq.h" // irq_disable
#include "command.h" // DECL_COMMAND_FLAGS, sendf
#include "stm32f4xx.h" // RCC

// Magic 64bit values shared with the CanBoot bootloader.  CANBOOT_SIGNATURE
// is the value the bootloader stores at its signature address to identify
// itself.  CANBOOT_REQUEST and CANBOOT_BYPASS are written to the
// bootloader's request word before a reset to tell it what to do on the
// next start (request bootloader mode, or bypass and run the application).
#define CANBOOT_SIGNATURE 0x21746f6f426e6143
#define CANBOOT_REQUEST   0x5984E3FA6CA1589B
#define CANBOOT_BYPASS    0x7b06ec45a9a8243d

// Ask the CanBoot bootloader to act on the next boot, then reset.
// req_signature is the 64bit value to store in the bootloader's request
// word.  Returns
// without doing anything if there is no separate bootloader (application
// and boot addresses are equal) or if the bootloader vectors do not hold
// a valid, 8 byte aligned signature and request address.  The signature
// address is vector[1] minus 9 and the request address is vector[0].
// Otherwise it disables interrupts, stores the value, cleans the data
// cache on Cortex-M7 and later, and calls NVIC_SystemReset() (no return).
static void
canboot_reset(uint64_t req_signature)
{
    if (CONFIG_FLASH_APPLICATION_ADDRESS == CONFIG_FLASH_BOOT_ADDRESS)
        // No bootloader
        return;
    uint32_t *bl_vectors = (uint32_t *)CONFIG_FLASH_BOOT_ADDRESS;
    uint64_t *boot_sig = (uint64_t *)(bl_vectors[1] - 9);
    uint64_t *req_sig = (uint64_t *)bl_vectors[0];
    if (boot_sig != (void*)ALIGN((size_t)boot_sig, 8)
        || *boot_sig != CANBOOT_SIGNATURE
        || req_sig != (void*)ALIGN((size_t)req_sig, 8))
        return;
    irq_disable();
    *req_sig = req_signature;
#if __CORTEX_M >= 7
    SCB_CleanDCache_by_Addr((void*)req_sig, sizeof(*req_sig));
#endif
    NVIC_SystemReset();
}

// Request that the bootloader enter its bootloader mode: calls
// canboot_reset() with CANBOOT_REQUEST.  Declared in armcm_reset.h.
void
try_request_canboot(void)
{
    canboot_reset(CANBOOT_REQUEST);
}

// QIDI MODIFICATION: the decoding is a function of its own that returns
// the text, inlined into the command handler.  The image shows the shape
// this gives: every flag test branches away with bmi/blt (0x0800d474..
// 0x0800d484) and the PINRSTF / "Unknown" choice is the fall-through
// select at 0x0800d486..0x0800d490 ("Unknown" first, "movne r2, r0" for
// "NRST_Pin"), after which each path carries its own copy of the send
// (ldr r0, encoder; uxtb r1, r1; b.w) - the copies at 0x0800d492,
// 0x0800d49c, 0x0800d4a6, 0x0800d4b4 and 0x0800d4be, with "PowerOn"
// (0x0800d4ae) joining the 0x0800d49c copy.  With the if/else chain
// written inside the handler gcc 10.3 tests bit 30 with bpl and keeps a
// single shared send instead.  The image does not show the helper's
// name, since it has no out-of-line copy.
// Map the RCC CSR value to a text for the reset reason.  Flags are tested
// in order bit 31 (LowPower), 30 (WindowWatchdog), 29 (IndependentWatchdog),
// 28 (Software), 27 (PowerOn), 26 (NRST_Pin); the first one set decides.
// Returns "Unknown" when none of them is set.
static const char *
reset_reason(uint32_t csr)
{
    if (csr & (1u << 31))
        return "LowPower";
    if (csr & (1u << 30))
        return "WindowWatchdog";
    if (csr & (1u << 29))
        return "IndependentWatchdog";
    if (csr & (1u << 28))
        return "Software";
    if (csr & (1u << 27))
        return "PowerOn";
    if (csr & (1u << 26))
        return "NRST_Pin";
    // DEFECT: 0x0800d486..0x0800d490: BORRSTF (bit 25) is never tested
    // anywhere in this handler, so a brown-out reset with no other flag
    // set is reported as "Unknown".  The image does not show whether a
    // BOR also sets PORRSTF on this part (that is per RM0368), so this
    // is a mislabel only when it does not.
    return "Unknown";
}
#if CONFIG_QIDI_BOX_FIXES
#line 40001
#include "sched.h" // DECL_INIT
#include "qidi/box_fixes.h" // reset_csr

// Defect I (DEFECTS.md I; command_reset_reason_get, image
// 0x0800d46c, RCC_CSR load at 0x0800d470): stock reads RCC->CSR on every
// query and nothing ever clears it, so the flags pile up across resets
// until a power-on reset.  Fixed build: the value is captured once at
// boot into reset_csr, and reset_reason_get and the boot box_fault line
// both report the captured value.  Runs from the init list (thread
// context, before any task).
//
// Review item 1: RMVF is not written, so the flags stay as stock leaves
// them.  Whether QIDI's bootloader at 0x08000000 reads or clears RCC_CSR
// (its stay-in-loader condition) is not established (design open item
// O-6), and clearing the flags could change what it sees on the next
// reset.  So the flags still accumulate until a power-on reset, as in
// stock; the reported value is the one found at this boot.
uint32_t reset_csr;          // RCC->CSR as found at boot

void
reset_reason_init(void)
{
    reset_csr = RCC->CSR;    // review item 1: capture only, no RMVF write
}
DECL_INIT(reset_reason_init);
#endif
#line 166

// Image: 0x0800d46c, 90 bytes.
//
// The handler tail-calls the sender: every path ends in
// "b.w 0x080083a4" (0x0800d496, 0x0800d4a0, 0x0800d4aa, 0x0800d4b8,
// 0x0800d4c2) with r0 = encoder 0x080103c0, r1 = args[0] & 0xff
// ("uxtb r1, r1" at 0x0800d492 etc.), r2 = the string pointer.
// tools/compare_code.py pairs 0x080083a4 with upstream command_sendf
// (src/command.c) of the rebuilt image.
// Command handler for "reset_reason_get oid=%c".  args[0] is the oid
// sent by the host.  Reads RCC->CSR (fixed build: the value captured at boot
// by reset_reason_init; G5-8), decodes it with reset_reason() and
#line 177
// replies with sendf "reset_reason_return oid=%c reason=%s".  No return
// value.  Registered by the DECL_COMMAND_FLAGS line below with
// HF_IN_SHUTDOWN, so it is also accepted while shut down.
void
command_reset_reason_get(uint32_t *args)
{
    // DEFECT: 0x0800d46e loads args[0] and the handler only echoes it
    // back (uxtb at 0x0800d492).  There is no oid_lookup or any check
    // that the oid names a configured object, so any oid value is
    // accepted and returned unchanged.
    uint8_t oid = args[0];
#if CONFIG_QIDI_BOX_FIXES
    uint32_t csr = reset_csr;    // I: RCC->CSR as captured at init
#else
#line 188
    uint32_t csr = RCC->CSR;
#endif
#line 189
    const char *reason = reset_reason(csr);

    // DEFECT: RCC_CSR.RMVF (bit 24) is never written by this handler (it
    // has no store to 0x40023874; the only memory access to RCC is the
    // load at 0x0800d470), and nothing in the handler clears the flags.
    // This handler alone does not show whether another function clears
    // RMVF.  If none does, the flags accumulate across resets until a
    // power-on reset and the reported reason can be a stale one.
    sendf("reset_reason_return oid=%c reason=%s", oid, reason);
}
DECL_COMMAND_FLAGS(command_reset_reason_get, HF_IN_SHUTDOWN,
                   "reset_reason_get oid=%c");

// Command handler for "reset".  Asks CanBoot to bypass itself on the next
// boot (canboot_reset with CANBOOT_BYPASS) and then resets the MCU with
// NVIC_SystemReset().  Takes the command args (unused); does not return.
// Accepted also while shut down (HF_IN_SHUTDOWN).
void
command_reset(uint32_t *args)
{
    canboot_reset(CANBOOT_BYPASS);
    NVIC_SystemReset();
}
DECL_COMMAND_FLAGS(command_reset, HF_IN_SHUTDOWN, "reset");
