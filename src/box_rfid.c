// FM17550 13.56 MHz ISO14443A reader driver (QIDI MAX4 "BOX" micro-controller)
//
// Recovered from QD_MAX4_BOX_02.03.01.21_20260124.bin, a Klipper
// micro-controller build for stm32f401xc (84 MHz, linked at 0x08008000) whose
// Klipper base is one of the 64 upstream commits ae227d48..71433b82, which all
// build the same bytes; the vendored
// tree is ae227d485cda.  Nothing in this file exists in
// any upstream Klipper release; the whole module is QIDI's own addition
// (checked: `git grep -il -e fm1755 -e mfrc -e 14443 -e mifare -e rfid` over
// src/ at ae227d485cda returns nothing).
//
// Every function below carries the image address of the machine code it was
// recovered from.  Several of the small helpers are inlined at their call sites
// in the shipped image; where that is so it is noted on the function.
//
// The part is an NXP MFRC522-class reader.  Register numbers and bit names are
// those of the MFRC522/PN512 family, which the firmware's use of them matches.
// Where a register number's meaning cannot be pinned down from how the
// firmware uses it, the number is left numeric and the comment says so.
//
// The SPI layer is stock Klipper (spicmds.c): every register access goes
// through spidev_transfer().

#include <string.h> // memcpy, memset
#include "basecmd.h" // oid_alloc, oid_lookup, foreach_oid
#include "board/gpio.h" // gpio_out_setup, gpio_out_write
#include "board/io.h" // writeb
#include "board/irq.h" // irq_disable, irq_enable
#include "board/misc.h" // timer_read_time
#include "command.h" // DECL_COMMAND, sendf
#include "compiler.h" // container_of
#include "sched.h" // DECL_TASK, sched_add_timer, sched_wake_task
#include "spicmds.h" // spidev_oid_lookup, spidev_transfer
#include "autoconf.h" // CONFIG_QIDI_BOX_FIXES
#if CONFIG_QIDI_BOX_FIXES
#include "box_fixes.h" // box_fault_rfid
#endif
#line 34

static uint_fast8_t fm17550_event(struct timer *t);


/****************************************************************
 * FM17550 (MFRC522-class) register and command numbers
 ****************************************************************/

// SPI address byte.  Bit 0 is always 0, bits 6:1 are the register number and
// bit 7 selects the direction.  Both forms appear as literals all over the
// decompilation (e.g. 0xa8 == read of register 0x14, 0x12 == write of
// register 0x09) and are what fixes the register numbering used below.
#define FM_ADDR_READ(reg)       (((reg) << 1) | 0x80)
#define FM_ADDR_WRITE(reg)      ((reg) << 1)

// Registers touched by this firmware.  Page 0:
#define FM_CommandReg       0x01 // command and PowerDown/RcvOff bits
#define FM_ComIrqReg        0x04 // interrupt request bits
#define FM_ErrorReg         0x06 // error status of the last command
#define FM_Status2Reg       0x08 // bit 3 = MFCrypto1On
#define FM_FIFODataReg      0x09 // FIFO input/output
#define FM_FIFOLevelReg     0x0a // number of bytes in the FIFO; bit 7 = flush
#define FM_WaterLevelReg    0x0b // FIFO HiAlert/LoAlert water level
#define FM_ControlReg       0x0c // bits 2:0 = RxLastBits
#define FM_BitFramingReg    0x0d // bit 7 = StartSend, bits 2:0 = TxLastBits
#define FM_CollReg          0x0e // collision position; bit 7 = ValuesAfterColl
// Page 1:
#define FM_TxModeReg        0x12 // bit 7 = TxCRCEn
#define FM_RxModeReg        0x13 // bit 7 = RxCRCEn
#define FM_TxControlReg     0x14 // bits 1:0 = Tx2RFEn | Tx1RFEn (antenna)
#define FM_TxASKReg         0x15 // bit 6 = Force100ASK
// Page 2:
#define FM_TModeReg         0x2a // bit 7 = TAuto, bits 3:0 = TPrescaler[11:8]
#define FM_TPrescalerReg    0x2b // TPrescaler[7:0]
#define FM_TReloadRegH      0x2c // TReload[15:8]
#define FM_TReloadRegL      0x2d // TReload[7:0]

// Number of registers the fm17550_read_regs_cb command dumps: 0x00..0x1f.
#define FM_REG_DUMP_COUNT   32

// FM17550 commands written to CommandReg.
#define FM_CMD_TRANSCEIVE   0x0c // transmit FIFO, then receive
#define FM_CMD_MFAUTHENT    0x0e // MIFARE Classic authentication

// The firmware never writes a bare 0x00 (Idle) to CommandReg; it writes 0x20,
// i.e. the Idle command with bit 5 set.  On this register family bit 5 is
// PowerDown, so this parks the analog front end between frames.
// The image does not show whether the author meant plain Idle (0x00) and the
// 0x20 is a slip, or the soft power-down is deliberate.  The value 0x20 is
// written at the start of every transceive and again at the end of it
// (0x0800a9b0 and 0x0800ab3c), and the next CommandReg write - the real command
// - clears the bit again, so the chip does come back up either way.
#define FM_CMD_IDLE_POWERDOWN   0x20

// ComIrqReg bits.
#define FM_IRQ_TIMER        0x01 // TimerIRq: the countdown timer reached 0
#define FM_IRQ_ERR          0x02 // ErrIRq
#define FM_IRQ_LOALERT      0x04 // LoAlertIRq: FIFO level at/below WaterLevel
#define FM_IRQ_HIALERT      0x08 // HiAlertIRq: FIFO nearly full
#define FM_IRQ_IDLE         0x10 // IdleIRq: the command terminated by itself
#define FM_IRQ_RX           0x20 // RxIRq: a frame was received
#define FM_IRQ_TX           0x40 // TxIRq: the frame was fully transmitted
#define FM_IRQ_CLEAR_ALL    0x7f // write with bit 7 clear => clear these flags

// Bits used as masks on the registers above.
#define FM_FIFOLevel_FlushBuffer    0x80
#define FM_BitFraming_StartSend     0x80
#define FM_TMode_TAuto              0x80
#define FM_TxMode_TxCRCEn           0x80
#define FM_RxMode_RxCRCEn           0x80
#define FM_TxASK_Force100ASK        0x40
#define FM_TxControl_RFEn           0x03 // Tx1RFEn | Tx2RFEn - antenna drivers
#define FM_Status2_MFCrypto1On      0x08
#define FM_Coll_ValuesAfterColl     0x80

// ControlReg bit 4 is set once during configuration and bit 7 is set at the end
// of every transceive.  On the PN512 - the FM17550's closest documented
// relative, and the only member of the family with both reader and card modes -
// ControlReg bit 4 is Initiator (1 = behave as a reader) and bit 7 is TStopNow.
// Both uses fit: bit 4 is set once, in the "configure as a type A reader" path,
// and bit 7 is set in the teardown of each frame, where every MFRC522-derived
// driver stops the countdown timer.
// No FM17550 datasheet was available while recovering this; these two names
// are the MFRC522 family's names for the same bit positions, matched by use.
#define FM_Control_Initiator        0x10
#define FM_Control_TStopNow         0x80

// ISO14443-3 type A commands.
#define PICC_REQA           0x26 // REQA, a 7-bit short frame
#if CONFIG_QIDI_BOX_FIXES
// WUPA, also a 7-bit short frame.  ISO 14443-3
// tags answer it in IDLE and in HALT with the same ATQA, so a tag halted by
// the previous read is selected again without leaving the field.
#define PICC_WUPA           0x52
#endif
#line 123
#define PICC_ANTICOLL_CL1   0x93 // SEL for cascade level 1
#define PICC_ANTICOLL_CL2   0x95 // SEL for cascade level 2
#define PICC_ANTICOLL_CL3   0x97 // SEL for cascade level 3
#define PICC_NVB_ANTICOLL   0x20 // NVB = 2 valid bytes: an anticollision frame
#define PICC_NVB_SELECT     0x70 // NVB = 7 valid bytes: a select frame
#define PICC_HLTA           0x50 // HLTA, sent as { 0x50, 0x00 }

// MIFARE Classic commands.
#define PICC_AUTHENT1A      0x60 // authenticate with key A
#define PICC_READ           0x30 // read one 16 byte block
#define PICC_WRITE          0xa0 // write one 16 byte block (two part exchange)
#define PICC_ACK            0x0a // 4 bit ACK returned by a MIFARE command

// ATQA byte 1, bits 7:6 - the UID size.
#define ATQA_UID_SIZE_MASK  0xc0
#define ATQA_UID_SINGLE     0x00 // 4 byte UID, cascade level 1 only
#define ATQA_UID_DOUBLE     0x40 // 7 byte UID, cascade levels 1 and 2
#define ATQA_UID_TRIPLE     0x80 // 10 byte UID, cascade levels 1, 2 and 3

// The block this driver authenticates against and reads/writes.  Both the
// authentication (0x0800faa4) and the read (0x0800fb9c) and write (0x0800b228)
// hard-code block 4 - the first data block of sector 1 - and key A with the
// factory-default key.
#define FM_SPOOL_BLOCK      4
#define FM_SPOOL_BLOCK_LEN  16

// fm17550_transceive() return values.  0 means success; 0x20 means the
// countdown timer expired before the exchange finished (no tag, or no answer);
// anything else is a raw ErrorReg value (0x01 ProtocolErr, 0x02 ParityErr,
// 0x04 CRCErr, 0x08 CollErr, 0x10 BufferOvfl, 0x40 TempErr, 0x80 WrErr).
// 0x20 cannot collide with an ErrorReg bit because bit 5 of ErrorReg is unused.
#define FM_XFER_OK          0x00
#define FM_XFER_TIMEOUT     0x20

// The reset pin is not a command parameter; it is wired into the firmware.
// gpio_out_setup() is called with pin number 0x1c, and Klipper's stm32 pin
// numbering is GPIO(PORT, NUM) = (PORT - 'A') * 16 + NUM, so 0x1c == PB12.
// This matches the data dictionary, which places PB0 at 16 with a range of 16.
// Spelled as the literal rather than as GPIO('B', 12) because that macro lives
// in the stm32 board's private internal.h.
#define FM_RESET_PIN        0x1c

// Status byte reported in fm17550_read_card_return / fm17550_write_card_return.
#define FM_STATUS_NO_TAG    0 // the REQA/select cascade failed
#define FM_STATUS_OK        1 // a tag was selected
#define FM_STATUS_NO_READER 2 // the FM17550 did not answer on SPI


/****************************************************************
 * Reader state
 ****************************************************************/

// 248 bytes (0xf8), the size passed to oid_alloc() at 0x08009760.  Every offset
// below is the offset the machine code uses; see the per-field comments.
struct fm17550 {
    // 0x00: Klipper timer.  config_fm17550 stores fm17550_event in .func
    // (0x0800976c stores 0x08008219 into offset 4).
    struct timer timer;
    // 0x0c: added to timer.waketime by fm17550_event (ldr ip,[r3,#12] at
    // 0x08008228).  Nothing ever writes it, and oid_alloc()/alloc_chunk()
    // zero the whole struct, so it is permanently 0 - see fm17550_event.
    uint32_t rest_ticks;
    // 0x10: the stock Klipper SPI device, from the spi_oid config parameter.
    // Read as *(f + 0x10) and handed to spidev_transfer() by every helper.
    struct spidev_s *spi;
    // 0x14: struct gpio_out {void *regs; uint32_t bit;} - the reset line.
    // config_fm17550 does `stmia r3!, {r0, r1}` into f + 0x14 with the return
    // of gpio_out_setup(0x1c, 1), then pulses it through regs[0x18] (BSRR).
    struct gpio_out reset_pin;
    // 0x1c: set to 1 by query_fm17550 and by fm17550_event, cleared by
    // fm17550_task after it has run a select cascade (strb at 0x0800821e /
    // 0x0800985c, tested and cleared in the task at 0x080085f8).
    uint8_t flags;
    // 0x1d: the length field of the next *_return message.  Set to 32 by
    // fm17550_read_regs_cb and to 16 by the other three readers.
    uint8_t data_len;
    // 0x1e: the register dump, regs[n] == FM17550 register n, filled by
    // fm17550_dump_regs for registers 0x00..0x1f.
    uint8_t regs[FM_REG_DUMP_COUNT];
    // 0x3e..0xc1: never read and never written by any of the 168 decompiled
    // functions.  132 bytes the author reserved for something that is not in
    // this image; kept so that sizeof() stays 248 and the offsets
    // below land where the machine code puts them.
#if CONFIG_QIDI_BOX_FIXES
    // 0x3e..0xc1 in stock: unused.  The fixed build keeps the size and uses
    // the first bytes for defect N (DEFECTS.md N):
    uint8_t reader_fault;       // 0x3e  a transceive wait ran out
    uint8_t pad_3f;             // 0x3f
    uint32_t recover_time;      // 0x40  time of the last reader recovery, | 1 (0: none)
    uint8_t reserved[126];      // 0x44..0xc1
#else
#line 206
    uint8_t reserved[132];
#endif
#line 207
    // 0xc2: the two ATQA bytes, as received (fm17550_select_tag, 0x0800af6a).
    uint8_t atqa[2];
    // 0xc4: three cascade levels of 4 UID bytes + BCC.  fm17550_select_tag
    // passes f->uid, f->uid + 5 and f->uid + 10 to the anticollision helper.
    uint8_t uid[15];
    // 0xd3: one SAK byte per cascade level (f->sak, +1, +2).
    uint8_t sak[3];
    // 0xd6: the 16 byte block payload sent to the tag, and the 16 byte pattern
    // the FIFO self-test writes.  fm17550_write_card_cb fills it with 'a' x 16;
    // fm17550_read_fifo_cb fills it with 'b' x 16.
    uint8_t wbuf[FM_SPOOL_BLOCK_LEN];
    // 0xe6: the data field of fm17550_read_card_return and
    // fm17550_read_fifo_return.
    uint8_t data[FM_SPOOL_BLOCK_LEN];
    // 0xf6: the status field of fm17550_read_card_return and
    // fm17550_write_card_return.  NOTE (stock only): it follows data[16], and
    // stock's MIFARE read gets data[] unbounded (DEFECT note there).  The fixed
    // build's fm17550_read_block reads into a local rx[18].
    uint8_t status;
};
#if CONFIG_QIDI_BOX_FIXES
_Static_assert(sizeof(struct fm17550) == 0xf8
               , "struct fm17550 must keep the size oid_alloc gets");
#endif
#line 227

// The task wake struct whose address is in the literal pool at 0x0800823c
// (0x20000084), set by fm17550_event and consumed by fm17550_task.
static struct task_wake fm17550_wake;


/****************************************************************
 * Register access
 ****************************************************************/

// Read one register.  @ inlined everywhere; e.g. 0x0800aa38.
//
// The exchange is two separate one-byte spidev_transfer() calls: the first
// clocks out the address (the byte it returns is stale and discarded), the
// second clocks a zero out and the register value in.
//
// NOTE: each register access is two spidev_transfer() calls, and this printer
// configures the bus with a chip select (box.cfg cs_pin_box_rfid_*), so CS
// rises between the address and the data byte.  The field units read the
// reader correctly this way; the FM17550 datasheet's statement on split frames
// has not been checked.
//
static uint8_t
fm17550_read_reg(struct fm17550 *f, uint8_t reg)
{
    uint8_t v = FM_ADDR_READ(reg);
    spidev_transfer(f->spi, 1, 1, &v);
    v = 0;
    spidev_transfer(f->spi, 1, 1, &v);
    return v;
}

// Write one register as a single two byte frame {address, value}.
// @ inlined everywhere; e.g. 0x0800a9b4.
static void
fm17550_write_reg(struct fm17550 *f, uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { FM_ADDR_WRITE(reg), val };
    spidev_transfer(f->spi, 0, 2, buf);
}

// Read-modify-write: set the bits of mask in reg.  @ 0x0800fbfc.
static void
fm17550_set_bits(struct fm17550 *f, uint8_t reg, uint8_t mask)
{
    uint8_t buf[2];
#if CONFIG_QIDI_BOX_FIXES
    // FW-29: a read that timed out returns
    // 0xff, which was written back with the mask (into BitFramingReg: send,
    // with 7 bits in the last byte)
    uint32_t spi_before = box_faults.spi_fail;
#endif
#line 273
    buf[0] = FM_ADDR_READ(reg);
    spidev_transfer(f->spi, 1, 1, buf);
    buf[0] = 0;
    spidev_transfer(f->spi, 1, 1, buf);
#if CONFIG_QIDI_BOX_FIXES
    if (box_faults.spi_fail != spi_before) {
        f->reader_fault = 1;    // FW-29: nothing is written
        return;
    }
#endif
#line 277
    buf[1] = buf[0] | mask;         // the value, with the new bits set
    buf[0] = FM_ADDR_WRITE(reg);    // the address of the write that follows
    spidev_transfer(f->spi, 0, 2, buf);
}

// Read-modify-write: clear the bits of mask in reg.  @ inlined at 0x0800ac8c,
// 0x0800adf0, 0x0800aeb8 and 0x0800faa4; it is never a call in the image
// (e.g. the read/and/write sequence at 0x0800ac96..0x0800acda).  Without
// "inline" gcc keeps it out of line and calls it from all four.  The image
// does not show whether the source spelt it as an inline function or a macro.
static inline void
fm17550_clear_bits(struct fm17550 *f, uint8_t reg, uint8_t mask)
{
    uint8_t buf[2];
#if CONFIG_QIDI_BOX_FIXES
    // FW-29: as fm17550_set_bits, a 0xff
    // fill from a timed-out read is not written back
    uint32_t spi_before = box_faults.spi_fail;
#endif
#line 291
    buf[0] = FM_ADDR_READ(reg);
    spidev_transfer(f->spi, 1, 1, buf);
    buf[0] = 0;
    spidev_transfer(f->spi, 1, 1, buf);
#if CONFIG_QIDI_BOX_FIXES
    if (box_faults.spi_fail != spi_before) {
        f->reader_fault = 1;    // FW-29: nothing is written
        return;
    }
#endif
#line 295
    buf[1] = buf[0] & ~mask;
    buf[0] = FM_ADDR_WRITE(reg);
    spidev_transfer(f->spi, 0, 2, buf);
}


/****************************************************************
 * FIFO access
 ****************************************************************/

// Push len bytes into the FM17550 FIFO as one SPI frame.  @ 0x080098e0.
//
// The 100 byte buffer is zeroed first (a 4 byte store plus a 96 byte memset in
// the image), then the FIFODataReg write address goes in buf[0] and the payload
// after it, and the whole thing goes out in one transfer.
//
// The payload is copied by a loop, not by memcpy().  Here gcc turns the loop
// into "if (len) memcpy()" (0x080098fe cbz, 0x08009908 bl memcpy), but where
// it inlines the function into fm17550_read_fifo_cb the copy stays a byte loop
// (0x08009d48..0x08009d52).  Written with memcpy() gcc also inlined it into
// both calls in fm17550_transceive, which the image calls (0x0800aa02,
// 0x0800abaa).
//
// DEFECT (0x08009900): len is a uint8_t and is copied into buf[1..len] with no
// check against sizeof(buf).  Any len above 99 overruns the stack frame.  No
// caller in this image passes more than 16, so it is not reachable today.
static void
fm17550_write_fifo(struct fm17550 *f, uint8_t len, uint8_t *data)
{
    uint8_t buf[100] = { 0 }, i;
    buf[0] = FM_ADDR_WRITE(FM_FIFODataReg);
    for (i = 0; i < len; i++)
        buf[i + 1] = data[i];
    // len + 1 is truncated to 8 bits in the image (uxtb at 0x08009912), so a
    // len of 255 would transfer 0 bytes.  Unreachable with the callers here.
    spidev_transfer(f->spi, 0, len + 1, buf);
}

// Pull len bytes out of the FM17550 FIFO.  @ 0x08009920.
//
// This is the standard MFRC522 multi-byte read: the address is clocked out
// once per byte wanted, each transfer returning the *previous* byte, and the
// last transfer clocks out a zero to flush the final byte.  The first read is
// stored and then overwritten, which is how the discard of the pipeline's
// first (stale) byte shows up in the machine code.
static void
fm17550_read_fifo(struct fm17550 *f, uint8_t len, uint8_t *data)
{
    uint8_t v = FM_ADDR_READ(FM_FIFODataReg);
    spidev_transfer(f->spi, 1, 1, &v);
    data[0] = v;                        // stale; overwritten below when len > 1
    uint8_t i = 0;
    while (i < (int)len - 1) {
        v = FM_ADDR_READ(FM_FIFODataReg);
        spidev_transfer(f->spi, 1, 1, &v);
        data[i] = v;
        i++;
    }
    v = 0;
    spidev_transfer(f->spi, 1, 1, &v);
    data[i] = v;
}


/****************************************************************
 * Timer, antenna and type A configuration
 ****************************************************************/

// Program the FM17550 countdown timer so that it expires ms milliseconds after
// the end of a transmission.  @ 0x0800f9d4.
//
// The timer runs off the 13.56 MHz carrier divided by (2 * prescaler + 1), so
// the search below walks the prescaler up until the reload value
// (ms * 13560 - 1) / (2 * prescaler + 1) fits in 16 bits.  13560 == 0x34f8 is
// the literal the image multiplies by, which is what identifies the argument as
// milliseconds.
//
// DEFECT (0x0800fa0c): the high nibble of the prescaler is OR-ed into
// TModeReg without clearing the previous value, so TPrescaler[11:8] bits can
// only ever be set.  Once a large timeout has been programmed, the prescaler of
// every later, shorter timeout is too large and the timeout too long.
// DEFECT (0x0800fa06): if no prescaler in 0..0xffe is small enough the code
// falls out of the loop with the last (too large) quotient and truncates it to
// 16 bits, programming an unrelated reload value.  Needs ms >= 0x8000 to
// happen, which no caller does.
static void
fm17550_set_timeout_ms(struct fm17550 *f, uint32_t ms)
{
    uint32_t reload, prescaler = 0;
    for (;;) {
        // The divisor is derived from the prescaler: the image keeps the
        // prescaler as its own counter and ends the search on it (cmp with
        // 4095 at 0x0800f9f6).  With a separate "div += 2" variable gcc ends
        // the search on the divisor (cmp with 8191) instead.
        reload = (ms * 13560 - 1) / (prescaler * 2 + 1);
        if (reload < 0xffff)
            break;
        prescaler++;
        if (prescaler == 0xfff) {
            prescaler = 0x0fff;
            break;
        }
    }
    reload &= 0xffff;
    // Read and write written out here, not fm17550_set_bits(): the image does
    // the read/orr/write inline (0x0800fa0e..0x0800fa4e) instead of calling
    // 0x0800fbfc.
#if CONFIG_QIDI_BOX_FIXES
    // FW-29: no write back of the 0xff fill
    // of a timed-out TModeReg read
    uint32_t spi_before = box_faults.spi_fail;
    uint8_t tmode = fm17550_read_reg(f, FM_TModeReg);
    if (box_faults.spi_fail != spi_before) {
        f->reader_fault = 1;
        return;
    }
    fm17550_write_reg(f, FM_TModeReg, tmode | (prescaler >> 8));
#else
#line 402
    fm17550_write_reg(f, FM_TModeReg
                      , fm17550_read_reg(f, FM_TModeReg) | (prescaler >> 8));
#endif
#line 404
    fm17550_write_reg(f, FM_TPrescalerReg, prescaler);
    fm17550_write_reg(f, FM_TReloadRegH, reload >> 8);
    fm17550_write_reg(f, FM_TReloadRegL, reload);
}

// Turn the antenna drivers on if they are not on already.  @ inlined at the
// head of config_fm17550, fm17550_init_cb, fm17550_read_regs_cb,
// fm17550_read_fifo_cb, fm17550_read_card_cb and fm17550_write_card_cb (six);
// the fixed build also calls it from fm17550_recover_limited.
#line 412
static void
fm17550_antenna_on(struct fm17550 *f)
{
    uint8_t v = fm17550_read_reg(f, FM_TxControlReg);
    if ((v & FM_TxControl_RFEn) != FM_TxControl_RFEn)
        fm17550_set_bits(f, FM_TxControlReg, FM_TxControl_RFEn);
}

// Put the reader into ISO14443-A (106 kbit/s, 100% ASK) initiator mode.
// @ 0x0800fc4c.
static void
fm17550_config_iso14443a(struct fm17550 *f)
{
    // Act as a reader rather than as a card (see FM_Control_Initiator).
    fm17550_set_bits(f, FM_ControlReg, FM_Control_Initiator);
    // 100% ASK modulation, as type A requires.
    fm17550_set_bits(f, FM_TxASKReg, FM_TxASK_Force100ASK);
    // TxModeReg = RxModeReg = 0: 106 kbit/s both ways, CRC generation and CRC
    // checking off.  The select and read paths switch CRC back on when they
    // need it (fm17550_select_cl, fm17550_read_block, fm17550_halt).
    fm17550_write_reg(f, FM_TxModeReg, 0x00);
    fm17550_write_reg(f, FM_RxModeReg, 0x00);
}

// Hard-reset the FM17550 over its reset line.  @ inlined in config_fm17550
// (0x080097a8) and in fm17550_init_cb (0x080099c6).
//
// gpio_out_write() is reached through the BSRR register at regs + 0x18:
// `bit << 16` drives the pin low, `bit` drives it high.  The pin is set up high
// and is active low, so this is a 2 ms reset pulse followed by 4 ms of settling
// time.  Both delays are busy loops on timer_read_time(); 168000 and 336000
// ticks are 2.0 ms and 4.0 ms at this build's 84 MHz CONFIG_CLOCK_FREQ.
static void
fm17550_hard_reset(struct fm17550 *f)
{
    uint32_t start;

    gpio_out_write(f->reset_pin, 0);
    start = timer_read_time();
    while (timer_read_time() - start < 168000)
        ;
    gpio_out_write(f->reset_pin, 1);
    start = timer_read_time();
    while (timer_read_time() - start < 336000)
        ;
}

// Read registers 0x00..0x1f into f->regs.  @ inlined in fm17550_read_regs_cb
// (0x08009a90), fm17550_read_card_cb (0x0800b114) and fm17550_write_card_cb
// (0x0800b26c).  The address byte is stepped by 2 (one register per step) from
// 0x80, so the registers covered are 0x00 through 0x1f inclusive.
//
// The destination is a parameter that every caller passes as f->regs: in
// fm17550_read_regs_cb the image computes f->regs (add.w sl, r6, #30 at
// 0x08009ab8) before the loop and hands that same register to sendf()
// (0x08009b02).  Written as f->regs[reg] inside the function, gcc computes
// the address again after the loop and needs one callee-saved register less.
static void
fm17550_dump_regs(struct fm17550 *f, uint8_t *regs)
{
    uint8_t reg = 0;
    do {
        regs[reg] = fm17550_read_reg(f, reg);
        reg++;
    } while (reg < FM_REG_DUMP_COUNT);
}


/****************************************************************
 * Frame exchange
 ****************************************************************/

// Run one command on the FM17550 and collect its answer.  @ 0x0800a970.
//
// cmd is FM_CMD_TRANSCEIVE or FM_CMD_MFAUTHENT; no other value is handled (any
// other command spins in the wait loop until the countdown timer fires).
// send/send_len is the frame to transmit, recv/recv_bits the answer and its
// length in *bits*.  The return value is described at FM_XFER_OK above.
//
// For MFAUTHENT the FIFO is loaded before the command is issued.  For
// TRANSCEIVE it is loaded from inside the wait loop, on the first LoAlert: the
// water level is set to 32 and the FIFO is empty when the command starts, so
// LoAlertIRq is pending immediately and the first pass through the loop does
// the load.  Long answers are drained 32 bytes at a time on HiAlert.
//
// DEFECT (0x0800ac5c and 0x0800abf6): neither the HiAlert drain nor the final
// read limits the number of bytes written to recv[].  The count comes straight
// from FIFOLevelReg, so the reader can write up to the FIFO size past the end
// of whatever buffer the caller passed.  Every caller in this module passes a
// buffer of 1, 2, 4, 5 or 16 bytes.
//
// In the image the whole frame goes into the FIFO in one fm17550_write_fifo()
// call on the first LoAlert (0x0800abaa), after which send_len is 0.  The
// source below writes frames longer than 32 bytes in 32 byte pieces, but that
// branch is not in the image: every caller passes a constant length of 16 bytes
// or less, and gcc drops the branch when it links the whole program.  The
// branch is in the source because of the block layout at 0x0800ab9e (see the
// comment at the LoAlert test).  The same holds for the send_len test before
// the MFAUTHENT load (see the comment there).
//
// The loop below follows the image's control flow: one pass per ComIrqReg
// read, a break for each way the exchange can end, and the answer and the
// error status collected after the loop.  At 0x0800abd8 the image writes
// irq & FM_IRQ_RX into the send_len register: on every path that reaches that
// point send_len is already 0, so when the RxIRq test fails the value is the
// same and gcc keeps the test result in the variable's register.
#if CONFIG_QIDI_BOX_FIXES
// Defects D4 and N (DEFECTS.md D: the unbounded FIFO reads at
// 0x0800ac5c and 0x0800abf6; N: fm17550_transceive at 0x0800a970, whose wait
// loop at 0x0800aa38 has no bound).  Stock writes as many answer bytes as
// the reader reports past the end of recv, and waits for the chip without
// end, so a dead reader stops every task until the watchdog resets the
// Box.  Fixed:
//  - D4: every FIFO read into recv copies at most recv_max - recv_count
//    bytes; the excess is read into a one-byte scratch so the FIFO still
//    empties, and the transfer returns FM_XFER_BUFOVFL;
//  - N: the wait has a deadline of FM_WAIT_TICKS (20 ms, 4 x the longest
//    chip timeout used here); when it runs out reader_fault is set, the
//    fault is counted and FM_XFER_TIMEOUT returned; while reader_fault is
//    set, further transceives return FM_XFER_TIMEOUT at once.
// The rest of the exchange is the stock sequence.  Task context.
#define FM_XFER_BUFOVFL     0x10 // ErrorReg BufferOvfl: answer longer than recv
#define FM_WAIT_TICKS       timer_from_us(20000)

// Read len FIFO bytes into recv[*pcount..recv_max-1]; bytes beyond
// recv_max are read and discarded.  Returns 1 when bytes were discarded.
static uint8_t
fm17550_read_fifo_bounded(struct fm17550 *f, uint8_t len, uint8_t *recv
                          , uint8_t *pcount, uint8_t recv_max)
{
    uint8_t room = recv_max - *pcount, take = len < room ? len : room;
    // FW-30: the discard below ends after a
    // failed SPI transfer, this first read included; each further one could
    // wait its full limit
    uint32_t s = box_faults.spi_fail;
    if (take) {
        fm17550_read_fifo(f, take, &recv[*pcount]);
        *pcount += take;
    }
    if (take == len)
        return 0;
    for (; take < len; take++) {
        if (box_faults.spi_fail != s)
            break;
        uint8_t scratch;
        fm17550_read_fifo(f, 1, &scratch);
    }
    return 1;
}

static uint8_t
fm17550_transceive(struct fm17550 *f, uint8_t cmd, uint8_t *send
                   , uint8_t send_len, uint8_t *recv, uint8_t recv_max
                   , uint32_t *recv_bits)
{
    uint8_t recv_count = 0, status = FM_XFER_OK, irq, ovfl = 0;

    *recv_bits = 0;
    if (f->reader_fault)
        return FM_XFER_TIMEOUT;     // N: no wait on a reader marked faulty
    // FW-21: a hardware SPI wait that ran out (counted in spi_fail) leaves
    // 0xff in the bytes not received; such a transfer marks the reader
    // faulty and no frame is started from a partly loaded FIFO.
    uint32_t spi_before = box_faults.spi_fail;
    fm17550_set_bits(f, FM_FIFOLevelReg, FM_FIFOLevel_FlushBuffer);
    fm17550_read_reg(f, FM_FIFOLevelReg); // read back and discarded
    fm17550_write_reg(f, FM_CommandReg, FM_CMD_IDLE_POWERDOWN);
    fm17550_write_reg(f, FM_WaterLevelReg, 32);
    fm17550_write_reg(f, FM_ComIrqReg, FM_IRQ_CLEAR_ALL);

    if (cmd == FM_CMD_MFAUTHENT) {
        if (send_len)
            fm17550_write_fifo(f, send_len, send);
        // FW-21: the CommandReg write below would run MFAuthent on a
        // partly loaded FIFO
        if (box_faults.spi_fail != spi_before) {
            f->reader_fault = 1;
            return FM_XFER_TIMEOUT;
        }
        fm17550_set_bits(f, FM_BitFramingReg, FM_BitFraming_StartSend);
    }
    fm17550_set_bits(f, FM_TModeReg, FM_TMode_TAuto);
    fm17550_write_reg(f, FM_CommandReg, cmd);

    uint32_t deadline = timer_read_time() + FM_WAIT_TICKS;
    for (;;) {
        if (!timer_is_before(timer_read_time(), deadline)) {
            // N: the chip never ended the command
            f->reader_fault = 1;
            box_fault_rfid();
            status = FM_XFER_TIMEOUT;
            break;
        }
        irq = fm17550_read_reg(f, FM_ComIrqReg);
        // FW-21: tested right after this read, whose 0xff fill would end
        // the loop below as an ordinary chip timeout
        if (box_faults.spi_fail != spi_before) {
            f->reader_fault = 1;        // counted in spi_fail
            status = FM_XFER_TIMEOUT;
            break;
        }
        if (irq & FM_IRQ_TIMER) {
            status = FM_XFER_TIMEOUT;
            break;
        }
        if (cmd == FM_CMD_MFAUTHENT) {
            if (irq & FM_IRQ_IDLE)
                break;
        }
        if (cmd == FM_CMD_TRANSCEIVE) {
            if (irq & FM_IRQ_LOALERT) {
                if (send_len) {
                    if (send_len > 32) {
                        fm17550_write_fifo(f, 32, send);
                        send_len -= 32;
                        send += 32;
                    } else {
                        fm17550_write_fifo(f, send_len, send);
                        send_len = 0;
                    }
                    // FW-21: do not send a partly loaded frame (the data
                    // phase of a card write goes out here)
                    if (box_faults.spi_fail != spi_before) {
                        f->reader_fault = 1;
                        status = FM_XFER_TIMEOUT;
                        break;
                    }
                    fm17550_set_bits(f, FM_BitFramingReg
                                     , FM_BitFraming_StartSend);
                    fm17550_write_reg(f, FM_ComIrqReg, FM_IRQ_LOALERT);
                }
            }
            if (irq & FM_IRQ_HIALERT) {
                if ((irq & FM_IRQ_TX) && !send_len) {
                    uint8_t level = fm17550_read_reg(f, FM_FIFOLevelReg);
                    // FW-30: the 0xff of a
                    // timed-out level read is not a level
                    if (level > 32 && box_faults.spi_fail == spi_before) {
                        ovfl |= fm17550_read_fifo_bounded(f, 32, recv
                                                          , &recv_count
                                                          , recv_max);
                        fm17550_write_reg(f, FM_ComIrqReg, FM_IRQ_HIALERT);
                    }
                }
            }
            if ((irq & FM_IRQ_RX) && !send_len)
                break;
        }
    }

    // FW-21: no drain after a failed SPI transfer.  FIFOLevelReg would read
    // 0xff and each of some 255 transfers could wait its full limit.
    if (cmd == FM_CMD_TRANSCEIVE && box_faults.spi_fail == spi_before) {
        uint8_t level = fm17550_read_reg(f, FM_FIFOLevelReg);
        uint8_t last_bits = fm17550_read_reg(f, FM_ControlReg) & 0x07;
        // FW-30: a timed-out read of either
        // value counts as nothing received (status is set to timeout below)
        if (box_faults.spi_fail != spi_before)
            level = last_bits = 0;
        if (!level && last_bits)
            level = 1;
        if (level)
            ovfl |= fm17550_read_fifo_bounded(f, level, recv, &recv_count
                                              , recv_max);
        if (last_bits)
            *recv_bits = last_bits + (recv_count - 1) * 8;
        else
            *recv_bits = recv_count * 8;
    }
    if (!status)                // a timeout keeps FM_XFER_TIMEOUT
        status = fm17550_read_reg(f, FM_ErrorReg);
    if (ovfl)
        status = FM_XFER_BUFOVFL;   // D4: answer did not fit into recv
    // FW-21: a transfer that failed during the FIFO reads must not be
    // answered as success
    if (box_faults.spi_fail != spi_before) {
        f->reader_fault = 1;
        status = FM_XFER_TIMEOUT;
    }

    fm17550_set_bits(f, FM_ControlReg, FM_Control_TStopNow);
    fm17550_write_reg(f, FM_CommandReg, FM_CMD_IDLE_POWERDOWN);
    // FW-29: the 0xff fill of a timed-out
    // read is not written back
    {
        uint32_t s = box_faults.spi_fail;
        uint8_t bf = fm17550_read_reg(f, FM_BitFramingReg);
        if (box_faults.spi_fail == s)
            fm17550_write_reg(f, FM_BitFramingReg
                              , bf & ~FM_BitFraming_StartSend);
        else
            f->reader_fault = 1;
    }
    return status;
}
#else
#line 518
static uint8_t
fm17550_transceive(struct fm17550 *f, uint8_t cmd, uint8_t *send
                   , uint8_t send_len, uint8_t *recv, uint32_t *recv_bits)
{
    uint8_t recv_count = 0, status = FM_XFER_OK, irq;

    *recv_bits = 0;
    fm17550_set_bits(f, FM_FIFOLevelReg, FM_FIFOLevel_FlushBuffer);
    fm17550_read_reg(f, FM_FIFOLevelReg); // read back and discarded
    fm17550_write_reg(f, FM_CommandReg, FM_CMD_IDLE_POWERDOWN);
    // Water level 32: HiAlert at 32 bytes used, LoAlert at 32 bytes or fewer.
    fm17550_write_reg(f, FM_WaterLevelReg, 32);
    fm17550_write_reg(f, FM_ComIrqReg, FM_IRQ_CLEAR_ALL);

    if (cmd == FM_CMD_MFAUTHENT) {
        // Authentication takes its 12 bytes before the command is issued.
        //
        // The send_len test is not in the image: every caller passes a
        // non-zero constant length, so gcc removes it at link time.  It decides
        // the layout at 0x0800a9fa..0x0800aa0c: with the test, the first block
        // of this branch holds no call, gcc predicts the branch at 34% instead
        // of 20%, and the load stays on the fall-through path after the
        // "cmp r6, #14; bne" at 0x0800a9f8, as in the image.  Without it the
        // load is moved behind the function's return.
        if (send_len)
            fm17550_write_fifo(f, send_len, send);
        // In the MFRC522 family StartSend is documented as meaningful only
        // together with Transceive, but the firmware sets it here as well (0x0800aa06).
        fm17550_set_bits(f, FM_BitFramingReg, FM_BitFraming_StartSend);
    }
    // TAuto: start the countdown timer automatically at the end of transmission
    // so that a silent tag shows up as TimerIRq.
    fm17550_set_bits(f, FM_TModeReg, FM_TMode_TAuto);
    fm17550_write_reg(f, FM_CommandReg, cmd);

    // DEFECT (DEFECTS.md section N): this wait has no counter
    // and no time check of its own; every back edge of the image's loop goes
    // to 0x0800aa38.  It ends only when the chip sets the timer bit, the idle
    // bit (command 14) or the receive bit (command 12).  The error bit
    // (FM_ComIrqReg bit 1) is never tested.  If the chip never sets those
    // bits, the loop never returns; it runs inside run_tasks, so every other
    // task stops with it, including the watchdog kick at 0x0800880e.
    for (;;) {
        irq = fm17550_read_reg(f, FM_ComIrqReg);
        if (irq & FM_IRQ_TIMER) {
            // Nothing answered in time.  A transceive still drains whatever
            // partial frame is in the FIFO, so the caller gets both
            // FM_XFER_TIMEOUT and any bytes that did arrive.
            status = FM_XFER_TIMEOUT;
            break;
        }
        if (cmd == FM_CMD_MFAUTHENT) {
            // MFAuthent ends by itself; there is no frame to read back.
            if (irq & FM_IRQ_IDLE)
                break;
        }
        if (cmd == FM_CMD_TRANSCEIVE) {
            if (irq & FM_IRQ_LOALERT) {
                if (send_len) {
                    // There is room in the FIFO: load the frame and start
                    // the transmission.
                    //
                    // The send_len > 32 branch is not in the image (one
                    // write_fifo call at 0x0800abaa, no compare with 32):
                    // every caller sends 16 bytes or less, so gcc removes it
                    // at link time.  It decides the layout at 0x0800ab9e:
                    // with it, the first block after the send_len test holds
                    // no call, the test is predicted at 50%, and the load
                    // (0x0800aba4..0x0800abe0) is the fall-through of the
                    // "cmp.w sl, #0; beq" at 0x0800ab9e, as in the image.
                    if (send_len > 32) {
                        fm17550_write_fifo(f, 32, send);
                        send_len -= 32;
                        send += 32;
                    } else {
                        fm17550_write_fifo(f, send_len, send);
                        send_len = 0;
                    }
                    fm17550_set_bits(f, FM_BitFramingReg
                                     , FM_BitFraming_StartSend);
                    fm17550_write_reg(f, FM_ComIrqReg, FM_IRQ_LOALERT);
                }
            }
            // Sent, and the FIFO is filling with the answer: empty 32 bytes
            // out of it mid-frame so that answers longer than the FIFO are not
            // lost, then clear HiAlert.  gcc combines the two bit tests into
            // the single "and.w r3, r4, #72; cmp r3, #72" of the image
            // (0x0800aa70, 0x0800abd0, 0x0800abe2).  Written as one test of
            // both bits the blocks at 0x0800abe2..0x0800ac26 come out in
            // another order (225 of the function's 292 instructions agree);
            // written as two nested tests the order is the image's.
            if (irq & FM_IRQ_HIALERT) {
                if ((irq & FM_IRQ_TX) && !send_len) {
                    uint8_t level = fm17550_read_reg(f, FM_FIFOLevelReg);
                    if (level > 32) {
                        fm17550_read_fifo(f, 32, &recv[recv_count]);
                        recv_count += 32;
                        fm17550_write_reg(f, FM_ComIrqReg, FM_IRQ_HIALERT);
                    }
                }
            }
            if ((irq & FM_IRQ_RX) && !send_len)
                break;
        }
    }

    if (cmd == FM_CMD_TRANSCEIVE) {
        // Collect the tail of the answer and work out its length in bits.
        // RxLastBits says how many bits of the final byte are valid; it is what
        // makes a 4 bit MIFARE ACK distinguishable from a full byte.
        uint8_t level = fm17550_read_reg(f, FM_FIFOLevelReg);
        uint8_t last_bits = fm17550_read_reg(f, FM_ControlReg) & 0x07;
        // The FIFO reads back empty but there is a partial byte: read one
        // byte anyway.  This is the path a 4 bit ACK comes in on.  Written
        // as "level = 1" this gives the image's layout at 0x0800aade: the
        // one-byte read (0x0800aae4..0x0800aafa) follows the RxLastBits test
        // and the bit-count stores are shared with the level != 0 path
        // (0x0800ac08, 0x0800ac1a).
        if (!level && last_bits)
            level = 1;
        if (level) {
            fm17550_read_fifo(f, level, &recv[recv_count]);
            recv_count += level;
        }
        if (last_bits)
            *recv_bits = last_bits + (recv_count - 1) * 8;
        else
            *recv_bits = recv_count * 8;
    }
    if (!status)                // a timeout keeps FM_XFER_TIMEOUT
        status = fm17550_read_reg(f, FM_ErrorReg);

    fm17550_set_bits(f, FM_ControlReg, FM_Control_TStopNow);
    fm17550_write_reg(f, FM_CommandReg, FM_CMD_IDLE_POWERDOWN);
    {
        uint8_t bf = fm17550_read_reg(f, FM_BitFramingReg);
        fm17550_write_reg(f, FM_BitFramingReg, bf & ~FM_BitFraming_StartSend);
    }
    return status;
}
#endif
#line 658


/****************************************************************
 * ISO14443-3 type A anticollision and select
 ****************************************************************/

// One cascade level of anticollision: send { sel, 0x20 } and store the 4 UID
// bytes and the BCC the tag answers with.  @ 0x0800ac8c.  Returns 0 on success
// and 1 on failure, which is why the body ends in a comparison.
//
// uid must have room for 5 bytes: uid[0..3] is the UID fragment (or the cascade
// tag plus three UID bytes at levels 2 and 3) and uid[4] is the BCC.
static uint8_t
fm17550_anticoll_cl(struct fm17550 *f, uint8_t sel, uint8_t *uid)
{
    uint8_t buf[2], recv[5], status;
    uint32_t recv_bits;

    // Anticollision frames carry no CRC and must not be deciphered.
    fm17550_clear_bits(f, FM_TxModeReg, FM_TxMode_TxCRCEn);
    fm17550_clear_bits(f, FM_RxModeReg, FM_RxMode_RxCRCEn);
    fm17550_clear_bits(f, FM_Status2Reg, FM_Status2_MFCrypto1On);
    // Whole bytes in and out.
    fm17550_write_reg(f, FM_BitFramingReg, 0x00);
    // CollReg is *written* with 0x80, i.e. ValuesAfterColl is set,
    // where the common MFRC522 drivers clear it before anticollision.  With the
    // bit set the received bits are kept after a collision instead of being
    // zeroed.  This driver never reads the collision position back, so with
    // more than one tag in the field it just reports the BCC mismatch below.
    fm17550_write_reg(f, FM_CollReg, FM_Coll_ValuesAfterColl);

    buf[0] = sel;                   // 0x93, 0x95 or 0x97
    buf[1] = PICC_NVB_ANTICOLL;     // NVB: 2 valid bytes, so send no UID bits
    fm17550_set_timeout_ms(f, 1);
    // The result is built in a status variable with the success path inside
    // the if: written as early returns, gcc gives the final BCC compare the
    // registers the other way round (the image computes the XOR in r3 and
    // the BCC byte in r0, subs r0, r0, r3 at 0x0800ade4).
#if CONFIG_QIDI_BOX_FIXES
    status = fm17550_transceive(f, FM_CMD_TRANSCEIVE, buf, 2, recv
                                , sizeof(recv), &recv_bits); // D4: bounded
#else
#line 696
    status = fm17550_transceive(f, FM_CMD_TRANSCEIVE, buf, 2, recv
                                , &recv_bits);
#endif
#line 698
    if (status == 0 && recv_bits == 40) {   // exactly 5 bytes: 4 UID + BCC
        memcpy(uid, recv, 5);
        // The BCC is the XOR of the four UID bytes; a mismatch is a failure.
        if ((uint8_t)(uid[0] ^ uid[1] ^ uid[2] ^ uid[3]) != uid[4])
            status = 1;
    } else {
        status = 1;
    }
    return status;
}

// One cascade level of select: send { sel, 0x70, uid[0..3], bcc } with CRC and
// store the SAK the tag answers with.  @ 0x0800adf0.  Returns 0 or 1.
static uint8_t
fm17550_select_cl(struct fm17550 *f, uint8_t sel, uint8_t *uid, uint8_t *sak)
{
    // The image places buf (sp+24, 0x0800ae98) above recv (sp+16,
    // 0x0800aeaa), and buf shares its slot with the register helpers' two
    // byte buffer.  gcc orders stack slots by size, largest highest, so recv
    // is not larger than buf: 5 to 7 bytes, as recv at sp+16 with recv_bits
    // at sp+12 leaves 8 bytes for it.  The image does not show which size.
    uint8_t buf[7], recv[5];
    uint32_t recv_bits;

    fm17550_write_reg(f, FM_BitFramingReg, 0x00);
    // A select frame is CRC protected in both directions.
    fm17550_set_bits(f, FM_TxModeReg, FM_TxMode_TxCRCEn);
    fm17550_set_bits(f, FM_RxModeReg, FM_RxMode_RxCRCEn);
    fm17550_clear_bits(f, FM_Status2Reg, FM_Status2_MFCrypto1On);

    buf[0] = sel;
    buf[1] = PICC_NVB_SELECT;       // NVB: 7 valid bytes, the full UID + BCC
    memcpy(&buf[2], uid, 5);        // 4 UID bytes and the BCC
    fm17550_set_timeout_ms(f, 1);
    // Success inside the if, failure after it: that is the layout of
    // 0x0800aea0..0x0800aeb4, where the "return 1" falls through after the
    // cbz and the SAK store sits at the end.  With "if (...) return 1;" gcc
    // lays the two the other way round.
#if CONFIG_QIDI_BOX_FIXES
    if (fm17550_transceive(f, FM_CMD_TRANSCEIVE, buf, 7, recv, sizeof(recv)
                           , &recv_bits) == 0) {           // D4: bounded
#else
#line 736
    if (fm17550_transceive(f, FM_CMD_TRANSCEIVE, buf, 7, recv, &recv_bits)
        == 0) {
#endif
#line 738
        // The answer length is not checked here (it is in the
        // anticollision helper), so a short or empty answer still yields
        // "success" with recv[0] as the SAK.
#if CONFIG_QIDI_BOX_FIXES
        // A SAK answer is 1 byte, 8 bits with CRC_A
        // stripped or 24 with it kept; any other length is counted (sak=)
        // and nothing else changes, since nothing reads f->sak.  This
        // gives a bench test the evidence a length check would need.
        if (recv_bits != 8 && recv_bits != 24)
            box_faults.rfid_sak++;
#endif
#line 741
        *sak = recv[0];
        return 0;
    }
    return 1;
}

// REQA: wake a type A tag and collect its 2 byte ATQA.  Returns 0, or 1 if
// the exchange failed or the answer was not exactly 16 bits.  @ inlined at the
// head of fm17550_select_tag (0x0800aeb8..0x0800afe8).
//
// The image shows this as a separate function by three things gcc does only
// when REQA's buffers die before the cascade and its failure is not an early
// return of fm17550_select_tag: the level 3 select is a tail call (b.w at
// 0x0800b058), the "return 1" block sits right after the ATQA length test
// (0x0800afd2), and the cascade levels are laid out 3, 1, 2 with level 1
// falling into level 2 (0x0800aff4, 0x0800b05c, 0x0800b084).  The image does
// not show the function's name.
static uint8_t
fm17550_request(struct fm17550 *f, uint8_t *atqa)
{
    uint8_t buf[1], recv[2], status;
    uint32_t recv_bits;

    // REQA is sent without CRC, and the crypto unit must be off.
    fm17550_clear_bits(f, FM_TxModeReg, FM_TxMode_TxCRCEn);
    fm17550_clear_bits(f, FM_RxModeReg, FM_RxMode_RxCRCEn);
    fm17550_clear_bits(f, FM_Status2Reg, FM_Status2_MFCrypto1On);
    // TxLastBits = 7: REQA is a 7 bit short frame.
    fm17550_write_reg(f, FM_BitFramingReg, 0x07);

#if CONFIG_QIDI_BOX_FIXES
    buf[0] = PICC_WUPA;
#else
#line 771
    buf[0] = PICC_REQA;
#endif
#line 772
    fm17550_set_timeout_ms(f, 1);
#if CONFIG_QIDI_BOX_FIXES
    status = fm17550_transceive(f, FM_CMD_TRANSCEIVE, buf, 1, recv
                                , sizeof(recv), &recv_bits); // D4: bounded
#else
#line 773
    status = fm17550_transceive(f, FM_CMD_TRANSCEIVE, buf, 1, recv
                                , &recv_bits);
#endif
#line 775
    if (status == 0 && recv_bits == 16) {   // ATQA is exactly 2 bytes
        atqa[0] = recv[0];
        atqa[1] = recv[1];
    } else {
        status = 1;
    }
    return status;
}

// Full type A activation: REQA, then the anticollision/select cascade.
// @ 0x0800aeb8.  Returns 0 if a tag was selected, 1 otherwise.
//
// atqa gets the 2 ATQA bytes, uid gets up to three 5 byte cascade fragments and
// sak one SAK per cascade level.
//
// Every step's result is kept in one variable and that variable is what the
// function returns when no cascade level applies: at 0x0800aff2 the
// reserved-size exit branches to 0x0800afd4, which returns r0 as the last
// call left it (0 from REQA, or the last select's result).
static uint8_t
fm17550_select_tag(struct fm17550 *f, uint8_t *atqa, uint8_t *uid, uint8_t *sak)
{
    uint8_t status = fm17550_request(f, atqa);
    if (status == 1)
        return 1;

    // Bits 7:6 of the first ATQA byte give the UID size, which is how many
    // cascade levels have to be run.  The size is taken from atqa[0] afresh
    // for every test: the image reloads atqa[0] after cascade level 1
    // (0x0800b07a) and after level 2 (0x0800b0c6), because the calls in
    // between could have changed it through the pointer.
    if ((atqa[0] & ATQA_UID_SIZE_MASK) == ATQA_UID_SINGLE) {
        // 4 byte UID: cascade level 1 only.
        status = fm17550_anticoll_cl(f, PICC_ANTICOLL_CL1, uid);
        if (status == 1)
            return 1;
        status = fm17550_select_cl(f, PICC_ANTICOLL_CL1, uid, sak);
        if (status == 1)
            return 1;
    }
    if ((atqa[0] & ATQA_UID_SIZE_MASK) == ATQA_UID_DOUBLE) {
        // 7 byte UID: cascade levels 1 and 2.
        status = fm17550_anticoll_cl(f, PICC_ANTICOLL_CL1, uid);
        if (status == 1)
            return 1;
        status = fm17550_select_cl(f, PICC_ANTICOLL_CL1, uid, sak);
        if (status == 1)
            return 1;
        status = fm17550_anticoll_cl(f, PICC_ANTICOLL_CL2, uid + 5);
        if (status == 1)
            return 1;
        status = fm17550_select_cl(f, PICC_ANTICOLL_CL2, uid + 5, sak + 1);
        if (status == 1)
            return 1;
    }
    if ((atqa[0] & ATQA_UID_SIZE_MASK) == ATQA_UID_TRIPLE) {
        // 10 byte UID: cascade levels 1, 2 and 3.
        status = fm17550_anticoll_cl(f, PICC_ANTICOLL_CL1, uid);
        if (status == 1)
            return 1;
        status = fm17550_select_cl(f, PICC_ANTICOLL_CL1, uid, sak);
        if (status == 1)
            return 1;
        status = fm17550_anticoll_cl(f, PICC_ANTICOLL_CL2, uid + 5);
        if (status == 1)
            return 1;
        status = fm17550_select_cl(f, PICC_ANTICOLL_CL2, uid + 5, sak + 1);
        if (status == 1)
            return 1;
        status = fm17550_anticoll_cl(f, PICC_ANTICOLL_CL3, uid + 10);
        if (status == 1)
            return 1;
        return fm17550_select_cl(f, PICC_ANTICOLL_CL3, uid + 10, sak + 2);
    }
    // DEFECT (0x0800aff2): an ATQA whose UID size bits are the reserved value
    // 0xc0 reaches here with status still 0 from the REQA exchange, so the
    // caller is told a tag was selected although no cascade level ever ran
    // and uid[]/sak[] still hold whatever the previous tag left there.
#if CONFIG_QIDI_BOX_FIXES
    // UID size bits 11b are reserved; no cascade level
    // ran, so nothing was selected.  The single-size branch above ends here
    // too, with status 0, so only the reserved size is failed: a plain
    // "return 1" would fail every 4-byte-UID read.
    if ((atqa[0] & ATQA_UID_SIZE_MASK) == ATQA_UID_SIZE_MASK)
        return 1;
#endif
#line 853
    return status;
}

// Send HLTA, putting the selected tag back to sleep.  @ 0x0800fc98.
//
// The command bytes are stored separately (strb [sp,#12] at 0x0800fcaa, strb
// [sp,#13] at 0x0800fcb8) and passed as the send buffer (add r2,sp,#12 at
// 0x0800fce6).  The receive buffer is sp+16 (add r5,sp,#16 at 0x0800fc9e),
// the same stack slot gcc gave the 2 byte buffer of the inlined
// fm17550_write_reg() (strb [sp,#16] at 0x0800fcb2, strb [sp,#17] at
// 0x0800fcbc); the two lifetimes do not overlap, so the slot is shared.
// recv_bits is sp+20 (str [sp,#20] at 0x0800fcb6).  A correctly behaving tag
// stays silent after HLTA; any answer is written into recv and past it,
// because fm17550_transceive() does not bound its writes.
static void
fm17550_halt(struct fm17550 *f)
{
    uint8_t halt[2], recv[2];
    uint32_t recv_bits = 0;

    halt[0] = PICC_HLTA;
    halt[1] = 0x00;
    fm17550_write_reg(f, FM_BitFramingReg, 0x00);
    fm17550_set_bits(f, FM_TxModeReg, FM_TxMode_TxCRCEn);
    fm17550_set_bits(f, FM_RxModeReg, FM_RxMode_RxCRCEn);
    fm17550_set_timeout_ms(f, 1);
#if CONFIG_QIDI_BOX_FIXES
    fm17550_transceive(f, FM_CMD_TRANSCEIVE, halt, 2, recv, sizeof(recv)
                       , &recv_bits);                      // D4: bounded
#else
#line 879
    fm17550_transceive(f, FM_CMD_TRANSCEIVE, halt, 2, recv, &recv_bits);
#endif
#line 880
}


/****************************************************************
 * MIFARE Classic authentication and block access
 ****************************************************************/

// A global, not a per-oid field: once any authentication has succeeded, this is
// set to 1 and is never cleared again (@ 0x200003aa, written only at
// 0x0800b3fc and read only at 0x0800fbf4).
//
// DEFECT: fm17550_read_block() skips authentication entirely when this is set.
// A tag has to be authenticated after every select, so from the first
// successful fm17550_write_card_cb onwards every fm17550_read_card_cb issues
// the MIFARE READ without authenticating, the tag ignores it, and - because
// fm17550_read_block() returns void - the caller still reports success.
//
// The image does not show the variable's name.  It does show where gcc put
// it: 0x200003aa, the byte after usb_xfer_size (0x200003a9) at the end of the
// .bss partition that runs alphabetically from alloc_end (0x20000038).  gcc
// lays .bss out alphabetically by name inside a partition, so the name must
// sort after "usb_xfer_size"; under the earlier name fm17550_authenticated the
// build put it at 0x20000081.
#if CONFIG_QIDI_BOX_FIXES
// Defect C (DEFECTS.md C; flag at 0x200003aa set by
// fm17550_write_card_cb 0x0800b228, tested at 0x0800fb9c): the fixed build
// has no such flag; fm17550_read_block authenticates on every call.
#else
#line 903
static uint8_t write_card_authenticated;
#endif
#line 904

// The factory-default MIFARE Classic key A, FF FF FF FF FF FF.  The image
// holds these six bytes once, at 0x080110f8; both users load that address from
// their literal pools (0x0800b3f4 and 0x0800fbf8) and copy the bytes into a
// stack array with ldmia/str/strh inside the branch that uses them.
//
// Where it sits fixes how it is declared.  0x080110f8 is right after
// initial_pins (which ends there) and right before adc_pins (0x08011100), with
// 00 00 in 0x080110fe..0x080110ff; cdc_config_descriptor at 0x080101bc follows
// longjmp directly.  A six-byte array is folded by gcc into an anonymous
// mergeable string constant (.rodata.<function>.str1.4), which the build put
// at the start of that partition's read-only data, in front of
// cdc_config_descriptor.  An eight-byte array with six initialised bytes stays
// a named object (its last two bytes are the 00 00 at 0x080110fe), and named
// read-only objects are laid out by name inside a partition: it lands after
// initial_pins, the last one of that partition, only if its name sorts after
// "initial_pins".  The image does not show the name itself.
static const uint8_t mifare_default_key[8] = {
    0xff, 0xff, 0xff, 0xff, 0xff, 0xff
};

// Authenticate block FM_SPOOL_BLOCK with key A.  @ 0x0800faa4.
// Returns 0 on success, 1 on failure.
//
// key is 6 bytes and uid the first 4 UID bytes; the FIFO payload for MFAuthent
// is { cmd, block, key[0..5], uid[0..3] }.
static uint8_t
fm17550_auth(struct fm17550 *f, uint8_t *key, uint8_t *uid)
{
    // recv is one byte: the image puts recv_bits at sp+16, recv at sp+12
    // (0x0800fb46, 0x0800fb48) and the Status2Reg read byte at sp+15
    // (0x0800fb6e).  gcc sorts stack slots by size and then by alignment, so
    // recv comes after the one-byte read buffer only if it is a one-byte,
    // word-aligned array.
    uint8_t buf[12], recv[1];
    uint32_t recv_bits;

    // Drop any crypto state from an earlier session before authenticating.
    fm17550_clear_bits(f, FM_Status2Reg, FM_Status2_MFCrypto1On);

    buf[0] = PICC_AUTHENT1A;        // key A
    buf[1] = FM_SPOOL_BLOCK;        // block 4
    // Byte by byte, not memcpy: the image copies the ten bytes with ten
    // ldrb/strb pairs (0x0800faf6..0x0800fb3a).  memcpy() gives one word and
    // one halfword load/store for the key and one word for the UID.
    buf[2] = key[0];
    buf[3] = key[1];
    buf[4] = key[2];
    buf[5] = key[3];
    buf[6] = key[4];
    buf[7] = key[5];
    buf[8] = uid[0];
    buf[9] = uid[1];
    buf[10] = uid[2];
    buf[11] = uid[3];
    fm17550_set_timeout_ms(f, 2);
#if CONFIG_QIDI_BOX_FIXES
    if (fm17550_transceive(f, FM_CMD_MFAUTHENT, buf, 12, recv, sizeof(recv)
                           , &recv_bits))                  // D4: bounded
#else
#line 960
    if (fm17550_transceive(f, FM_CMD_MFAUTHENT, buf, 12, recv, &recv_bits))
#endif
#line 961
        return 1;
    // Authentication succeeded only if the chip's crypto unit came up.
    uint8_t st2 = fm17550_read_reg(f, FM_Status2Reg);
    return ((st2 ^ FM_Status2_MFCrypto1On) & 0x0f) >> 3;
}

// Authenticate (unless write_card_authenticated says not to) and read block 4 into
// data.  @ 0x0800fb9c.
//
// DEFECT: the function returns void.  When the authentication fails it returns
// without reading anything and the caller cannot tell: data keeps whatever was
// in it, and fm17550_read_card_cb goes on to report status 1.
//
// DEFECT: the answer to a MIFARE READ is 18 bytes (16 data + CRC_A) and no
// length limit is passed down, so the two CRC bytes land past the end of the
// 16 byte buffer.  Where the caller passes f->data, that is f->status and the
// byte after it - so the status byte the caller then sends to the host is the
// low CRC byte of the block, not the 1 it stored before the call.
// The image does not show which: that holds only if the FM17550 leaves the
// received CRC in the FIFO, as the MFRC522 does, even with RxCRCEn set.  If this part strips it,
// only 16 bytes arrive and the status byte survives.  A capture of one read,
// or the FM17550 datasheet's RxModeReg description, would answer it.
#if CONFIG_QIDI_BOX_FIXES
// Defects C and D5 (DEFECTS.md C: authentication skipped
// after one write, flag tested at 0x0800fb9c; D: the read given f->data as
// its receive buffer with no bound, so the CRC bytes overwrite f->status).
// Fixed: block 4 is authenticated with key A on every call and read into
// a local rx of 18 bytes; only a 16- or 18-byte answer (CRC_A stripped or
// kept) is copied into data[16].  Returns 0 on success, 1 when the
// authentication, the read or its length failed; data is unchanged on
// failure.  Task context.
//
// The four UID bytes MIFARE authentication takes
// are the last four of the UID (NXP AN10927 and the MFRC522 reference
// driver's uid + size - 4, as recalled; neither document has been
// checked, and only a 7-byte-UID bench test settles it).
// uid[] holds whole cascade frames (fm17550_select_tag: the
// cascade tag 0x88 first at levels 1 and 2), so for a double size UID
// those are uid + 5 (UID3..6) and for a triple size UID uid + 10
// (UID6..9).  Single size UIDs, every tag that works today, keep uid; the
// reserved size already fails the select.
static uint8_t *
fm17550_auth_uid(struct fm17550 *f)
{
    switch (f->atqa[0] & ATQA_UID_SIZE_MASK) {
    case ATQA_UID_DOUBLE: return f->uid + 5;
    case ATQA_UID_TRIPLE: return f->uid + 10;
    default: return f->uid;
    }
}

static uint8_t
fm17550_read_block(struct fm17550 *f, uint8_t *data)
{
    uint8_t buf[2], rx[FM_SPOOL_BLOCK_LEN + 2], key[6];
    uint32_t recv_bits;
    memcpy(key, mifare_default_key, sizeof(key));
    if (fm17550_auth(f, key, fm17550_auth_uid(f)))
        return 1;
    fm17550_set_timeout_ms(f, 3);
    buf[0] = PICC_READ;
    buf[1] = FM_SPOOL_BLOCK;
    if (fm17550_transceive(f, FM_CMD_TRANSCEIVE, buf, 2, rx, sizeof(rx)
                           , &recv_bits))
        return 1;
    // 16 bytes when the chip strips CRC_A, 18 when it keeps it
    if (recv_bits != 16 * 8 && recv_bits != 18 * 8)
        return 1;
    memcpy(data, rx, FM_SPOOL_BLOCK_LEN);
    return 0;
}

// Defect N (DEFECTS.md N): after a reader fault, hard reset
// and re-initialise the reader, at most once per second (FM_RECOVER_TICKS).
// In between, reader_fault stays set: read_card answers "no reader" and
// every transceive returns at once without waiting on the chip.  A reset
// costs about 6 ms of busy wait (fm17550_hard_reset).  Task context.
#define FM_RECOVER_TICKS (CONFIG_CLOCK_FREQ)   // at most one recovery per second

static void
fm17550_recover_limited(struct fm17550 *f)
{
    uint32_t now = timer_read_time();
    // The time since the last recovery as an
    // unsigned difference, wrap-safe for any gap below 2^32 ticks (51.1 s);
    // a gap whose remainder modulo 51.1 s is below 1 s defers by at most
    // 1 s.  The old test, timer_is_before(now, last + 1 s), read true again
    // from 26.6 s after a recovery and blocked recoveries for up to 25.6 s.
    if (f->recover_time && now - f->recover_time < FM_RECOVER_TICKS)
        return;
    f->recover_time = now | 1;
    // FW-21: a hardware SPI wait that ran out during the re-initialisation
    // means its register writes did not reach the reader; the fault stays
    // set and the next recovery, one second later, tries again (same rule
    // as command_fm17550_init_cb).
    uint32_t spi_before = box_faults.spi_fail;
    fm17550_hard_reset(f);
    fm17550_antenna_on(f);
    fm17550_config_iso14443a(f);
    if (box_faults.spi_fail == spi_before)
        f->reader_fault = 0;
}
#else
#line 983
static void
fm17550_read_block(struct fm17550 *f, uint8_t *data)
{
    uint8_t buf[2];
    uint32_t recv_bits;
    // Declared at function scope and filled inside the branch: the image
    // copies the key inside the branch (0x0800fbac..0x0800fbb8), and key
    // (sp+16), recv_bits (sp+12, 0x0800fbce) and buf (sp+8, 0x0800fbda) each
    // have their own stack slot, which gcc gives a block-scope key only if its
    // lifetime overlaps the others'.
    uint8_t key[6];
    // The authentication result is kept in a variable and tested after the
    // branch: with "if (auth) return;" inside the branch gcc sets up the
    // set_timeout_ms(f, 3) arguments as movs r1 / mov r0, the image has
    // mov r0, r4 / movs r1, #3 (0x0800fbc6).
    uint8_t status = 0;

    if (write_card_authenticated != 1) {
        memcpy(key, mifare_default_key, sizeof(key));
        status = fm17550_auth(f, key, f->uid);
    }
    if (status == 0) {
        fm17550_set_timeout_ms(f, 3);
        buf[0] = PICC_READ;
        buf[1] = FM_SPOOL_BLOCK;
        fm17550_transceive(f, FM_CMD_TRANSCEIVE, buf, 2, data, &recv_bits);
    }
}
#endif
#line 1011


/****************************************************************
 * Commands
 ****************************************************************/

// config_fm17550 @ 0x08009754.  Allocate the reader state, bind it to an SPI
// device, reset the chip and configure it for type A.
void
command_config_fm17550(uint32_t *args)
{
    struct fm17550 *f = oid_alloc(args[0], command_config_fm17550, sizeof(*f));
    f->timer.func = fm17550_event;
    f->spi = spidev_oid_lookup(args[1]);
    // The reset line is not a parameter: PB12, set up high (inactive).
    f->reset_pin = gpio_out_setup(FM_RESET_PIN, 1);
#if CONFIG_QIDI_BOX_FIXES
    // FW-31: a SPI wait that ran out during
    // the setup leaves the chip partly configured
    uint32_t spi_before = box_faults.spi_fail;
#endif
#line 1027
    fm17550_hard_reset(f);
    fm17550_antenna_on(f);
    fm17550_config_iso14443a(f);
#if CONFIG_QIDI_BOX_FIXES
    // FW-31: the next card command answers "no reader" and runs
    // the recovery, which sets the chip up again
    if (box_faults.spi_fail != spi_before)
        f->reader_fault = 1;
#endif
#line 1030
}
DECL_COMMAND(command_config_fm17550, "config_fm17550 oid=%c spi_oid=%c");

// The timer fm17550 uses to schedule a card-detection pass.  @ 0x08008218.
//
// DEFECT: f->rest_ticks (offset 0x0c) is never written by anything, and
// oid_alloc() zeroes the struct, so the waketime update is a no-op.  It does
// not cause a runaway because the function returns SF_DONE (the image returns
// 0, and sched.h at ae227d485cda has SF_DONE=0, SF_RESCHEDULE=1), so the timer
// fires exactly once per query_fm17550 and the "periodic" query the command
// name suggests never happens.
static uint_fast8_t
fm17550_event(struct timer *t)
{
    struct fm17550 *f = container_of(t, struct fm17550, timer);
    f->flags = 1;
    sched_wake_task(&fm17550_wake);
    f->timer.waketime += f->rest_ticks;
    return SF_DONE;
}

// query_fm17550 @ 0x08009838.  Ask for one card-detection pass rest_ticks from
// now; rest_ticks == 0 just cancels a pending one.
void
command_query_fm17550(uint32_t *args)
{
    struct fm17550 *f = oid_lookup(args[0], command_config_fm17550);
    // NOTE: the flag is raised here as well as in the timer, before the timer
    // is even scheduled.  Nothing reads it until the wake arrives, so the only
    // visible effect is that a cancelled query leaves flags set.
#if CONFIG_QIDI_BOX_FIXES
    // FW-15: since the task skips an idle
    // reader instead of stopping, a flag raised here would be served early by
    // another reader's wake, and a cancelled query would still scan.  Only
    // the timer asks for a pass.  It is deleted first, so it cannot set the
    // flag again after the clear.
    sched_del_timer(&f->timer);
    f->flags = 0;
#else
#line 1060
    f->flags = 1;
    sched_del_timer(&f->timer);
#endif
#line 1062
    if (!args[1])
        return;
    irq_disable();
    f->timer.waketime = args[1] + timer_read_time();
    sched_add_timer(&f->timer);
    irq_enable();
}
DECL_COMMAND(command_query_fm17550, "query_fm17550 oid=%c rest_ticks=%u");

// The background half of query_fm17550.  @ inlined into the main loop at
// 0x080085e2 (the task list is inlined by LTO in the shipped image).
//
// It runs one full REQA/select cascade and leaves the ATQA, UID and SAK in the
// reader state.  It sends nothing to the host; the host has to follow up with
// fm17550_read_card_cb to see anything.
void
fm17550_task(void)
{
    if (!sched_check_wake(&fm17550_wake))
        return;
    uint8_t oid;
    struct fm17550 *f;
    foreach_oid(oid, f, command_config_fm17550) {
        // NOTE: the image leaves the oid scan here instead of skipping to
        // the next oid, so with more than one reader configured only the
        // ones before the first idle reader are ever polled.
        //
        // Written as a return, not a break.  Both leave the task with the
        // same instructions here, but they give gcc different internal
        // numbering for the whole of run_tasks, and only the return gives
        // the operand order the image has in two later inlined tasks: "cmp
        // r1, r4" (count, oid) in trsync_task's oid scan at 0x0800864c and
        // in counter_task's at 0x08008808.  With a break gcc emits "cmp r4,
        // r1" at both.
#if CONFIG_QIDI_BOX_FIXES
        // FW-15: the flag was cleared after
        // the select, wiping one the timer raised during it, and that pass
        // was lost.  It is cleared first, so such a flag stands and the wake
        // runs the task again.  A reader with no pass asked for is skipped
        // instead of ending the scan, so every reader is served.
        if (!f->flags)
            continue;
        writeb(&f->flags, 0);
        // FW-21: a hardware SPI wait that ran out during the select marks
        // the reader faulty, so the next card command resets it
        uint32_t spi_before = box_faults.spi_fail;
        fm17550_select_tag(f, f->atqa, f->uid, f->sak);
        if (box_faults.spi_fail != spi_before)
            f->reader_fault = 1;
#else
#line 1096
        if (!f->flags)
            return;
        fm17550_select_tag(f, f->atqa, f->uid, f->sak);
        // The clear is a writeb(): its compiler barrier is what makes the
        // image reload oid_count and oids after every select.  The back edge
        // after the strb at 0x0800897c (b.n at 0x08008980) goes to
        // 0x080085f2, where both are loaded again (ldr r3,[r6] / ldrb
        // r1,[r7]).  With a plain store gcc sees that fm17550_select_tag()
        // writes neither and keeps both in registers across the call.  The
        // barrier emits no instruction, so the strb itself is the same either
        // way.
        writeb(&f->flags, 0);
#endif
#line 1108
    }
}
DECL_TASK(fm17550_task);

// fm17550_init_cb @ 0x08009990.  Re-run everything config_fm17550 does to the
// chip - reset pulse, antenna, type A configuration - and acknowledge.
void
command_fm17550_init_cb(uint32_t *args)
{
    uint8_t oid = args[0];
    struct fm17550 *f = oid_lookup(oid, command_config_fm17550);
#if CONFIG_QIDI_BOX_FIXES
    uint32_t spi_before = box_faults.spi_fail;
#endif
#line 1119
    fm17550_hard_reset(f);
    fm17550_antenna_on(f);
    fm17550_config_iso14443a(f);
#if CONFIG_QIDI_BOX_FIXES
    // The chip was just reset and configured, the same
    // sequence fm17550_recover_limited runs before it clears the fault.
    // FW-21: not cleared when a SPI wait ran out during that sequence.
    // FW-31: it is then set, as a reader not
    // marked before stayed unmarked with a partly configured chip.
    if (box_faults.spi_fail == spi_before)
        f->reader_fault = 0;
    else
        f->reader_fault = 1;
    f->recover_time = 0;
#endif
#line 1122
    sendf("fm17550_init_return oid=%c", oid);
}
DECL_COMMAND(command_fm17550_init_cb, "fm17550_init_cb oid=%c");

// fm17550_read_regs_cb @ 0x08009a4c.  Dump registers 0x00..0x1f to the host.
// A diagnostic: the answer is 32 raw register values in register order.
void
command_fm17550_read_regs_cb(uint32_t *args)
{
    uint8_t oid = args[0];
    struct fm17550 *f = oid_lookup(oid, command_config_fm17550);
    fm17550_antenna_on(f);
    fm17550_config_iso14443a(f);
    fm17550_dump_regs(f, f->regs);
    // data_len is set even though the sendf below uses the constant 32; it is
    // the same field the other readers use, so this leaves 32 behind in it.
    f->data_len = FM_REG_DUMP_COUNT;
    sendf("fm17550_read_regs_return oid=%c data=%*s", oid
          , FM_REG_DUMP_COUNT, f->regs);
}
DECL_COMMAND(command_fm17550_read_regs_cb, "fm17550_read_regs_cb oid=%c");

// fm17550_read_fifo_cb @ 0x08009cb0.  FIFO self-test: write 16 bytes of 'b'
// into the FM17550 FIFO and read them straight back out.  If the answer is not
// 16 times 0x62, the SPI link or the chip is broken.
void
command_fm17550_read_fifo_cb(uint32_t *args)
{
    uint8_t oid = args[0];
    struct fm17550 *f = oid_lookup(oid, command_config_fm17550);
    fm17550_antenna_on(f);
    fm17550_config_iso14443a(f);
    f->data_len = FM_SPOOL_BLOCK_LEN;
    memset(f->wbuf, 'b', sizeof(f->wbuf));  // 0x62626262 x 4 in the image
    fm17550_write_fifo(f, FM_SPOOL_BLOCK_LEN, f->wbuf);
    fm17550_read_fifo(f, FM_SPOOL_BLOCK_LEN, f->data);
    sendf("fm17550_read_fifo_return oid=%c data=%*s", oid
          , f->data_len, f->data);
}
DECL_COMMAND(command_fm17550_read_fifo_cb, "fm17550_read_fifo_cb oid=%c");

// fm17550_read_card_cb @ 0x0800b0d0.  The main read: activate whatever tag is
// in the field, authenticate block 4 with the default key A, read it, halt the
// tag, and report the 16 bytes.
#if CONFIG_QIDI_BOX_FIXES
// Defects D1, D2, D5 and N (DEFECTS.md D: the "reader did not
// answer" path at 0x0800b148 sends the stale data buffer; the select-failure
// path at 0x0800b1f4 leaves data_len alone; N).  Fixed: the reader-presence
// test is the stock one, plus reader_fault; every failure answers 16 zero
// bytes with data_len 16; status 1 only when the tag was selected and block
// 4 was authenticated and read; a reader fault triggers the rate-limited
// recovery.  Response format unchanged.  Task context.
void
command_fm17550_read_card_cb(uint32_t *args)
{
    uint8_t oid = args[0], status;
    struct fm17550 *f = oid_lookup(oid, command_config_fm17550);
    uint32_t spi_before = box_faults.spi_fail;  // FW-21
    uint32_t spi_read = spi_before;             // FW-37

    fm17550_antenna_on(f);
    fm17550_config_iso14443a(f);
    fm17550_dump_regs(f, f->regs);
    if ((f->regs[FM_TxControlReg] != 0x83 && f->regs[FM_TxASKReg] != 0x40)
        || f->reader_fault) {
        // A reader whose TxControlReg and
        // TxASKReg both read wrong right after they were written is not
        // answering on SPI; mark it faulty so the rate-limited hard reset
        // below runs.
        if (!f->reader_fault) {
            f->reader_fault = 1;
            box_fault_rfid();
        }
        status = FM_STATUS_NO_READER;
        memset(f->data, 0, sizeof(f->data));
    } else if (fm17550_select_tag(f, f->atqa, f->uid, f->sak) == 0
               && fm17550_read_block(f, f->data) == 0) {
        status = FM_STATUS_OK;
        spi_read = box_faults.spi_fail;     // FW-37: counter before the halt
        fm17550_halt(f);
    } else {
        // A reader fault raised inside the select or the
        // block read is answered as "no reader", not as "no tag"
        status = f->reader_fault ? FM_STATUS_NO_READER : FM_STATUS_NO_TAG;
        memset(f->data, 0, sizeof(f->data));
    }
    // FW-21: data read across a failed SPI transfer is not sent.
    // FW-37: a failure in the halt alone keeps a block already read.
    if (box_faults.spi_fail != spi_before) {
        f->reader_fault = 1;
        if (status != FM_STATUS_OK || spi_read != spi_before) {
            status = FM_STATUS_NO_READER;
            memset(f->data, 0, sizeof(f->data));
        }
    }
    if (f->reader_fault)
        fm17550_recover_limited(f);     // N
    f->status = status;
    f->data_len = FM_SPOOL_BLOCK_LEN;
    sendf("fm17550_read_card_return oid=%c status=%c data=%*s", oid
          , status, FM_SPOOL_BLOCK_LEN, f->data);
}
#else
#line 1166
void
command_fm17550_read_card_cb(uint32_t *args)
{
    uint8_t oid = args[0], status;
    struct fm17550 *f = oid_lookup(oid, command_config_fm17550);

    fm17550_antenna_on(f);
    fm17550_config_iso14443a(f);
    fm17550_dump_regs(f, f->regs);
    // Reader-present check: after the two calls above, TxControlReg must read
    // 0x83 (its 0x80 reset value plus the two RF enables) and TxASKReg 0x40.
    // DEFECT (0x0800b134): the two tests are AND-ed, so the "no reader" answer
    // is only given when *both* registers are wrong.  One wrong register - a
    // half-dead chip, or an antenna that did not come up - is treated as a
    // healthy reader.  The condition wanted is `||`.
    if (f->regs[FM_TxControlReg] != 0x83 && f->regs[FM_TxASKReg] != 0x40) {
        f->status = FM_STATUS_NO_READER;
        f->data_len = FM_SPOOL_BLOCK_LEN;
        // DEFECT: f->data is not cleared on this path, so the 16 bytes sent
        // here are whatever the last successful read left in it.
        sendf("fm17550_read_card_return oid=%c status=%c data=%*s", oid
              , FM_STATUS_NO_READER, FM_SPOOL_BLOCK_LEN, f->data);
        return;
    }

    if (fm17550_select_tag(f, f->atqa, f->uid, f->sak) == 0) {
        // A tag answered and was selected.  Nothing looks at f->sak, so a tag
        // that is not MIFARE Classic is authenticated against anyway; it will
        // not answer the MFAuthent and fm17550_read_block() will bail out
        // silently, leaving status at 1 and f->data untouched.
        f->status = FM_STATUS_OK;
        f->data_len = FM_SPOOL_BLOCK_LEN;
        fm17550_read_block(f, f->data);
        fm17550_halt(f);
        // Re-read rather than reuse the constant: see the CRC overrun note in
        // fm17550_read_block().
        status = f->status;
    } else {
        // No tag, or the cascade failed: report 0 and 16 zero bytes.
        status = FM_STATUS_NO_TAG;
        f->status = FM_STATUS_NO_TAG;
        memset(f->data, 0, sizeof(f->data));
        // DEFECT: f->data_len is not set on this path.  It keeps the value the
        // last command left in it, which is 32 after fm17550_read_regs_cb - so
        // this answer then carries 16 zero bytes followed by 16 bytes of
        // f->status and whatever follows the struct's data field.
    }
    sendf("fm17550_read_card_return oid=%c status=%c data=%*s", oid
          , status, f->data_len, f->data);
}
#endif
#line 1216
DECL_COMMAND(command_fm17550_read_card_cb, "fm17550_read_card_cb oid=%c");

// fm17550_write_card_cb @ 0x0800b228.  Activate a tag, authenticate block 4 and
// write 16 bytes of 'a' into it, then read the block back and halt the tag.
//
// The payload is not a command parameter: the firmware fills f->wbuf with
// 0x61616161 four times.  The image does not show whether that is intended or
// left-over test code; there is no other writer of f->wbuf on this path.
#if CONFIG_QIDI_BOX_FIXES
// Defects C, D5 and D7 (DEFECTS.md C: the authentication flag
// set at 0x0800b228; D: the write reports success without checking it, and
// its "no reader" path sends a fm17550_read_card_return, encoder
// 0x080102d0).  Fixed: no authentication flag; status 1 only after the
// authentication, the 4-bit ACK of the command phase and of the data phase,
// and a read-back equal to f->wbuf; otherwise 0.  "No reader" answers
// fm17550_write_card_return with status 2.  The payload stays the stock
// 16 x 'a'.  Response format unchanged.  Task context.
// As fm17550_read_card_cb, the presence test
// includes reader_fault, a presence failure marks the reader faulty,
// a fault raised during the write answers status 2, and a fault runs
// the rate-limited recovery before the reply.
void
command_fm17550_write_card_cb(uint32_t *args)
{
    uint8_t oid = args[0], status;
    struct fm17550 *f = oid_lookup(oid, command_config_fm17550);
    uint32_t spi_before = box_faults.spi_fail;  // FW-21

    fm17550_antenna_on(f);
    fm17550_config_iso14443a(f);
    fm17550_dump_regs(f, f->regs);
    // FW-28: a SPI wait that ran out up to
    // here ends the command before the card is selected or written
    if ((f->regs[FM_TxControlReg] != 0x83 && f->regs[FM_TxASKReg] != 0x40)
        || f->reader_fault || box_faults.spi_fail != spi_before) {
        if (!f->reader_fault) {
            f->reader_fault = 1;
            box_fault_rfid();
        }
        status = FM_STATUS_NO_READER;
        f->data_len = FM_SPOOL_BLOCK_LEN;
    } else if (fm17550_select_tag(f, f->atqa, f->uid, f->sak) != 0) {
        status = FM_STATUS_NO_TAG;
        memset(f->wbuf, 0, sizeof(f->wbuf));
    } else {
        uint32_t recv_bits;
        uint8_t buf[2], recv[4], key[6];
        status = FM_STATUS_NO_TAG;
        memset(f->wbuf, 'a', sizeof(f->wbuf));
        memcpy(key, mifare_default_key, sizeof(key));
        if (fm17550_auth(f, key, fm17550_auth_uid(f)) == 0) {
            fm17550_set_timeout_ms(f, 1);
            buf[0] = PICC_WRITE;
            buf[1] = FM_SPOOL_BLOCK;
            fm17550_transceive(f, FM_CMD_TRANSCEIVE, buf, 2, recv, sizeof(recv)
                               , &recv_bits);
            if (recv_bits == 4 && (recv[0] & 0x0f) == PICC_ACK) {
                fm17550_set_timeout_ms(f, 5);
                fm17550_transceive(f, FM_CMD_TRANSCEIVE, f->wbuf
                                   , FM_SPOOL_BLOCK_LEN, recv, sizeof(recv)
                                   , &recv_bits);
                if (recv_bits == 4 && (recv[0] & 0x0f) == PICC_ACK
                    && fm17550_read_block(f, f->data) == 0
                    && memcmp(f->data, f->wbuf, FM_SPOOL_BLOCK_LEN) == 0)
                    status = FM_STATUS_OK;
            }
        }
        fm17550_halt(f);
    }
    // FW-21: a failed SPI transfer marks the reader faulty
    if (box_faults.spi_fail != spi_before)
        f->reader_fault = 1;
    if (f->reader_fault) {                // as read_card
        // FW-28: OK is set only after a
        // matching read-back, so a later fault (the halt) does not report a
        // written card as "no reader"
        if (status != FM_STATUS_OK)
            status = FM_STATUS_NO_READER;
        fm17550_recover_limited(f);
    }
    f->status = status;
    sendf("fm17550_write_card_return oid=%c status=%c", oid, status);
}
#else
#line 1224
void
command_fm17550_write_card_cb(uint32_t *args)
{
    uint8_t oid = args[0], status, i;
    struct fm17550 *f = oid_lookup(oid, command_config_fm17550);

    fm17550_antenna_on(f);
    fm17550_config_iso14443a(f);
    fm17550_dump_regs(f, f->regs);
    // Same reader-present check, and the same AND-instead-of-OR defect, at
    // 0x0800b28c.
    if (f->regs[FM_TxControlReg] != 0x83 && f->regs[FM_TxASKReg] != 0x40) {
        f->status = FM_STATUS_NO_READER;
        f->data_len = FM_SPOOL_BLOCK_LEN;
        // The image sends a read_card_return here - not a write_card_return -
        // with status 2 and 16 bytes of f->data.  The host therefore sees a
        // read answer in reply to a write command.
        sendf("fm17550_read_card_return oid=%c status=%c data=%*s", oid
              , FM_STATUS_NO_READER, FM_SPOOL_BLOCK_LEN, f->data);
        return;
    }

    // The no-tag block (0x0800b2f8..0x0800b318) is the fall-through after
    // cbz r0 at 0x0800b2f6 and ends in the tail call b.w sendf at 0x0800b318;
    // the tag path is the branch target 0x0800b31c.  The no-tag clear is a
    // byte loop in the source: written as memset it makes gcc predict that
    // block not taken and place it after the tag path, which the image does
    // not do.  Both forms compile to the four str.w at 0x0800b2fa..0x0800b306.
    // The loop steps a pointer: with f->wbuf[i] the inlined register dump
    // loop above ends in cmp r5, r8, the image has cmp r8, r5 (0x0800b2cc).
    // Both spellings clear the same 16 bytes.
    if (fm17550_select_tag(f, f->atqa, f->uid, f->sak) != 0) {
        status = FM_STATUS_NO_TAG;
        uint8_t *p = f->wbuf;
        for (i = 0; i < sizeof(f->wbuf); i++)
            *p++ = 0;
        f->status = FM_STATUS_NO_TAG;
    } else {
        // These locals are block scoped: the tail call at 0x0800b318 on the
        // no-tag path is only possible when no address-taken local is live
        // there.  Frame: sub sp,#44 at 0x0800b236; key at sp+16 (str [sp,#16]
        // at 0x0800b334, strh [sp,#20] at 0x0800b336), buf at sp+24 (strb
        // [sp,#24] at 0x0800b392).  The image fixes buf between 13 and 20
        // bytes; it does not show the declared size, 16 is
        // FM_SPOOL_BLOCK_LEN.
        uint32_t recv_bits;
        uint8_t buf[FM_SPOOL_BLOCK_LEN], recv[4];
        uint8_t key[6];
        // The 'a' fill stays a memset (four str.w of 0x61616161 at
        // 0x0800b326..0x0800b33e); the call in this block is what keeps it
        // the branch target at 0x0800b31c.
        //
        // DEFECT: status is set to 1 *before* the write is attempted and is
        // never lowered again.  A failed authentication, a missing ACK or a
        // rejected data phase all still report status 1.
        //
        // The status store comes first in the source: the image keeps the
        // constant 1 in r5 (movs r5, #1 at 0x0800b324; strb r5 at 0x0800b33a,
        // 0x0800b38a; mov r1, r5 at 0x0800b386) and stores it before the last
        // 'a' word (0x0800b33a before 0x0800b33e).  Stored after the memcpy,
        // gcc puts the 1 in r4 and stores it after the last 'a' word.
        f->status = FM_STATUS_OK;
        memset(f->wbuf, 'a', sizeof(f->wbuf));
        memcpy(key, mifare_default_key, sizeof(key));
        // A failed authentication jumps straight to the read-back.  Written
        // as "goto", gcc's goto heuristic weighs the write path at about 49%
        // instead of the 33% its call heuristic gives an "if" block; with
        // that weight the image's register choice follows: f->wbuf goes into
        // r4 right after the auth call (add.w r4, r6, #214 at 0x0800b34a)
        // and the addresses of recv and recv_bits are recomputed into r3 in
        // front of each transceive (0x0800b39c..0x0800b3a2 and
        // 0x0800b3ca..0x0800b3d0) instead of being held in r4/r5 across both
        // calls.  The failure path stays the fall-through after cbz r0 at
        // 0x0800b34e.  An "if" block compiles to the same control flow with
        // the other register choice.
        if (fm17550_auth(f, key, f->uid) != 0)
            goto read_back;
        {
            // DEFECT: a global, never cleared.  See write_card_authenticated.
            write_card_authenticated = 1;
            // MIFARE WRITE is a two part exchange: the command and block
            // number first, which the tag answers with a 4 bit ACK (0x0a), and
            // the 16 data bytes second.
            fm17550_set_timeout_ms(f, 1);
            buf[0] = PICC_WRITE;
            buf[1] = FM_SPOOL_BLOCK;
            fm17550_transceive(f, FM_CMD_TRANSCEIVE, buf, 2, recv, &recv_bits);
            if ((recv[0] & 0x0f) == PICC_ACK && recv_bits == 4) {
                // The data phase gets a longer timeout because the tag has to
                // program its EEPROM.
                fm17550_set_timeout_ms(f, 5);
                // DEFECT: the answer to the data phase is not checked at all,
                // so a NAK from the tag is indistinguishable from a good write.
                fm17550_transceive(f, FM_CMD_TRANSCEIVE, f->wbuf
                                   , FM_SPOOL_BLOCK_LEN, recv, &recv_bits);
            }
        }
    read_back:
        // Read the block back.  The result is never looked at, and on this path
        // the authentication is skipped because write_card_authenticated is
        // now 1.
        fm17550_read_block(f, f->data);
        fm17550_halt(f);
        // Same CRC overrun as in fm17550_read_card_cb: this re-read can pick up
        // a CRC byte of the block instead of the 1 stored above.
        status = f->status;
    }
    sendf("fm17550_write_card_return oid=%c status=%c", oid, status);
}
#endif
#line 1333
DECL_COMMAND(command_fm17550_write_card_cb, "fm17550_write_card_cb oid=%c");
