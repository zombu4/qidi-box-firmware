// Code for parsing incoming commands and encoding outgoing messages
//
// Copyright (C) 2016-2024  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <stdarg.h> // va_start
#include <string.h> // memcpy
#include "board/io.h" // readb
#include "board/irq.h" // irq_poll
#include "board/misc.h" // crc16_ccitt
#include "board/pgm.h" // READP
#include "command.h" // output_P
#include "sched.h" // sched_is_shutdown
#include "autoconf.h" // CONFIG_QIDI_BOX_FIXES
#line 15

// Sequence number expected on the next incoming message block (with the
// MESSAGE_DEST bits set); also stamped on outgoing blocks.
static uint8_t next_sequence = MESSAGE_DEST;

// QIDI MODIFICATION: defined in src/qidi/box_autofeed.c (0x200003bc in the
// stock image; take the fixed build's address from nm) and stored in
// command_find_and_dispatch() below; no shared header exists for it.
extern uint32_t mcb_host_last_clock;

// Converts a pointer into a 32 bit value for the argument array: the pointer
// itself when pointers are 32 bits, otherwise the offset from the console
// receive buffer.
static uint32_t
command_encode_ptr(void *p)
{
    if (sizeof(size_t) > sizeof(uint32_t))
        return p - console_receive_buffer();
    return (size_t)p;
}

// Inverse of command_encode_ptr. Converts a buffer argument (as stored by
// command_parsef) back to a pointer. Used by handlers for "%*s" arguments.
void *
command_decode_ptr(uint32_t v)
{
    if (sizeof(size_t) > sizeof(uint32_t))
        return console_receive_buffer() + v;
    return (void*)(size_t)v;
}


/****************************************************************
 * Binary message parsing
 ****************************************************************/

// Writes v to p as a variable length quantity of 7 bit groups, most
// significant first, with the high bit set on all but the last byte. Small
// negative and positive values take one byte. Returns the new end pointer.
// Encode an integer as a variable length quantity (vlq)
static uint8_t *
encode_int(uint8_t *p, uint32_t v)
{
    int32_t sv = v;
    if (sv < (3L<<5)  && sv >= -(1L<<5))  goto f4;
    if (sv < (3L<<12) && sv >= -(1L<<12)) goto f3;
    if (sv < (3L<<19) && sv >= -(1L<<19)) goto f2;
    if (sv < (3L<<26) && sv >= -(1L<<26)) goto f1;
    *p++ = (v>>28) | 0x80;
f1: *p++ = ((v>>21) & 0x7f) | 0x80;
f2: *p++ = ((v>>14) & 0x7f) | 0x80;
f3: *p++ = ((v>>7) & 0x7f) | 0x80;
f4: *p++ = v & 0x7f;
    return p;
}

// Reads one variable length quantity from *pp, sign-extending it, and
// advances *pp past it. Returns the value.
// Parse an integer that was encoded as a "variable length quantity"
static uint32_t
parse_int(uint8_t **pp)
{
    uint8_t *p = *pp, c = *p++;
    uint32_t v = c & 0x7f;
    if ((c & 0x60) == 0x60)
        v |= -0x20;
    while (c & 0x80) {
        c = *p++;
        v = (v<<7) | (c & 0x7f);
    }
    *pp = p;
    return v;
}

// Writes a message id as one byte (below 0x80) or two bytes. Returns the new
// end pointer.
// Write an encoded msgid (optimized 2-byte VLQ encoder)
static uint8_t *
encode_msgid(uint8_t *p, uint_fast16_t encoded_msgid)
{
    if (encoded_msgid >= 0x80)
        *p++ = (encoded_msgid >> 7) | 0x80;
    *p++ = encoded_msgid & 0x7f;
    return p;
}

// Reads a message id (one or two bytes) from *pp and advances *pp. Returns
// the id.
// Parse an encoded msgid (optimized 2-byte parser, return as positive number)
uint_fast16_t
command_parse_msgid(uint8_t **pp)
{
    uint8_t *p = *pp;
    uint_fast16_t encoded_msgid = *p++;
    if (encoded_msgid & 0x80)
        encoded_msgid = ((encoded_msgid & 0x7f) << 7) | (*p++);
    *pp = p;
    return encoded_msgid;
}

// Parses the parameters of one command starting at p, as described by the
// parser cp, into args (buffers store a length and an encoded pointer, so
// use two slots). maxend limits the read. Returns the pointer after the
// command. Shuts down with "Command parser error" on an unknown type or
// when data runs past maxend.
// Parse an incoming command into 'args'
uint8_t *
command_parsef(uint8_t *p, uint8_t *maxend
               , const struct command_parser *cp, uint32_t *args)
{
    uint_fast8_t num_params = READP(cp->num_params);
    const uint8_t *param_types = READP(cp->param_types);
    while (num_params--) {
        if (p > maxend)
            goto error;
        uint_fast8_t t = READP(*param_types);
        param_types++;
        switch (t) {
        case PT_uint32:
        case PT_int32:
        case PT_uint16:
        case PT_int16:
        case PT_byte:
            *args++ = parse_int(&p);
            break;
        case PT_buffer: {
            uint_fast8_t len = *p++;
            if (p + len > maxend)
                goto error;
            *args++ = len;
            *args++ = command_encode_ptr(p);
            p += len;
            break;
        }
        default:
            goto error;
        }
    }
    return p;
error:
    shutdown("Command parser error");
}

// Encodes a message into buf after the block header, following the encoder
// ce and the variadic arguments. Strings and buffers are truncated to fit
// max_size. Returns the total block length including the trailer. For the
// ack/nak encoder (max_size not above MESSAGE_MIN) it returns max_size
// without encoding. Shuts down with "Message encode error" on a bad type or
// overrun.
// Encode a message
static uint_fast8_t
command_encodef(uint8_t *buf, const struct command_encoder *ce, va_list args)
{
    uint_fast8_t max_size = READP(ce->max_size);
    if (max_size <= MESSAGE_MIN)
        // Ack/Nak message
        return max_size;
    uint8_t *p = &buf[MESSAGE_HEADER_SIZE];
    uint8_t *maxend = &p[max_size - MESSAGE_MIN];
    uint_fast8_t num_params = READP(ce->num_params);
    const uint8_t *param_types = READP(ce->param_types);
    p = encode_msgid(p, READP(ce->encoded_msgid));
    while (num_params--) {
        if (p > maxend)
            goto error;
        uint_fast8_t t = READP(*param_types);
        param_types++;
        uint32_t v;
        switch (t) {
        case PT_uint32:
        case PT_int32:
        case PT_uint16:
        case PT_int16:
        case PT_byte:
            if (sizeof(v) > sizeof(int) && t >= PT_uint16)
                if (t == PT_int16)
                    v = (int32_t)va_arg(args, int);
                else
                    v = va_arg(args, unsigned int);
            else
                v = va_arg(args, uint32_t);
            p = encode_int(p, v);
            break;
        case PT_string: {
#if CONFIG_QIDI_BOX_FIXES
            // FW-9: with p == maxend there is
            // no room for the length byte and the block ran one byte past
            // max_size; that is now "Message encode error".  The build's
            // encoders (scripts/buildcommands.py) cannot get here: a string
            // or buffer counts 64 in max_size, so such a message has
            // max_size == MESSAGE_MAX and maxend == buf+61, each has its one
            // string or buffer as the last parameter, and the parameters
            // before it take at most 5 bytes after the 2 byte header and the
            // 2 byte message id, so p is at most buf+9 here.
            if (p >= maxend)
                goto error;
#endif
#line 199
            uint8_t *s = va_arg(args, uint8_t*), *lenp = p++;
            while (*s && p<maxend)
                *p++ = *s++;
            *lenp = p-lenp-1;
            break;
        }
        case PT_progmem_buffer:
        case PT_buffer: {
            v = va_arg(args, int);
#if CONFIG_QIDI_BOX_FIXES
            // FW-9: the length byte was not
            // counted, so every cut buffer ran one byte past max_size.  The
            // data starts at p+1 and may take maxend-p-1 bytes.  The error
            // path is not reached, for the reason given at PT_string above.
            if (p >= maxend)
                goto error;
            if (v > maxend-p-1)     // the length byte takes one
                v = maxend-p-1;
#else
#line 208
            if (v > maxend-p)
                v = maxend-p;
#endif
#line 210
            *p++ = v;
            uint8_t *s = va_arg(args, uint8_t*);
            if (t == PT_progmem_buffer)
                memcpy_P(p, s, v);
            else
                memcpy(p, s, v);
            p += v;
            break;
        }
        default:
            goto error;
        }
    }
    return p - buf + MESSAGE_TRAILER_SIZE;
error:
    shutdown("Message encode error");
}

// Fills in the block length, sequence number, CRC and sync byte of a block
// of msglen bytes in buf.
// Add header and trailer bytes to a message block
static void
command_add_frame(uint8_t *buf, uint_fast8_t msglen)
{
    buf[MESSAGE_POS_LEN] = msglen;
    buf[MESSAGE_POS_SEQ] = next_sequence;
    uint16_t crc = crc16_ccitt(buf, msglen - MESSAGE_TRAILER_SIZE);
    buf[msglen - MESSAGE_TRAILER_CRC + 0] = crc >> 8;
    buf[msglen - MESSAGE_TRAILER_CRC + 1] = crc;
    buf[msglen - MESSAGE_TRAILER_SYNC] = MESSAGE_SYNC;
}

// Encodes a message into buf and frames it. Returns the block length.
// Encode a message and then add a message block frame around it
uint_fast8_t
command_encode_and_frame(uint8_t *buf, const struct command_encoder *ce
                         , va_list args)
{
    uint_fast8_t msglen = command_encodef(buf, ce, args);
    command_add_frame(buf, msglen);
    return msglen;
}

// Set while command_sendf runs, so a nested call from an interrupt handler is
// dropped.
static uint8_t in_sendf;

// Encodes the message described by ce and the variadic arguments and
// transmits it through the console. Used by sendf() and output(). A call
// made from an interrupt while another is running is dropped.
// Encode and transmit a "response" message
void
command_sendf(const struct command_encoder *ce, ...)
{
    if (readb(&in_sendf))
        // This sendf call was made from an irq handler while the main
        // code was already in sendf - just drop this sendf request.
        return;
    writeb(&in_sendf, 1);

    va_list args;
    va_start(args, ce);
    console_sendf(ce, args);
    va_end(args);

    writeb(&in_sendf, 0);
}

// Shutdown handler. Clears the in_sendf guard so messages can be sent after
// a shutdown.
void
sendf_shutdown(void)
{
    writeb(&in_sendf, 0);
}
DECL_SHUTDOWN(sendf_shutdown);


/****************************************************************
 * Command routing
 ****************************************************************/

// Returns the parser entry for command id cmdid. Shuts down with "Invalid
// command" if the id is zero or beyond the table.
// Find the command handler associated with a command
static const struct command_parser *
command_lookup_parser(uint_fast16_t cmdid)
{
    if (!cmdid || cmdid >= READP(command_index_size))
        shutdown("Invalid command");
    return &command_index[cmdid];
}

// The ack/nak message: an empty block of the minimum size.
// Empty message (for ack/nak transmission)
const struct command_encoder encode_acknak PROGMEM = {
    .max_size = MESSAGE_MIN,
};

// Flag bits of the framing state in command_find_block. CF_NEED_SYNC: bytes
// are being discarded until a sync byte is found. CF_NEED_VALID: a nak was
// already sent and no valid block has arrived since.
enum { CF_NEED_SYNC=1<<0, CF_NEED_VALID=1<<1 };

// Looks for a complete message block at the start of buf (buf_len bytes).
// Returns 1 if a valid, in-sequence block is there (pop_count is its length); 0
// if more data is needed (pop_count 0); -1 if bytes must be dropped (pop_count
// says how many) - because of a bad block, discarded data up to the next sync
// byte, or a block with the wrong sequence number. A framing or CRC error is
// naked once until a valid block is seen; a valid block with the wrong sequence
// is naked every time. A valid block advances the sequence.
// Find the next complete message block
int_fast8_t
command_find_block(uint8_t *buf, uint_fast8_t buf_len, uint_fast8_t *pop_count)
{
    static uint8_t sync_state;
    if (buf_len && sync_state & CF_NEED_SYNC)
        goto need_sync;
    if (buf_len < MESSAGE_MIN)
        goto need_more_data;
    uint_fast8_t msglen = buf[MESSAGE_POS_LEN];
    if (msglen < MESSAGE_MIN || msglen > MESSAGE_MAX)
        goto error;
    uint_fast8_t msgseq = buf[MESSAGE_POS_SEQ];
    if ((msgseq & ~MESSAGE_SEQ_MASK) != MESSAGE_DEST)
        goto error;
    if (buf_len < msglen)
        goto need_more_data;
    if (buf[msglen-MESSAGE_TRAILER_SYNC] != MESSAGE_SYNC)
        goto error;
    uint16_t msgcrc = ((buf[msglen-MESSAGE_TRAILER_CRC] << 8)
                       | buf[msglen-MESSAGE_TRAILER_CRC+1]);
    uint16_t crc = crc16_ccitt(buf, msglen-MESSAGE_TRAILER_SIZE);
    if (crc != msgcrc)
        goto error;
    sync_state &= ~CF_NEED_VALID;
    *pop_count = msglen;
    // Check sequence number
    if (msgseq != next_sequence) {
        // Lost message - discard messages until it is retransmitted
        goto nak;
    }
    next_sequence = ((msgseq + 1) & MESSAGE_SEQ_MASK) | MESSAGE_DEST;
    return 1;

need_more_data:
    *pop_count = 0;
    return 0;
error:
    if (buf[0] == MESSAGE_SYNC) {
        // Ignore (do not nak) leading SYNC bytes
        *pop_count = 1;
        return -1;
    }
    sync_state |= CF_NEED_SYNC;
need_sync: ;
    // Discard bytes until next SYNC found
    uint8_t *next_sync = memchr(buf, MESSAGE_SYNC, buf_len);
    if (next_sync) {
        sync_state &= ~CF_NEED_SYNC;
        *pop_count = next_sync - buf + 1;
    } else {
        *pop_count = buf_len;
    }
    if (sync_state & CF_NEED_VALID)
        return -1;
    sync_state |= CF_NEED_VALID;
nak:
    command_sendf(&encode_acknak);
    return -1;
}

// Runs every command of a validated block: reads each command id, looks up
// and parses it, and calls its handler with the parsed arguments. After a
// shutdown, commands without HF_IN_SHUTDOWN are not run and the shutdown is
// reported instead. Interrupts are polled before each handler.
// Dispatch all the commands found in a message block
void
command_dispatch(uint8_t *buf, uint_fast8_t msglen)
{
    uint8_t *p = &buf[MESSAGE_HEADER_SIZE];
    uint8_t *msgend = &buf[msglen-MESSAGE_TRAILER_SIZE];
    while (p < msgend) {
        uint_fast16_t cmdid = command_parse_msgid(&p);
        const struct command_parser *cp = command_lookup_parser(cmdid);
        uint32_t args[READP(cp->num_args)];
        p = command_parsef(p, msgend, cp, args);
        if (sched_is_shutdown() && !(READP(cp->flags) & HF_IN_SHUTDOWN)) {
            sched_report_shutdown();
            continue;
        }
        irq_poll();
        void (*func)(uint32_t*) = READP(cp->func);
        func(args);
    }
}

// Sends an ack block to the host.
// Send an ack message to the host (notifying that it can send more data)
void
command_send_ack(void)
{
    command_sendf(&encode_acknak);
}

// Calls command_find_block on buf. For a valid block, dispatches its
// commands, sends an ack and stores the current time in mcb_host_last_clock.
// Returns the command_find_block result, with pop_count set by it.
// Find a message block and then dispatch all the commands in it
int_fast8_t
command_find_and_dispatch(uint8_t *buf, uint_fast8_t buf_len
                          , uint_fast8_t *pop_count)
{
    int_fast8_t ret = command_find_block(buf, buf_len, pop_count);
    if (ret > 0) {
        command_dispatch(buf, *pop_count);
        command_send_ack();
        // QIDI MODIFICATION: host-liveness timestamp, read from the cycle
        // counter right after the ack of a good, in-sequence block has been
        // queued.  In the image this function is inlined into
        // usb_bulk_out_task (unit 0x0800f340) and the store is at 0x0800f63e,
        // following the command_sendf call of the ack at 0x0800f634.
        //
        // Why here and not in usb_bulk_out_task: written here, the unit
        // builds to the image's 306 instructions with every one equal after
        // normalisation (tools/compare_code.py --only 0x0800f340).  Written
        // in usb_bulk_out_task after this call returns, 264 of 306 agree:
        // pop_count after memchr() stays in r2 where the image computes it
        // in r3, stores it at once and reloads it (0x0800f408, 0x0800f40a,
        // 0x0800f418), and "movs r0, #4; bl sched_shutdown" moves ahead of
        // the USB OTG block, where the image has it last (0x0800f678).
        //
        // The only reader is the MCB state machine in src/qidi/box_autofeed.c
        // (0x0800b756), which treats a stamp older than 5 s as host silence.
#if CONFIG_QIDI_BOX_FIXES
        // Bit 0 forced to 1, so the stamp is never
        // 0, which box_autofeed.c reads as "no host block yet" (a stamp of
        // exactly 0 switched the host-silence check off until the next
        // block).  One tick of resolution is lost, far below the 5 s limit.
        mcb_host_last_clock = timer_read_time() | 1;
#else
#line 444
        mcb_host_last_clock = timer_read_time();
#endif
#line 445
    }
    return ret;
}
