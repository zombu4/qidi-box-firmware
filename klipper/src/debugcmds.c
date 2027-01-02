// Debugging commands.
//
// Copyright (C) 2016-2021  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "board/io.h" // readl
#include "board/irq.h" // irq_save
#include "command.h" // DECL_COMMAND

// Handler for "debug_read order=%c addr=%u". Reads memory at the given
// address with interrupts saved: order 1 reads 16 bits, order 2 reads 32
// bits, any other value reads 8 bits. Response: "debug_result" with the
// value. Allowed while in shutdown (HF_IN_SHUTDOWN).
void
command_debug_read(uint32_t *args)
{
    uint8_t order = args[0];
    void *ptr = command_decode_ptr(args[1]);
    uint32_t v;
    irqstatus_t flag = irq_save();
    switch (order) {
    default: case 0: v = readb(ptr); break;
    case 1:          v = readw(ptr); break;
    case 2:          v = readl(ptr); break;
    }
    irq_restore(flag);
    sendf("debug_result val=%u", v);
}
DECL_COMMAND_FLAGS(command_debug_read, HF_IN_SHUTDOWN,
                   "debug_read order=%c addr=%u");

// Handler for "debug_write order=%c addr=%u val=%u". Writes val to the
// given address with interrupts saved, using the same order encoding as
// debug_read (1: 16 bits, 2: 32 bits, otherwise 8 bits). No response.
// Allowed while in shutdown.
void
command_debug_write(uint32_t *args)
{
    uint8_t order = args[0];
    void *ptr = command_decode_ptr(args[1]);
    uint32_t v = args[2];
    irqstatus_t flag = irq_save();
    switch (order) {
    default: case 0: writeb(ptr, v); break;
    case 1:          writew(ptr, v); break;
    case 2:          writel(ptr, v); break;
    }
    irq_restore(flag);
}
DECL_COMMAND_FLAGS(command_debug_write, HF_IN_SHUTDOWN,
                   "debug_write order=%c addr=%u val=%u");

// Handler for "debug_ping data=%*s". Response: "pong" echoing the data.
// Allowed while in shutdown.
void
command_debug_ping(uint32_t *args)
{
    uint8_t len = args[0];
    char *data = command_decode_ptr(args[1]);
    sendf("pong data=%*s", len, data);
}
DECL_COMMAND_FLAGS(command_debug_ping, HF_IN_SHUTDOWN, "debug_ping data=%*s");

// Handler for "debug_nop". Does nothing; used as a command that has no
// effect. Allowed while in shutdown.
void
command_debug_nop(uint32_t *args)
{
}
DECL_COMMAND_FLAGS(command_debug_nop, HF_IN_SHUTDOWN, "debug_nop");
