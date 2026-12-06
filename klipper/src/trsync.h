#ifndef __TRSYNC_H
#define __TRSYNC_H

#include <stdint.h> // uint16_t

// Callback type invoked when a trsync fires. tss is the registered slot and
// reason is the trigger reason code.
struct trsync_signal;
typedef void (*trsync_callback_t)(struct trsync_signal *tss, uint8_t reason);

// A registration slot for a trigger callback: next links the slot into the
// trsync's list, func is the callback (NULL when not registered).
struct trsync_signal {
    struct trsync_signal *next;
    trsync_callback_t func;
};

// Look up the trsync registered under oid by config_trsync.
struct trsync *trsync_oid_lookup(uint8_t oid);
// Fire the trigger (caller must have interrupts disabled).
void trsync_do_trigger(struct trsync *ts, uint8_t reason);
// Register a callback slot on a trsync.
void trsync_add_signal(struct trsync *ts, struct trsync_signal *tss
                       , trsync_callback_t func);

#endif // trsync.h
