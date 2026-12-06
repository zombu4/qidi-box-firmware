// Basic infrastructure commands.
//
// Copyright (C) 2016-2020  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <string.h> // memset
#include "basecmd.h" // oid_lookup
#include "board/irq.h" // irq_save
#include "board/misc.h" // alloc_maxsize
#include "board/pgm.h" // READP
#include "command.h" // DECL_COMMAND
#include "sched.h" // sched_clear_shutdown
#include "autoconf.h" // CONFIG_QIDI_BOX_FIXES
#if CONFIG_QIDI_BOX_FIXES
#include "qidi/box_fixes.h" // box_faults, struct move_pool
#endif
#line 14


/****************************************************************
 * Low level allocation
 ****************************************************************/

// End of the memory handed out so far by alloc_chunk; the next chunk starts
// here.
static void *alloc_end;

// Init function: sets alloc_end to the start of dynamic memory, aligned to
// a pointer. Runs at startup and from config_reset.
void
alloc_init(void)
{
    alloc_end = (void*)ALIGN((size_t)dynmem_start(), __alignof__(void*));
}
DECL_INIT(alloc_init);

// Hands out size bytes of zeroed dynamic memory, aligned to a pointer. The
// memory is never freed (except by config_reset). Shuts down with
// "alloc_chunk failed" when dynamic memory is exhausted.
// Allocate an area of memory
void *
alloc_chunk(size_t size)
{
#if CONFIG_QIDI_BOX_FIXES
    // Critique #5: dynamic memory ends BOX_STACK_GUARD bytes below the
    // stack, so a stack that overflows reaches the painted guard band
    // (reported by box_fix_report.c) before it can overwrite a move entry.
    if (alloc_end + size > dynmem_end() - BOX_STACK_GUARD)
#else
#line 40
    if (alloc_end + size > dynmem_end())
#endif
#line 41
        shutdown("alloc_chunk failed");
    void *data = alloc_end;
    alloc_end += ALIGN(size, __alignof__(void*));
    memset(data, 0, size);
    return data;
}

// Allocates an array of items of size bytes each, as many as fit in the
// remaining dynamic memory up to count. Stores the number allocated in
// *avail and returns the memory. Shuts down with "alloc_chunks failed" if not
// even one fits.
// Allocate an array of chunks
static void *
alloc_chunks(size_t size, size_t count, uint16_t *avail)
{
    size_t can_alloc = 0;
#if CONFIG_QIDI_BOX_FIXES
    // Critique #5: the host move pool, the only caller, stops
    // BOX_STACK_GUARD bytes below the stack (see alloc_chunk).
    void *p = alloc_end, *end = dynmem_end() - BOX_STACK_GUARD;
#else
#line 57
    void *p = alloc_end, *end = dynmem_end();
#endif
#line 58
    while (can_alloc < count && p + size <= end)
        can_alloc++, p += size;
    if (!can_alloc)
        shutdown("alloc_chunks failed");
    void *data = alloc_chunk(p - alloc_end);
    *avail = can_alloc;
    return data;
}


/****************************************************************
 * Move queue
 ****************************************************************/

// Free list of unused move entries.
static struct move_node *move_free_list;
// Start of the array of move entries, and the number and size of entries.
static void *move_list;
static uint16_t move_count;
static uint8_t move_item_size;
#if CONFIG_QIDI_BOX_FIXES

// v3-1 and critique #2 (audits E1, A4, A5): the auto-feed's move entries
// live in pools of their own, one per MCB object, and are never on
// move_free_list.  move_pool_reserve creates a pool's descriptor at
// configuration time; move_finalize allocates the entries of every pool,
// one pool after the other, ahead of the host pool; move_reset rebuilds
// every pool's free list; move_free returns an entry whose address lies
// in a pool to that pool.  The host pool is then exactly the move_count
// entries get_config reports, and nothing but host commands takes from
// it; a feed takes only from its own pool, so neither side can empty the
// other's.
struct move_pool {
    struct move_pool *next;           // next pool, in reserve order
    struct move_node *free_list;      // free entries of this pool
    void *base;                       // first entry (move_finalize)
    uint32_t bytes;                   // count * move_item_size
    uint16_t count, free;             // entries in the pool, entries free
};
static struct move_pool *move_pools;
// Address range covering every pool: [feed_lo, feed_lo + feed_span).  The
// pools are allocated back to back, so an address in the range is an
// entry of exactly one pool.  feed_span is 0 without pools (Box1).
static uintptr_t feed_lo, feed_span;

// Push mf onto the free list of the pool whose address range holds it.
// Caller has interrupts disabled (the move_free contract).
static void
move_pool_return(struct move_node *mf)
{
    struct move_pool *p;
    for (p = move_pools; p; p = p->next) {
        if ((uintptr_t)mf - (uintptr_t)p->base < p->bytes) {
            mf->next = p->free_list;
            p->free_list = mf;
            p->free++;
            return;
        }
    }
}
#endif
#line 78

// Returns non-zero once finalize_config has made the move entries (that is,
// when move_count is non-zero).
// Is the config and move queue finalized?
#if CONFIG_QIDI_BOX_FIXES
// A (fixed build): not static, so box_fix_report.c can wait for finalize.
int
#else
#line 82
static int
#endif
#line 83
is_finalized(void)
{
    return !!move_count;
}

// Returns the entry m to the free list. Caller must disable irqs.
// Free previously allocated storage from move_alloc(). Caller must
// disable irqs.
void
move_free(void *m)
{
    struct move_node *mf = m;
#if CONFIG_QIDI_BOX_FIXES
    // v3-1: an entry of an auto-feed pool goes back to its own pool.  One
    // unsigned compare rejects every host entry: an address below feed_lo
    // wraps to a large value.  Critique #7: computed on uintptr_t, not as a
    // difference of pointers into different objects.
    if ((uintptr_t)m - feed_lo < feed_span) {
        move_pool_return(mf);
        return;
    }
#endif
#line 95
    mf->next = move_free_list;
    move_free_list = mf;
#if CONFIG_QIDI_BOX_FIXES
    // A: count the entry back into the host pool's free total
    // (moves_free); feed entries returned above are not counted.
    box_move_returned();
#endif
#line 97
}

// Takes one move entry from the free list. Stock: returns NULL when the list
// is empty (see the notes below for what happens then). Fixed build: waits up
// to MOVE_WAIT_US for an entry, then shuts down with "Move queue overflow"; it
// never returns NULL (design v4 section 3, G3-4).
#line 101
// Allocate runtime storage
//
// QIDI MODIFICATION, recovered from the Box image at 0x080095e4.  Upstream
// calls shutdown("Move queue overflow") here, which reports the condition to
// the host and puts the MCU into its shutdown state.  This firmware instead
// emits an output() message and returns NULL, and the generated code reaches
// the function epilogue without executing irq_restore().  The image:
//
//   080095e6  mrs  r2, PRIMASK        ; irq_save
//   080095ea  cpsid i
//   080095ee  ldr  r4, [r3, #0]       ; mf = move_free_list
//   080095f0  cbz  r4, 0x80095fe      ; if (!mf) goto overflow
//   080095f6  msr  PRIMASK, r2        ; irq_restore - the only restore
//   080095fa  mov  r0, r4
//   080095fc  pop  {r4, pc}
//   080095fe  ldr  r0, [pc, #12]      ; the "Move queue overflow" output
//                                     ;   encoder struct, 0x080102b0
//   08009600  bl   0x80083a4          ; command_sendf
//   08009604  b.n  0x80095fa          ; <-- past the irq_restore
//
// That "Move queue overflow" is an output() and not a shutdown() is also
// visible in the firmware's own protocol dictionary, which lists it under
// "output" with id -27 rather than among the 47 static_string_id shutdown
// strings.
//
// DEFECT (0x08009604): the overflow path leaves PRIMASK set, so every
// interrupt stays masked from that point on.  The USB OTG_FS interrupt never
// fires again, so the Box stops answering the host and the overflow message
// it just queued is never transmitted - command_sendf only fills the transmit
// buffer.  The watchdog does not recover the Box either: PRIMASK does not stop
// thread execution, so run_tasks keeps kicking IWDG (KR = 0xAAAA at
// 0x0800880e).  From the host's side the micro-controller simply goes silent
// with no reason reported.
//
// The early return below is what the compiler was given; a goto to a label
// placed after irq_restore() produces the same instructions.  Which of the two
// QIDI wrote the image cannot show, and it does not matter: the emitted code is
// identical.
#if CONFIG_QIDI_BOX_FIXES
// Defect A (DEFECTS.md A; move_alloc at image 0x080095e4, its
// inlined copy in command_queue_pwm_out at 0x0800d4ec, overflow output at
// 0x080095fe / 0x0800d576): stock returns NULL from inside irq_save() and
// never restores PRIMASK, so the Box stops serving interrupts for good.
// Fixed: every path restores the interrupt state; a host move that finds
// no free entry waits up to MOVE_WAIT_US with interrupts enabled for the
// step timers to free one, and if none comes the MCU shuts down with
// "Move queue overflow" (a reported shutdown instead of a deaf Box).
// v3-1: the auto-feed allocates from its own pool (move_pool_alloc, never
// waits), so move_alloc serves host commands only.  Context: move_alloc
// runs in task context (commands); move_pool_alloc also in timer context;
// both save and restore interrupts.
#define MOVE_WAIT_US 20000

// v3-1: create a feed pool of count entries.  Configuration time only;
// the entries are allocated by move_finalize, ahead of the host pool.
struct move_pool *
move_pool_reserve(uint16_t count)
{
    if (is_finalized())
        shutdown("Move reserve after finalize");
    struct move_pool *p = alloc_chunk(sizeof(*p));
    p->count = count;
    struct move_pool **pp = &move_pools;
    while (*pp)
        pp = &(*pp)->next;
    *pp = p;
    return p;
}

// v3-1: one entry of pool p, or NULL when the pool is empty.  Never
// touches move_free_list and never waits.  Timer or task context.
void *
move_pool_alloc(struct move_pool *p)
{
    irqstatus_t flag = irq_save();
    struct move_node *mf = p->free_list;
    if (mf) {
        p->free_list = mf->next;
        p->free--;
    }
    irq_restore(flag);
    return mf;
}

// Critique #2: 1 when every entry of pool p is free, the condition a feed
// waits for before it starts.  Before finalize free is 0, so a pool is
// never full then.  One aligned 16-bit load of each field, written only
// with interrupts off.
int
move_pool_full(struct move_pool *p)
{
    return p->free == p->count;
}

// Critique #9: entries of all feed pools that are not free right now.
// With every feed idle and every feed stepper at rest this is 0; any
// other value then is an entry that did not come back (reported as
// fmiss= by box_fix_report.c).  Task context.
uint32_t
move_pool_in_use(void)
{
    uint32_t n = 0;
    irqstatus_t flag = irq_save();
    struct move_pool *p;
    for (p = move_pools; p; p = p->next)
        n += p->count - p->free;
    irq_restore(flag);
    return n;
}

// Host-path allocation.  With no free entry it gives the step timers up to
// MOVE_WAIT_US, with interrupts enabled, to return one; a host move that
// still finds none would be lost, so that ends in a shutdown.
//
// v3-2 (audit D P1-1): interrupts are enabled for the whole spin, not for
// one instruction between "msr PRIMASK" and "cpsid i" (ARMv7-M makes a
// lowered priority visible only after an ISB or an exception boundary, so
// that window may never let SysTick in).  The spin reads move_free_list
// as one aligned 32-bit load with interrupts on and pops an entry only
// after irq_save, on a fresh read.  The wait runs only in thread mode
// (IPSR 0) with interrupts enabled by the caller: in a handler, or with
// interrupts masked, nothing can free an entry while this code runs.
void *
move_alloc(void)
{
    irqstatus_t flag = irq_save();
    struct move_node *mf = move_free_list;
    if (unlikely(!mf)) {
        box_faults.moves_wait++;
        uint32_t ipsr;
        asm volatile("mrs %0, ipsr" : "=r"(ipsr));
        if (!flag && !ipsr) {
            uint32_t end = timer_read_time() + timer_from_us(MOVE_WAIT_US);
            for (;;) {
                irq_restore(flag);        // interrupts on for the whole spin
                while (!*(struct move_node * volatile *)&move_free_list
                       && timer_is_before(timer_read_time(), end))
                    ;
                flag = irq_save();
                mf = move_free_list;      // re-read with interrupts off
                if (mf || !timer_is_before(timer_read_time(), end))
                    break;
            }
        }
        if (!mf)
            shutdown("Move queue overflow");
    }
    move_free_list = mf->next;
    box_move_taken();
    irq_restore(flag);
    return mf;
}
#else
#line 139
void *
move_alloc(void)
{
    irqstatus_t flag = irq_save();
    struct move_node *mf = move_free_list;
    if (!mf) {
        output("Move queue overflow");
        return NULL;
    }
    move_free_list = mf->next;
    irq_restore(flag);
    return mf;
}
#endif
#line 152

// Returns non-zero if the queue has no entries.
// Check if a move_queue is empty
int
move_queue_empty(struct move_queue_head *mh)
{
    return mh->first == NULL;
}

// Returns the first entry of the queue.
// Return first node in a move queue
struct move_node *
move_queue_first(struct move_queue_head *mh)
{
    return mh->first;
}

// Appends node m to the queue. Returns 1 if the queue was empty before
// (m is now the first entry), otherwise 0.
// Add move to queue
int
move_queue_push(struct move_node *m, struct move_queue_head *mh)
{
    m->next = NULL;
    if (mh->first) {
        mh->last->next = m;
        mh->last = m;
        return 0;
    }
    mh->first = mh->last = m;
    return 1;
}

// Removes and returns the first entry of the queue.
// Remove first item from queue (caller must ensure queue not empty)
struct move_node *
move_queue_pop(struct move_queue_head *mh)
{
    struct move_node *mn = mh->first;
    mh->first = mn->next;
    return mn;
}

// Empties the queue by dropping all its entries (they are not returned to
// the free list).
// Completely clear move queue (used in shutdown handlers)
void
move_queue_clear(struct move_queue_head *mh)
{
    mh->first = NULL;
}

// Prepares the queue head mh and records that its entries need size bytes.
// The largest size requested sets the size of every move entry. Shuts down
// with "Invalid move request size" if size is above 255 or the entries were
// already created by finalize_config.
// Initialize a move_queue with nodes of the give size
void
move_queue_setup(struct move_queue_head *mh, int size)
{
    mh->first = mh->last = NULL;

    if (size > UINT8_MAX || is_finalized())
        shutdown("Invalid move request size");
    if (size > move_item_size)
        move_item_size = size;
}

// Rebuilds the free list so that every entry in the move array is free.
// Does nothing before finalize_config. Also runs as a shutdown handler.
void
move_reset(void)
{
    if (!move_count)
        return;
    // Add everything in move_list to the free list.
    uint32_t i;
    for (i=0; i<move_count-1; i++) {
        struct move_node *mf = move_list + i*move_item_size;
        mf->next = move_list + (i + 1)*move_item_size;
    }
    struct move_node *mf = move_list + (move_count - 1)*move_item_size;
    mf->next = NULL;
    move_free_list = move_list;
#if CONFIG_QIDI_BOX_FIXES
    // v3-1: every feed pool's free list is rebuilt from its own entries
    // too, so after a shutdown each pool is full again whatever its
    // entries were doing.
    struct move_pool *p;
    for (p = move_pools; p; p = p->next) {
        p->free_list = NULL;
        uint32_t off = p->bytes;
        while (off) {
            off -= move_item_size;
            struct move_node *fn = p->base + off;
            fn->next = p->free_list;
            p->free_list = fn;
        }
        p->free = p->count;
    }
    // A: every host entry is free again.  Critique #6: the low-water mark
    // is not reset here (move_finalize sets it once), so the peak host use
    // of the session survives a shutdown.
    box_faults.moves_free = move_count;
#endif
#line 236
}
DECL_SHUTDOWN(move_reset);

// Creates the array of move entries from remaining dynamic memory, sized
// by the largest request made through move_queue_setup, and puts them all on
// the free list. Shuts down with "Already finalized" if it was done before.
static void
move_finalize(void)
{
    if (is_finalized())
        shutdown("Already finalized");
    struct move_queue_head dummy;
    move_queue_setup(&dummy, sizeof(*move_free_list));
    // QIDI MODIFICATION, recovered from the Box image at 0x080096ba
    // ("cmp.w r2, #8192", inside command_finalize_config at 0x08009690, where
    // move_finalize() and alloc_chunks() are inlined).  Upstream:
    //
    //     move_list = alloc_chunks(move_item_size, 1024, &move_count);
    //
    // The firmware's loop counts r2 up to 8192 (0x080096b8..0x080096be) while
    // "add r3, r1; cmp r3, r4; bhi 0x080096da" stops it when the next chunk
    // would pass the end limit loaded from the literal at 0x080096f8
    // (0x2000fe00).  The count is stored as a 16-bit value (strh at
    // 0x080096ca), which 8192 fits.
    //
    // Consequence: the move queue may hold up to 8192 entries instead of
    // 1024.  With the 16-byte struct stepper_move of the upstream layout that
    // would be 128 KiB, more than the 64 KiB of SRAM, so the cap is not
    // reachable on this part: the loop ends at the memory limit, and the
    // queue takes all dynamic memory left at finalize time (everything
    // between alloc_end and 0x2000fe00) instead of the 16 KiB upstream stops
    // at.  The firmware's own "Move queue overflow" condition in move_alloc()
    // is correspondingly harder to reach.  The allocation is correspondingly
    // larger out of the 64 KiB.
#if CONFIG_QIDI_BOX_FIXES
    // v3-1: the feed pools first, exactly the reserved entries each, back
    // to back; a config that leaves no room for them fails in alloc_chunk
    // ("alloc_chunk failed") before finalize completes.  The host pool then
    // takes what is left, as stock, up to BOX_STACK_GUARD bytes below the
    // stack (critique #5).
    uintptr_t lo = (uintptr_t)alloc_end;
    struct move_pool *p;
    for (p = move_pools; p; p = p->next) {
        p->bytes = (uint32_t)p->count * move_item_size;
        p->base = p->bytes ? alloc_chunk(p->bytes) : NULL;
    }
    feed_lo = lo;
    feed_span = (uintptr_t)alloc_end - lo;
#endif
#line 270
    move_list = alloc_chunks(move_item_size, 8192, &move_count);
#if CONFIG_QIDI_BOX_FIXES
    // Critique #6: the host pool's low-water mark starts from its full
    // size once, here; move_reset keeps it across shutdowns.
    box_faults.moves_free_min = move_count;
#endif
#line 271
    move_reset();
}


/****************************************************************
 * Generic object ids (oid)
 ****************************************************************/

// One object slot: type is the config command function that created the
// object (used as its type tag), data points to its storage.
struct oid_s {
    void *type, *data;
};

// Table of object slots, and the number of slots.
static struct oid_s *oids;
static uint8_t oid_count;

// Returns the object stored under oid. Shuts down with "Invalid oid type"
// if the oid is out of range or the object was created with another type.
void *
oid_lookup(uint8_t oid, void *type)
{
    if (oid >= oid_count || type != oids[oid].type)
        shutdown("Invalid oid type");
    return oids[oid].data;
}

// Creates an object of size bytes under oid, tagged with type. Returns the
// zeroed storage. Shuts down with "Can't assign oid" if the oid is out of
// range, already used, or the config is already finalized.
void *
oid_alloc(uint8_t oid, void *type, uint16_t size)
{
    if (oid >= oid_count || oids[oid].type || is_finalized())
        shutdown("Can't assign oid");
    oids[oid].type = type;
    void *data = alloc_chunk(size);
    oids[oid].data = data;
    return data;
}

// Iterates over objects of one type: *i holds the last oid visited (-1 to
// start). Returns the next object of the given type and updates *i, or NULL
// when there are none left. Used through the foreach_oid macro.
void *
oid_next(uint8_t *i, void *type)
{
    uint8_t oid = *i;
    for (;;) {
        oid++;
        if (oid >= oid_count)
            return NULL;
        if (oids[oid].type == type) {
            *i = oid;
            return oids[oid].data;
        }
    }
}

// Handler for "allocate_oids count=%c". Allocates the table of count object
// slots. Shuts down with "oids already allocated" if called twice. No
// response.
void
command_allocate_oids(uint32_t *args)
{
    if (oids)
        shutdown("oids already allocated");
    uint8_t count = args[0];
    oids = alloc_chunk(sizeof(oids[0]) * count);
    oid_count = count;
}
DECL_COMMAND(command_allocate_oids, "allocate_oids count=%c");


/****************************************************************
 * Config CRC
 ****************************************************************/

// CRC of the configuration, stored by finalize_config.
static uint32_t config_crc;

// Handler for "get_config". Response: "config" with whether the config is
// finalized, the stored crc, whether the MCU is shut down and the number of
// move entries. Allowed while in shutdown.
void
command_get_config(uint32_t *args)
{
#if CONFIG_QIDI_BOX_FIXES
    // v3-1: move_count is exactly the host pool, since the feed pools are
    // separate, so the stock text reports what the host may fill.
#endif
#line 359
    sendf("config is_config=%c crc=%u is_shutdown=%c move_count=%hu"
          , is_finalized(), config_crc, sched_is_shutdown(), move_count);
}
DECL_COMMAND_FLAGS(command_get_config, HF_IN_SHUTDOWN, "get_config");

// Handler for "finalize_config crc=%u". Creates the move entries and stores
// the configuration crc. No response.
void
command_finalize_config(uint32_t *args)
{
    move_finalize();
    config_crc = args[0];
}
DECL_COMMAND(command_finalize_config, "finalize_config crc=%u");

// Resets the configuration so it can be sent again. Shuts down with
// "config_reset only available when shutdown" unless already shut down.
// Frees the oid table, move entries and dynamic memory, clears the crc,
// removes all timers and clears the shutdown state. Not a command handler;
// called by other code with args unused.
// Attempt a full manual reset of the config
void
config_reset(uint32_t *args)
{
    if (! sched_is_shutdown())
        shutdown("config_reset only available when shutdown");
    irq_disable();
    config_crc = 0;
    oid_count = 0;
    oids = NULL;
    move_free_list = NULL;
    move_list = NULL;
    move_count = move_item_size = 0;
#if CONFIG_QIDI_BOX_FIXES
    move_pools = NULL;                // v3-1: pools are reserved again by config
    feed_lo = feed_span = 0;
#endif
#line 392
    alloc_init();
    sched_timer_reset();
    sched_clear_shutdown();
    irq_enable();
}


/****************************************************************
 * Timing and load stats
 ****************************************************************/

// Handler for "get_clock". Response: "clock" with the current timer value.
// Allowed while in shutdown.
void
command_get_clock(uint32_t *args)
{
    sendf("clock clock=%u", timer_read_time());
}
DECL_COMMAND_FLAGS(command_get_clock, HF_IN_SHUTDOWN, "get_clock");

// Time of the last stats report and a counter of how many times that time
// wrapped around.
static uint32_t stats_send_time, stats_send_time_high;

// Handler for "get_uptime". Response: "uptime" with the high part (wrap
// count) and the current clock. Allowed while in shutdown.
void
command_get_uptime(uint32_t *args)
{
    uint32_t cur = timer_read_time();
    uint32_t high = stats_send_time_high + (cur < stats_send_time);
    sendf("uptime high=%u clock=%u", high, cur);
}
DECL_COMMAND_FLAGS(command_get_uptime, HF_IN_SHUTDOWN, "get_uptime");

// Scale used when accumulating squares of durations; exported to the host as
// STATS_SUMSQ_BASE.
#define SUMSQ_BASE 256
DECL_CONSTANT("STATS_SUMSQ_BASE", SUMSQ_BASE);

// Called after each pass over the tasks with the start and end time. It
// accumulates the number of passes, the total time and a (scaled, saturating)
// sum of squares. About every 5 seconds it sends "stats" with count, sum and
// sumsq and starts over.
void
stats_update(uint32_t start, uint32_t cur)
{
    static uint32_t count, sum, sumsq;
    uint32_t diff = cur - start;
    count++;
    sum += diff;
    // Calculate sum of diff^2 - be careful of integer overflow
    uint32_t nextsumsq;
    if (diff <= 0xffff) {
        nextsumsq = sumsq + DIV_ROUND_UP(diff * diff, SUMSQ_BASE);
    } else if (diff <= 0xfffff) {
        nextsumsq = sumsq + DIV_ROUND_UP(diff, SUMSQ_BASE) * diff;
    } else {
        nextsumsq = 0xffffffff;
    }
    if (nextsumsq < sumsq)
        nextsumsq = 0xffffffff;
    sumsq = nextsumsq;

    if (timer_is_before(cur, stats_send_time + timer_from_us(5000000)))
        return;
    sendf("stats count=%u sum=%u sumsq=%u", count, sum, sumsq);
    if (cur < stats_send_time)
        stats_send_time_high++;
    stats_send_time = cur;
    count = sum = sumsq = 0;
}


/****************************************************************
 * Misc commands
 ****************************************************************/

// Handler for "emergency_stop". Shuts down with "Command request". Allowed
// while in shutdown.
void
command_emergency_stop(uint32_t *args)
{
    shutdown("Command request");
}
DECL_COMMAND_FLAGS(command_emergency_stop, HF_IN_SHUTDOWN, "emergency_stop");

// Handler for "clear_shutdown". Leaves the shutdown state (see
// sched_clear_shutdown). Allowed while in shutdown.
void
command_clear_shutdown(uint32_t *args)
{
    sched_clear_shutdown();
}
DECL_COMMAND_FLAGS(command_clear_shutdown, HF_IN_SHUTDOWN, "clear_shutdown");

// Handler for "identify offset=%u count=%c". Response: "identify_response"
// with the offset and up to count bytes of the generated identify data
// starting there (fewer, or none, when the range goes past the end).
// Allowed while in shutdown.
void
command_identify(uint32_t *args)
{
    uint32_t offset = args[0];
    uint8_t count = args[1];
    uint32_t isize = READP(command_identify_size);
    if (offset >= isize)
        count = 0;
    else if (offset + count > isize)
        count = isize - offset;
    sendf("identify_response offset=%u data=%.*s"
          , offset, count, &command_identify_data[offset]);
}
DECL_COMMAND_FLAGS(command_identify, HF_IN_SHUTDOWN,
                   "identify offset=%u count=%c");
