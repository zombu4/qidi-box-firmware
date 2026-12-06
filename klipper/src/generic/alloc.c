// Generic implementation of dynamic memory pool
//
// Copyright (C) 2016,2017  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "misc.h" // dynmem_start

// Static pool of 20 * 1024 bytes that backs the dynamic allocator. The two
// functions below return its start and end addresses (declared in misc.h).
static char dynmem_pool[20 * 1024];

// Return the start of memory available for dynamic allocations
// No arguments. Returns the address of the first byte of dynmem_pool.
void *
dynmem_start(void)
{
    return dynmem_pool;
}

// Return the end of memory available for dynamic allocations
// No arguments. Returns the address one byte past the end of dynmem_pool.
void *
dynmem_end(void)
{
    return &dynmem_pool[sizeof(dynmem_pool)];
}
