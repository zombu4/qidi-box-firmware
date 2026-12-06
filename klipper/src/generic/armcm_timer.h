#ifndef __GENERIC_ARMCM_TIMER_H
#define __GENERIC_ARMCM_TIMER_H

#include <stdint.h> // uint32_t

// Busy-wait for usecs microseconds (defined in armcm_timer.c).
void udelay(uint32_t usecs);

#endif // armcm_timer.h
