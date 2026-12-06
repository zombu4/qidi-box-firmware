#ifndef __GENERIC_TIMER_IRQ_H
#define __GENERIC_TIMER_IRQ_H

// Run due software timers; returns the absolute time of the next timer
// (defined in timer_irq.c, called by board interrupt code).
uint32_t timer_dispatch_many(void);

#endif // timer_irq.h
