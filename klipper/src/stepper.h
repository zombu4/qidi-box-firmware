#ifndef __STEPPER_H
#define __STEPPER_H

#include <stdint.h> // uint8_t

// Step function of a stepper timer (see stepper.c); called by the scheduler
// for timers that carry no function pointer.
uint_fast8_t stepper_event(struct timer *t);

#endif // stepper.h
