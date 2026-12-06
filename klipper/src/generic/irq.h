#ifndef __GENERIC_IRQ_H
#define __GENERIC_IRQ_H

// Type holding a saved interrupt state (see irq_save/irq_restore).
typedef unsigned long irqstatus_t;

// irq_disable / irq_enable: mask / unmask interrupts.
// irq_save: disable interrupts and return the previous state.
// irq_restore: set the interrupt state back to the saved flag.
// irq_wait: enable interrupts, wait for one, disable them again.
// irq_poll: hook for code polling with interrupts disabled.
// Implemented by board code (armcm_irq.c on Cortex-M).
void irq_disable(void);
void irq_enable(void);
irqstatus_t irq_save(void);
void irq_restore(irqstatus_t flag);
void irq_wait(void);
void irq_poll(void);

#endif // irq.h
