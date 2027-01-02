// Watchdog handler on STM32
//
// Copyright (C) 2019  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "autoconf.h" // CONFIG_MACH_STM32H7
#include "internal.h" // IWDG
#include "sched.h" // DECL_TASK

// On STM32H7 the vendor headers define only IWDG1 and IWDG2, so the
// generic name IWDG is mapped to IWDG1.
#if CONFIG_MACH_STM32H7 // stm32h7 libraries only define IWDG1 and IWDG2
#define IWDG IWDG1
#endif

// watchdog_reset() - restart the independent watchdog countdown.
// Writes the reload key 0xAAAA to IWDG->KR. Registered with DECL_TASK, so
// the scheduler calls it on every task pass.
void
watchdog_reset(void)
{
    IWDG->KR = 0xAAAA;
}
DECL_TASK(watchdog_reset);

// watchdog_init() - start the independent watchdog.
// Registered with DECL_INIT. Writes 0x5555 to IWDG->KR to allow access to
// IWDG->PR and IWDG->RLR, sets prescaler 0 and reload 0x0FFF, then writes
// 0xCCCC to IWDG->KR which starts the watchdog. If watchdog_reset() stops
// being called the chip is reset when the countdown expires.
void
watchdog_init(void)
{
    IWDG->KR = 0x5555;
    IWDG->PR = 0;
    IWDG->RLR = 0x0FFF; // 410-512ms timeout (depending on stm32 chip)
    IWDG->KR = 0xCCCC;
}
DECL_INIT(watchdog_init);
