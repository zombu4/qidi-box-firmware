// Commands for controlling GPIO analog-to-digital input pins
//
// Copyright (C) 2016  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "basecmd.h" // oid_alloc
#include "board/gpio.h" // struct gpio_adc
#include "board/irq.h" // irq_disable
#include "command.h" // DECL_COMMAND
#include "sched.h" // DECL_TASK

// State of one analog input (config_analog_in object).
// timer: periodic timer that drives sampling. rest_time: ticks between the
// start of one measurement and the next. sample_time: ticks between the
// individual samples of one measurement. next_begin_time: clock at which the
// next measurement starts. value: sum of the samples taken so far.
// min_value/max_value: accepted range of the summed value. pin: ADC pin.
// invalid_count: consecutive out-of-range measurements seen.
// range_check_count: out-of-range count that triggers a shutdown.
// state: number of samples accumulated; equal to sample_count when a result
// is ready to report, sample_count+1 after it was reported.
// sample_count: samples summed per measurement (0 disables sampling).
struct analog_in {
    struct timer timer;
    uint32_t rest_time, sample_time, next_begin_time;
    uint16_t value, min_value, max_value;
    struct gpio_adc pin;
    uint8_t invalid_count, range_check_count;
    uint8_t state, sample_count;
};

// Task wake flag, raised by the timer when a measurement is complete.
static struct task_wake analog_wake;

// Timer handler. Starts or continues an ADC conversion; if the hardware needs
// more time it reschedules itself by that delay. Otherwise it reads the
// sample, adds it to the running sum (the first sample of a measurement
// restarts the sum), and reschedules after sample_time until sample_count
// samples are taken. When complete it checks the sum against
// min_value/max_value; after range_check_count consecutive failures it calls
// try_shutdown("ADC out of range"). It then wakes analog_in_task and
// schedules the next measurement at next_begin_time + rest_time.
// Returns SF_RESCHEDULE in every path.
static uint_fast8_t
analog_in_event(struct timer *timer)
{
    struct analog_in *a = container_of(timer, struct analog_in, timer);
    uint32_t sample_delay = gpio_adc_sample(a->pin);
    if (sample_delay) {
        a->timer.waketime += sample_delay;
        return SF_RESCHEDULE;
    }
    uint16_t value = gpio_adc_read(a->pin);
    uint8_t state = a->state;
    if (state >= a->sample_count) {
        state = 0;
    } else {
        value += a->value;
    }
    a->value = value;
    a->state = state+1;
    if (a->state < a->sample_count) {
        a->timer.waketime += a->sample_time;
        return SF_RESCHEDULE;
    }
    if (likely(a->value >= a->min_value && a->value <= a->max_value)) {
        a->invalid_count = 0;
    } else {
        a->invalid_count++;
        if (a->invalid_count >= a->range_check_count) {
            try_shutdown("ADC out of range");
            a->invalid_count = 0;
        }
    }
    sched_wake_task(&analog_wake);
    a->next_begin_time += a->rest_time;
    a->timer.waketime = a->next_begin_time;
    return SF_RESCHEDULE;
}

// Handler for "config_analog_in oid=%c pin=%u". Sets up the ADC pin (args[1])
// and allocates the analog_in object under oid args[0]. Sampling stays idle
// (state is set to 1) until query_analog_in is received. No response.
void
command_config_analog_in(uint32_t *args)
{
    struct gpio_adc pin = gpio_adc_setup(args[1]);
    struct analog_in *a = oid_alloc(
        args[0], command_config_analog_in, sizeof(*a));
    a->timer.func = analog_in_event;
    a->pin = pin;
    a->state = 1;
}
DECL_COMMAND(command_config_analog_in, "config_analog_in oid=%c pin=%u");

// Handler for "query_analog_in". Stops any running timer and sample, stores
// the schedule and limits from the arguments (first clock, sample ticks,
// sample count, rest ticks, min/max value, range check count) and, if the
// sample count is non-zero, starts the timer at the given clock. A sample
// count of zero leaves sampling disabled. No direct response.
void
command_query_analog_in(uint32_t *args)
{
    struct analog_in *a = oid_lookup(args[0], command_config_analog_in);
    sched_del_timer(&a->timer);
    gpio_adc_cancel_sample(a->pin);
    a->next_begin_time = args[1];
    a->timer.waketime = a->next_begin_time;
    a->sample_time = args[2];
    a->sample_count = args[3];
    a->state = a->sample_count + 1;
    a->rest_time = args[4];
    a->min_value = args[5];
    a->max_value = args[6];
    a->range_check_count = args[7];
    if (! a->sample_count)
        return;
    sched_add_timer(&a->timer);
}
DECL_COMMAND(command_query_analog_in,
             "query_analog_in oid=%c clock=%u sample_ticks=%u sample_count=%c"
             " rest_ticks=%u min_value=%hu max_value=%hu range_check_count=%c");

// Background task. If the timer woke it, it walks all analog_in objects and
// for each one whose measurement is complete (state == sample_count) sends
// "analog_in_state" with the next measurement clock and the summed value,
// then marks it as reported (state++). The state is re-checked with
// interrupts disabled before it is changed.
void
analog_in_task(void)
{
    if (!sched_check_wake(&analog_wake))
        return;
    uint8_t oid;
    struct analog_in *a;
    foreach_oid(oid, a, command_config_analog_in) {
        if (a->state != a->sample_count)
            continue;
        irq_disable();
        if (a->state != a->sample_count) {
            irq_enable();
            continue;
        }
        uint16_t value = a->value;
        uint32_t next_begin_time = a->next_begin_time;
        a->state++;
        irq_enable();
        sendf("analog_in_state oid=%c next_clock=%u value=%hu"
              , oid, next_begin_time, value);
    }
}
DECL_TASK(analog_in_task);

// Shutdown handler. Cancels any conversion in progress on every analog input
// and, for inputs with sampling enabled, advances next_begin_time by
// rest_time and restarts the timer so measurements continue after shutdown.
void
analog_in_shutdown(void)
{
    uint8_t i;
    struct analog_in *a;
    foreach_oid(i, a, command_config_analog_in) {
        gpio_adc_cancel_sample(a->pin);
        if (a->sample_count) {
            a->state = a->sample_count + 1;
            a->next_begin_time += a->rest_time;
            a->timer.waketime = a->next_begin_time;
            sched_add_timer(&a->timer);
        }
    }
}
DECL_SHUTDOWN(analog_in_shutdown);
