#include "pwm_drive.h"

#include "config.h"
#include "pwm_phase.h"

#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "pico/stdlib.h"

#if !PWM_PHASE_CORRECT
#error "Software dead-time needs phase-correct PWM (see pwm_phase.h)"
#endif

/* A leg stays off for two carrier periods before it is driven again. */
#define PWM_MIN_OFF_US (2u * 1000000u / PWM_FREQ_HZ)

typedef struct {
    uint pin_hs;
    uint pin_ls;
    uint slice;
    pwm_phase_t state;
} phase_hw_t;

static phase_hw_t s_phase[3];
static uint16_t s_wrap;
static uint16_t s_deadtime;
static volatile bool s_enabled = false;

static void gate_enable_pin(bool active) {
#ifdef PIN_GATE_ENABLE
    const bool level = GATE_ENABLE_ACTIVE_HIGH ? active : !active;
    gpio_put(PIN_GATE_ENABLE, level);
#else
    (void) active;
#endif
}

/* Stopping a slice freezes its pins at whatever level they had, so "off" is
 * forced at the pins instead and the slices keep running. */
static void force_low(const phase_hw_t *ph, bool low) {
    const uint over = low ? GPIO_OVERRIDE_LOW : GPIO_OVERRIDE_NORMAL;
    gpio_set_outover(ph->pin_hs, over);
    gpio_set_outover(ph->pin_ls, over);
}

static void write_phase(phase_hw_t *ph, int intent, uint16_t level) {
    const pwm_phase_out_t o =
        pwm_phase_step(&ph->state, intent, level, s_wrap, s_deadtime, time_us_32(), PWM_MIN_OFF_US);
    if (!o.drive) {
        force_low(ph, true); /* gates off now; the new levels latch later */
    }
    pwm_set_both_levels(ph->slice, o.cc_hs, o.cc_ls);
    if (o.drive) {
        force_low(ph, false);
    }
}

static void configure_phase(phase_hw_t *ph, uint pin_hs, uint pin_ls) {
    ph->pin_hs = pin_hs;
    ph->pin_ls = pin_ls;
    ph->slice = pwm_gpio_to_slice_num(pin_hs);
    ph->state.active = 0;
    ph->state.off_since_us = time_us_32();

    /* High-side and low-side must be the A/B channels of the same slice. */
    hard_assert(pwm_gpio_to_slice_num(pin_ls) == ph->slice);
    hard_assert(pwm_gpio_to_channel(pin_hs) == PWM_CHAN_A);
    hard_assert(pwm_gpio_to_channel(pin_ls) == PWM_CHAN_B);

    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_wrap(&cfg, s_wrap);
    pwm_config_set_phase_correct(&cfg, true);
    pwm_config_set_clkdiv(&cfg, 1.0f);
    /* Channel B (low-side) is on when the counter is at or above its level. */
    pwm_config_set_output_polarity(&cfg, false, true);
    pwm_init(ph->slice, &cfg, false);

    const pwm_phase_out_t off = pwm_phase_off(s_wrap);
    pwm_set_both_levels(ph->slice, off.cc_hs, off.cc_ls);

    /* gpio_set_function() clears any override, so the off levels above are what
     * keep the gates low until force_low() runs. */
    gpio_set_function(pin_hs, GPIO_FUNC_PWM);
    gpio_set_function(pin_ls, GPIO_FUNC_PWM);
    force_low(ph, true);
}

void pwm_drive_init(void) {
    /* Phase-correct mode counts up then down, so one PWM period spans 2*wrap
     * ticks. Halve the wrap to keep the carrier at PWM_FREQ_HZ. */
    s_wrap = (uint16_t) (PWM_WRAP / 2u);
    s_deadtime = (uint16_t) PWM_DEADTIME_COUNTS;

#ifdef PIN_GATE_ENABLE
    gpio_init(PIN_GATE_ENABLE);
    gate_enable_pin(false);
    gpio_set_dir(PIN_GATE_ENABLE, GPIO_OUT);
#endif

    configure_phase(&s_phase[0], PIN_PHASE_A_HS, PIN_PHASE_A_LS);
    configure_phase(&s_phase[1], PIN_PHASE_B_HS, PIN_PHASE_B_LS);
    configure_phase(&s_phase[2], PIN_PHASE_C_HS, PIN_PHASE_C_LS);

    /* Start the three carriers together so they stay aligned. */
    pwm_set_mask_enabled((1u << s_phase[0].slice) | (1u << s_phase[1].slice) |
                         (1u << s_phase[2].slice));
}

uint16_t pwm_drive_wrap(void) {
    return s_wrap;
}

bool pwm_drive_is_enabled(void) {
    return s_enabled;
}

void pwm_drive_enable(bool enable) {
    s_enabled = enable;
    gate_enable_pin(enable);
}

void pwm_drive_apply(phase_drive_t pattern, uint16_t level) {
    if (!s_enabled) {
        pwm_drive_coast();
        return;
    }
    const int intent[3] = {pattern.a, pattern.b, pattern.c};
    /* Switch legs off before switching others on. */
    for (int i = 0; i < 3; i++) {
        if (intent[i] == 0) {
            write_phase(&s_phase[i], 0, 0);
        }
    }
    for (int i = 0; i < 3; i++) {
        if (intent[i] != 0) {
            write_phase(&s_phase[i], intent[i], level);
        }
    }
}

void pwm_drive_coast(void) {
    for (int i = 0; i < 3; i++) {
        write_phase(&s_phase[i], 0, 0);
    }
}

void pwm_drive_brake(void) {
#ifdef BLDC_ALLOW_BRAKE
    for (int i = 0; i < 3; i++) {
        write_phase(&s_phase[i], -1, 0); /* all low-side on */
    }
#else
    /* Braking not enabled at build time: fall back to coast. */
    pwm_drive_coast();
#endif
}
