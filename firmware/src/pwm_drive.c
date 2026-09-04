#include "pwm_drive.h"

#include "config.h"
#include "units.h"

#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "pico/stdlib.h"

typedef struct {
    uint pin_hs;
    uint pin_ls;
    uint slice;
} phase_hw_t;

static phase_hw_t s_phase[3];
static uint16_t s_wrap;
static uint16_t s_deadtime;
static bool s_enabled = false;

static void gate_enable_pin(bool active) {
#ifdef PIN_GATE_ENABLE
    const bool level = GATE_ENABLE_ACTIVE_HIGH ? active : !active;
    gpio_put(PIN_GATE_ENABLE, level);
#else
    (void) active;
#endif
}

static void configure_phase(phase_hw_t *ph, uint pin_hs, uint pin_ls) {
    ph->pin_hs = pin_hs;
    ph->pin_ls = pin_ls;
    ph->slice = pwm_gpio_to_slice_num(pin_hs);

    /* High-side and low-side must be the A/B channels of the same slice. */
    hard_assert(pwm_gpio_to_slice_num(pin_ls) == ph->slice);
    hard_assert(pwm_gpio_to_channel(pin_hs) == PWM_CHAN_A);
    hard_assert(pwm_gpio_to_channel(pin_ls) == PWM_CHAN_B);

    gpio_set_function(pin_hs, GPIO_FUNC_PWM);
    gpio_set_function(pin_ls, GPIO_FUNC_PWM);

    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_wrap(&cfg, s_wrap);
    pwm_config_set_phase_correct(&cfg, PWM_PHASE_CORRECT ? true : false);
    pwm_config_set_clkdiv(&cfg, 1.0f);
    pwm_init(ph->slice, &cfg, false);

    /* Channel B (low-side) is the inverted complement of channel A. */
    pwm_set_output_polarity(ph->slice, false, true);

    pwm_set_both_levels(ph->slice, 0, 0);
    pwm_set_enabled(ph->slice, true);
}

void pwm_drive_init(void) {
    /* Phase-correct mode counts up then down, so one PWM period spans 2*wrap
     * ticks. Halve the wrap to keep the carrier at PWM_FREQ_HZ. */
    s_wrap = (uint16_t) (PWM_PHASE_CORRECT ? (PWM_WRAP / 2u) : PWM_WRAP);
    s_deadtime = (uint16_t) (PWM_DEADTIME_COUNTS / (PWM_PHASE_CORRECT ? 2u : 1u));

#ifdef PIN_GATE_ENABLE
    gpio_init(PIN_GATE_ENABLE);
    gpio_set_dir(PIN_GATE_ENABLE, GPIO_OUT);
    gate_enable_pin(false);
#endif

    configure_phase(&s_phase[0], PIN_PHASE_A_HS, PIN_PHASE_A_LS);
    configure_phase(&s_phase[1], PIN_PHASE_B_HS, PIN_PHASE_B_LS);
    configure_phase(&s_phase[2], PIN_PHASE_C_HS, PIN_PHASE_C_LS);

    s_enabled = false;
    pwm_drive_coast();
}

bool pwm_drive_is_enabled(void) {
    return s_enabled;
}

void pwm_drive_enable(bool enable) {
    s_enabled = enable;
    if (!enable) {
        pwm_drive_coast();
        gate_enable_pin(false);
    } else {
        gate_enable_pin(true);
    }
}

/* Program one slice for a given per-phase intent.
 *   intent > 0 : high-side PWM at `level` counts, low-side complement w/ dead-time
 *   intent < 0 : high-side off, low-side fully on (level 0 on chan A => B high)
 *   intent = 0 : both channels off (tri-state)
 */
static void set_phase(const phase_hw_t *ph, int intent, uint16_t level) {
    switch (intent) {
    case +1: {
        uint16_t hs = level;
        if (hs > s_deadtime) {
            hs = (uint16_t) (hs - s_deadtime);
        } else {
            hs = 0;
        }
        if (hs > s_wrap) {
            hs = s_wrap;
        }
        /* Chan A = high-side on-time; Chan B is the polarity-inverted
         * complement, so it conducts while A is low, minus the dead-time
         * created by the shortened A pulse. */
        pwm_set_both_levels(ph->slice, hs, hs);
        break;
    }
    case -1:
        /* A always low => inverted B always high => low-side held on. */
        pwm_set_both_levels(ph->slice, 0, 0);
        break;
    case 0:
    default:
        /* Both gates off. Chan A low (0) would turn the inverted low-side on,
         * so we cannot tri-state a half-bridge with a single slice in this
         * wiring. Emulate coast by disabling the slice output entirely. */
        pwm_set_both_levels(ph->slice, 0, 0);
        break;
    }
}

void pwm_drive_apply(phase_drive_t pattern, float duty) {
    if (!s_enabled) {
        return;
    }
    duty = clampf(duty, PWM_MIN_DUTY, PWM_MAX_DUTY);
    const uint16_t level = (uint16_t) (duty * (float) s_wrap + 0.5f);

    const int intent[3] = {pattern.a, pattern.b, pattern.c};
    for (int i = 0; i < 3; i++) {
        /* A floating phase (intent 0) needs its slice output disabled so the
         * inverted low-side channel does not switch on. */
        if (intent[i] == 0) {
            pwm_set_enabled(s_phase[i].slice, false);
        } else {
            pwm_set_enabled(s_phase[i].slice, true);
            set_phase(&s_phase[i], intent[i], level);
        }
    }
}

void pwm_drive_coast(void) {
    for (int i = 0; i < 3; i++) {
        pwm_set_both_levels(s_phase[i].slice, 0, 0);
        pwm_set_enabled(s_phase[i].slice, false);
    }
}

void pwm_drive_brake(void) {
#ifdef BLDC_ALLOW_BRAKE
    for (int i = 0; i < 3; i++) {
        pwm_set_enabled(s_phase[i].slice, true);
        set_phase(&s_phase[i], -1, 0); /* all low-side on */
    }
#else
    /* Braking not enabled at build time: fall back to coast. */
    pwm_drive_coast();
#endif
}
