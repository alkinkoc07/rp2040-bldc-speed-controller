/* pwm_phase.h — compare levels and switching rules for one half-bridge.
 *
 * Pure C with no Pico SDK dependency, so tests/host can walk the PWM counter
 * and prove that both switches of a leg are never on together.
 *
 * The slice runs in phase-correct mode: the counter goes 0 -> wrap -> 0.
 *   channel A (high side)          is on while counter <  cc_hs
 *   channel B (low side, inverted) is on while counter >= cc_ls
 * With cc_ls - cc_hs = deadtime, both are off for `deadtime` counts at each
 * switching edge. New compare values take effect when the counter reaches 0.
 */
#ifndef BLDC_PWM_PHASE_H
#define BLDC_PWM_PHASE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int8_t active;         /* intent being driven: +1, -1, or 0 when off */
    uint32_t off_since_us; /* time the leg was last switched off */
} pwm_phase_t;

typedef struct {
    bool drive; /* false: hold both gates low */
    uint16_t cc_hs;
    uint16_t cc_ls;
} pwm_phase_out_t;

/* Levels that keep both switches off even when the slice output is connected. */
static inline pwm_phase_out_t pwm_phase_off(uint16_t wrap) {
    pwm_phase_out_t o = {false, 0u, (uint16_t) (wrap + 1u)};
    return o;
}

/* Advance one leg towards `intent` (+1 high-side PWM, -1 low side on, 0 off).
 *
 * A leg passes through "off" for at least `min_off_us` before it is driven
 * again. That must exceed one carrier period, so that the off levels have been
 * latched by the slice before its output is reconnected. Call this
 * repeatedly; a delayed turn-on completes on a later call. */
static inline pwm_phase_out_t pwm_phase_step(pwm_phase_t *p, int intent, uint16_t level,
                                             uint16_t wrap, uint16_t deadtime, uint32_t now_us,
                                             uint32_t min_off_us) {
    if (p->active != 0 && intent != p->active) {
        p->active = 0;
        p->off_since_us = now_us;
        return pwm_phase_off(wrap);
    }
    if (intent == 0) {
        return pwm_phase_off(wrap);
    }
    if (p->active == 0) {
        if ((uint32_t) (now_us - p->off_since_us) < min_off_us) {
            return pwm_phase_off(wrap);
        }
        p->active = (int8_t) intent;
    }

    pwm_phase_out_t o = {true, 0u, 0u}; /* low side held on */
    if (intent > 0) {
        if (level > wrap) {
            level = wrap;
        }
        /* cc_ls never drops below the dead-time, so the low side is already
         * off when a new high-side pulse starts at counter 0. */
        o.cc_ls = (level > deadtime) ? level : deadtime;
        o.cc_hs = (uint16_t) (o.cc_ls - deadtime);
    }
    return o;
}

#endif /* BLDC_PWM_PHASE_H */
