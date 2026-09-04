#include "pid.h"

static float clamp(float v, float lo, float hi) {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

void pid_init(pid_t *p, float kp, float ki, float kd, float dt) {
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
    p->dt = (dt > 0.0f) ? dt : 1.0e-3f;
    p->out_min = 0.0f;
    p->out_max = 1.0f;
    p->integ_min = -1.0e30f;
    p->integ_max = 1.0e30f;
    p->d_lpf_alpha = 1.0f;
    pid_reset(p);
}

void pid_set_output_limits(pid_t *p, float out_min, float out_max) {
    if (out_max < out_min) {
        const float t = out_min;
        out_min = out_max;
        out_max = t;
    }
    p->out_min = out_min;
    p->out_max = out_max;
}

void pid_set_integrator_limits(pid_t *p, float integ_min, float integ_max) {
    if (integ_max < integ_min) {
        const float t = integ_min;
        integ_min = integ_max;
        integ_max = t;
    }
    p->integ_min = integ_min;
    p->integ_max = integ_max;
}

void pid_set_derivative_filter(pid_t *p, float alpha) {
    p->d_lpf_alpha = clamp(alpha, 0.0f, 1.0f);
}

void pid_reset(pid_t *p) {
    p->integ = 0.0f;
    p->prev_meas = 0.0f;
    p->d_filt = 0.0f;
    p->initialised = false;
}

float pid_update(pid_t *p, float setpoint, float measurement, float dt_actual) {
    const float dt = (dt_actual > 0.0f) ? dt_actual : p->dt;
    const float error = setpoint - measurement;

    if (!p->initialised) {
        p->prev_meas = measurement;
        p->d_filt = 0.0f;
        p->initialised = true;
    }

    /* Proportional */
    const float p_term = p->kp * error;

    /* Derivative on measurement, EMA low-pass. d/dt(error) == -d/dt(measurement)
     * for a constant setpoint, which removes the step kick on setpoint changes. */
    const float d_raw = -(measurement - p->prev_meas) / dt;
    p->d_filt += p->d_lpf_alpha * (d_raw - p->d_filt);
    const float d_term = p->kd * p->d_filt;
    p->prev_meas = measurement;

    /* Tentative integrator step, hard-clamped. */
    float integ_candidate = p->integ + p->ki * error * dt;
    integ_candidate = clamp(integ_candidate, p->integ_min, p->integ_max);

    const float out_raw = p_term + integ_candidate + d_term;
    const float out = clamp(out_raw, p->out_min, p->out_max);

    /* Conditional anti-windup: commit the integrator step only if the output
     * is not saturated, or the error would drive it out of saturation. */
    const bool push_high = (out_raw > p->out_max) && (error > 0.0f);
    const bool push_low = (out_raw < p->out_min) && (error < 0.0f);
    if (!push_high && !push_low) {
        p->integ = integ_candidate;
    }

    return out;
}
