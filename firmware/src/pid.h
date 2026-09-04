/* pid.h — fixed-rate PID speed controller (pure C, host-testable).
 *
 * Design choices:
 *   - Derivative on measurement (no setpoint-step "derivative kick").
 *   - First-order EMA low-pass on the derivative term.
 *   - Output clamp to the actuator range (e.g. PWM duty 0..0.95).
 *   - Explicit integrator clamp AND conditional anti-windup: the integrator
 *     is only advanced when doing so does not push a saturated output
 *     further into saturation.
 *
 * No Pico SDK dependencies.
 */
#ifndef BLDC_PID_H
#define BLDC_PID_H

#include <stdbool.h>

typedef struct {
    /* gains */
    float kp;
    float ki;
    float kd;

    /* limits */
    float out_min;
    float out_max;
    float integ_min;
    float integ_max;

    /* derivative filter coefficient, 0..1 (1.0 == no filtering) */
    float d_lpf_alpha;

    /* nominal loop period [s] */
    float dt;

    /* state */
    float integ;
    float prev_meas;
    float d_filt;
    bool initialised;
} pid_t;

/* Initialise with gains and nominal loop period. Output limits default to
 * [0, 1], integrator limits to [-1e30, 1e30], derivative filter to 1.0. */
void pid_init(pid_t *p, float kp, float ki, float kd, float dt);

void pid_set_output_limits(pid_t *p, float out_min, float out_max);
void pid_set_integrator_limits(pid_t *p, float integ_min, float integ_max);
void pid_set_derivative_filter(pid_t *p, float alpha);

/* Clear integrator / derivative state. Gains and limits are preserved. */
void pid_reset(pid_t *p);

/* Run one control step and return the clamped actuator command.
 * `dt_actual` > 0 uses the measured loop period (jitter compensation);
 * pass <= 0 to use the configured nominal dt. */
float pid_update(pid_t *p, float setpoint, float measurement, float dt_actual);

#endif /* BLDC_PID_H */
