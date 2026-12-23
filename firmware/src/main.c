/* main.c — closed-loop BLDC speed controller entry point.
 *
 * Scheduling
 *   core 1 : 20 kHz repeating timer -> hall_service() + commutate()
 *   core 0 : 1 kHz  repeating timer -> control_tick()      (faults + state + PID)
 *   core 0 : main loop              -> UART command parse + telemetry TX
 *
 * Host command set (newline-terminated, 8N1 @ UART_BAUD):
 *   R         arm and run   (IDLE -> ALIGN -> RUN)
 *   X         stop          (-> IDLE, inverter coasts, gate drivers disabled)
 *   S<rpm>    set speed target, clamped to [SPEED_MIN_RPM, SPEED_MAX_RPM]
 *   C         clear latched faults (only honoured in IDLE / FAULT)
 *   ?         print a one-line status report
 *
 * SAFETY: read docs/safety.md before connecting a motor or DC bus. Nothing
 * here has been validated on hardware by the author.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pico/multicore.h"
#include "pico/stdlib.h"

#include "commutation.h"
#include "config.h"
#include "drive_cmd.h"
#include "hall.h"
#include "pid.h"
#include "pwm_drive.h"
#include "safety.h"
#include "units.h"
#include "uart_log.h"

typedef enum { ST_IDLE = 0, ST_ALIGN, ST_RUN, ST_FAULT } app_state_t;

static volatile app_state_t s_state = ST_IDLE;
static volatile float s_target_rpm = 0.0f;   /* commanded, pre-slew */
static volatile float s_setpoint_rpm = 0.0f; /* slew-limited */
static volatile int8_t s_dir = BLDC_DIR_FORWARD;

static pid_t s_pid;
static repeating_timer_t s_ctrl_timer;
static repeating_timer_t s_hall_timer;

static uint64_t s_align_started_us;
static uint64_t s_last_tick_us;
static volatile bool s_loop_overrun;
static uint32_t s_last_hall_samples;

/* Written by core 0, read by core 1. A zero word means coast. */
static volatile uint32_t s_drive_cmd;

/* Latest telemetry sample, published for the main loop to transmit. */
static volatile telem_sample_t s_telem;
static volatile bool s_telem_pending;
static uint32_t s_tick_count;

/* ---------------- 20 kHz Hall sampler + commutation on core 1 ---------------- */
/* Commutation follows the Hall sensors here, not in the 1 kHz control tick: at
 * 3000 RPM with 7 pole pairs a sector lasts only 476 us. Core 1 is the only
 * core that touches the PWM slices once it is running. */
static void commutate(void) {
    const uint32_t cmd = s_drive_cmd;
    phase_drive_t pattern = commutation_coast();

    switch (drive_cmd_mode(cmd)) {
    case DRIVE_ALIGN:
        pattern = commutation_lookup(HALL_SEQ_FORWARD_0, drive_cmd_dir(cmd));
        break;
    case DRIVE_RUN:
        /* Coast while the Hall code is illegal; the safety layer latches a
         * fault if it persists. */
        if (hall_code_ok()) {
            pattern = commutation_lookup(hall_get_state(), drive_cmd_dir(cmd));
        }
        break;
    case DRIVE_COAST:
    default:
        break;
    }
    pwm_drive_apply(pattern, drive_cmd_level(cmd, pwm_drive_wrap()));
}

static bool hall_timer_cb(repeating_timer_t *t) {
    (void) t;
    hall_service();
    commutate();
    return true;
}

static void core1_main(void) {
    /* The default alarm pool runs its callbacks on core 0. A pool created here
     * runs them on core 1. */
    alarm_pool_t *pool = alarm_pool_create_with_unused_hardware_alarm(1);
    /* Negative period => schedule relative to start of callback (no drift). */
    if (!alarm_pool_add_repeating_timer_us(pool, -(int64_t) (1000000 / HALL_SAMPLE_HZ),
                                           hall_timer_cb, NULL, &s_hall_timer)) {
        panic("could not start the Hall timer");
    }
    while (true) {
        tight_loop_contents();
    }
}

/* ---------------- 1 kHz control tick on core 0 ---------------- */
static float slew_towards(float cur, float tgt, float dt) {
    const float step = SPEED_SLEW_RPM_PER_S * dt;
    if (tgt > cur + step) {
        return cur + step;
    }
    if (tgt < cur - step) {
        return cur - step;
    }
    return tgt;
}

static bool control_tick(repeating_timer_t *t) {
    (void) t;
    const uint64_t now = time_us_64();
    const float dt =
        (s_last_tick_us == 0) ? (1.0f / PID_LOOP_HZ) : (float) (now - s_last_tick_us) * 1.0e-6f;
    if (s_last_tick_us != 0 && dt > (1.8f / PID_LOOP_HZ)) {
        s_loop_overrun = true;
    }
    s_last_tick_us = now;

    /* Core 1 should have taken about 20 samples since the last tick. */
    const uint32_t samples = hall_sample_count();
    if (samples == s_last_hall_samples) {
        s_loop_overrun = true;
    }
    s_last_hall_samples = samples;

    hall_state_t h;
    hall_get(&h);
    const float speed = h.speed_rpm;

    /* Fault supervision runs in every state. */
    safety_inputs_t si = {
        .speed_rpm = speed,
        .commanded_run = (s_state == ST_RUN),
        .hall_invalid_count = h.invalid_count,
        .bus_voltage_v = -1.0f,
        .bus_current_a = -1.0f,
        .loop_overrun = s_loop_overrun,
    };
    const uint16_t faults = safety_update(&si, to_ms_since_boot(get_absolute_time()));

    float duty = 0.0f;
    drive_mode_t mode = DRIVE_COAST;

    if (faults != FAULT_NONE) {
        s_state = ST_FAULT;
    }

    switch (s_state) {
    case ST_IDLE:
    case ST_FAULT:
        pid_reset(&s_pid);
        s_setpoint_rpm = 0.0f;
        break;

    case ST_ALIGN:
        /* Park the rotor on a known vector before closing the loop. */
        mode = DRIVE_ALIGN;
        duty = STARTUP_ALIGN_DUTY;
        if ((now - s_align_started_us) > (uint64_t) STARTUP_ALIGN_MS * 1000u) {
            pid_reset(&s_pid);
            s_setpoint_rpm = speed;
            s_state = ST_RUN;
        }
        break;

    case ST_RUN:
        mode = DRIVE_RUN;
        s_setpoint_rpm = slew_towards(s_setpoint_rpm, s_target_rpm, dt);
        duty = pid_update(&s_pid, s_setpoint_rpm, speed, dt);
        break;
    }

    /* Core 1 acts on this within one 50 us sample. The gate-driver enable pin
     * is dropped from here, so a fault still shuts down if core 1 has hung. */
    s_drive_cmd = drive_cmd_pack(mode, s_dir, duty);
    pwm_drive_enable(mode != DRIVE_COAST);

    /* Publish decimated telemetry. */
    if ((s_tick_count++ % TELEM_DECIMATE) == 0) {
        telem_sample_t smp = {
            .t_ms = to_ms_since_boot(get_absolute_time()),
            .setpoint_rpm = s_setpoint_rpm,
            .speed_rpm = speed,
            .duty_pct = duty * 100.0f,
            .bus_mv = -1,
            .phase_current_ma = -1,
            .hall_state = hall_get_state(),
            .flags = faults,
        };
        s_telem = smp;
        s_telem_pending = true;
    }
    return true;
}

/* ---------------- command handling ---------------- */
static void handle_command(const char *cmd) {
    switch (cmd[0]) {
    case 'R':
    case 'r':
        if (s_state == ST_IDLE) {
            s_align_started_us = time_us_64();
            s_loop_overrun = false;
            s_state = ST_ALIGN;
        }
        break;
    case 'X':
    case 'x':
        s_state = ST_IDLE;
        break;
    case 'S':
    case 's': {
        float v = strtof(cmd + 1, NULL);
        s_target_rpm = clampf(v, SPEED_MIN_RPM, SPEED_MAX_RPM);
        break;
    }
    case 'C':
    case 'c':
        if (s_state == ST_IDLE || s_state == ST_FAULT) {
            hall_state_t h;
            hall_get(&h);
            safety_inputs_t si = {.speed_rpm = h.speed_rpm,
                                  .hall_invalid_count = h.invalid_count,
                                  .bus_voltage_v = -1.0f,
                                  .bus_current_a = -1.0f};
            if (safety_clear(&si)) {
                s_state = ST_IDLE;
                s_loop_overrun = false;
            }
        }
        break;
    case '?': {
        char line[128];
        snprintf(line, sizeof(line),
                 "# state=%d target=%.0f setpoint=%.0f speed=%.0f faults=0x%02X\r\n", (int) s_state,
                 (double) s_target_rpm, (double) s_setpoint_rpm, (double) hall_get_speed_rpm(),
                 (unsigned) safety_faults());
        printf("%s", line);
        break;
    }
    default:
        break;
    }
}

/* ---------------- init ---------------- */
int main(void) {
    stdio_init_all(); /* USB CDC for '?' status / debug; telemetry uses UART */

    pwm_drive_init();
    hall_init();
    uart_log_init();

    pid_init(&s_pid, PID_KP, PID_KI, PID_KD, 1.0f / PID_LOOP_HZ);
    pid_set_output_limits(&s_pid, PWM_MIN_DUTY, PWM_MAX_DUTY);
    pid_set_integrator_limits(&s_pid, PID_INTEG_MIN, PID_INTEG_MAX);
    pid_set_derivative_filter(&s_pid, PID_D_LPF_ALPHA);

    safety_init();

    multicore_launch_core1(core1_main);
    while (hall_sample_count() == 0) {
        tight_loop_contents(); /* wait until core 1 is sampling */
    }

    add_repeating_timer_us(-(int64_t) (1000000 / PID_LOOP_HZ), control_tick, NULL, &s_ctrl_timer);

    char cmd[32];
    while (true) {
        if (uart_log_poll_command(cmd, sizeof(cmd)) > 0) {
            handle_command(cmd);
        }
        if (s_telem_pending) {
            telem_sample_t smp = s_telem;
            s_telem_pending = false;
            uart_log_write(&smp);
        }
        uart_log_pump();
        tight_loop_contents();
    }
}
