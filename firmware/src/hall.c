#include "hall.h"

#include "commutation.h"
#include "config.h"
#include "units.h"

#include "hardware/gpio.h"
#include "pico/stdlib.h"

/* Expected forward sector order, from config.h. Used only to infer direction. */
static const uint8_t k_fwd_seq[6] = {
    HALL_SEQ_FORWARD_0, HALL_SEQ_FORWARD_1, HALL_SEQ_FORWARD_2,
    HALL_SEQ_FORWARD_3, HALL_SEQ_FORWARD_4, HALL_SEQ_FORWARD_5,
};

/* Speed-estimator tuning. */
#define HALL_SPEED_LPF_ALPHA 0.20f
#define HALL_EDGE_TIMEOUT_US 40000u /* ~ below STALL_MIN_RPM -> declare timeout */

static volatile hall_state_t s_state;
static uint8_t s_debounce_code;
static uint8_t s_debounce_run;
static uint64_t s_last_edge_us;
static volatile uint32_t s_samples;

static uint8_t read_raw_code(void) {
    uint32_t all = gpio_get_all();
    uint8_t a = (all >> PIN_HALL_A) & 1u;
    uint8_t b = (all >> PIN_HALL_B) & 1u;
    uint8_t c = (all >> PIN_HALL_C) & 1u;
    return (uint8_t) ((c << 2) | (b << 1) | a);
}

static int seq_index(uint8_t code) {
    for (int i = 0; i < 6; i++) {
        if (k_fwd_seq[i] == code) {
            return i;
        }
    }
    return -1;
}

void hall_init(void) {
    const uint pins[3] = {PIN_HALL_A, PIN_HALL_B, PIN_HALL_C};
    for (int i = 0; i < 3; i++) {
        gpio_init(pins[i]);
        gpio_set_dir(pins[i], GPIO_IN);
        gpio_pull_up(pins[i]); /* open-drain Hall outputs are common [[PLACEHOLDER]] */
    }

    hall_state_t init = {0};
    init.direction = 0;
    init.speed_rpm = 0.0f;
    s_state = init;
    s_debounce_code = read_raw_code();
    s_debounce_run = 0;
    s_last_edge_us = time_us_64();
}

void hall_service(void) {
    s_samples++;
    const uint64_t now = time_us_64();
    const uint8_t raw = read_raw_code();
    s_state.raw_code = raw;

    /* Debounce: require HALL_GLITCH_REJECT_SAMPLES identical reads. */
    if (raw == s_debounce_code) {
        if (s_debounce_run < 255) {
            s_debounce_run++;
        }
    } else {
        s_debounce_code = raw;
        s_debounce_run = 1;
    }
    if (s_debounce_run < HALL_GLITCH_REJECT_SAMPLES) {
        return;
    }

    /* Track illegal states for the safety layer. */
    if (!commutation_hall_valid(s_debounce_code)) {
        if (s_state.invalid_count < 0xFFFFFFFFu) {
            s_state.invalid_count++;
        }
        return;
    }
    s_state.invalid_count = 0;

    const uint8_t prev = s_state.stable_code;
    if (s_debounce_code == prev) {
        /* No transition: check for an edge timeout (motor slowed / stalled). */
        if ((now - s_last_edge_us) > HALL_EDGE_TIMEOUT_US) {
            s_state.timed_out = true;
            s_state.speed_rpm += HALL_SPEED_LPF_ALPHA * (0.0f - s_state.speed_rpm);
        }
        return;
    }

    /* Sector transition. */
    const int i_prev = seq_index(prev);
    const int i_now = seq_index(s_debounce_code);
    s_state.stable_code = s_debounce_code;
    s_state.sector_edges++;
    s_state.timed_out = false;

    if (i_prev >= 0 && i_now >= 0) {
        int d = i_now - i_prev;
        if (d == 1 || d == -5) {
            s_state.direction = BLDC_DIR_FORWARD;
        } else if (d == -1 || d == 5) {
            s_state.direction = BLDC_DIR_REVERSE;
        }
        /* d of +/-2.. is a skipped sector (noise or very high speed); keep the
         * previous direction estimate. */
    }

    const uint64_t dt_us = now - s_last_edge_us;
    s_last_edge_us = now;
    if (dt_us > 0) {
        const float inst_rpm = hall_sector_dt_to_rpm((float) dt_us * 1.0e-6f);
        s_state.speed_rpm += HALL_SPEED_LPF_ALPHA * (inst_rpm - s_state.speed_rpm);
    }
}

void hall_get(hall_state_t *out) {
    /* Single-word fields; a torn read is acceptable for telemetry/control at
     * these rates. Copy field-by-field to a local first. */
    hall_state_t snap;
    snap.raw_code = s_state.raw_code;
    snap.stable_code = s_state.stable_code;
    snap.direction = s_state.direction;
    snap.sector_edges = s_state.sector_edges;
    snap.invalid_count = s_state.invalid_count;
    snap.speed_rpm = s_state.speed_rpm;
    snap.timed_out = s_state.timed_out;
    *out = snap;
}

uint32_t hall_sample_count(void) {
    return s_samples;
}

bool hall_code_ok(void) {
    return s_state.invalid_count == 0 && commutation_hall_valid(s_state.stable_code);
}

uint8_t hall_get_state(void) {
    return s_state.stable_code;
}

float hall_get_speed_rpm(void) {
    return s_state.speed_rpm;
}

int8_t hall_get_direction(void) {
    return s_state.direction;
}
