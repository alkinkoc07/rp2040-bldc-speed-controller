/* units.h — pure, host-testable unit conversions for the BLDC speed loop.
 *
 * No Pico SDK dependencies: this header is compiled both into the firmware and
 * into tests/host so the same math is exercised off-target.
 */
#ifndef BLDC_UNITS_H
#define BLDC_UNITS_H

#include <stdint.h>

#ifndef BLDC_PI
#define BLDC_PI 3.14159265358979323846f
#endif

/* ---------------------------------------------------------------------------
 * Motor topology  [[PLACEHOLDER]] — must match the motor on the bench.
 * A 3-phase BLDC with Hall sensors produces 6 commutation sectors per
 * electrical revolution; mechanical revolutions = electrical / pole_pairs.
 * ------------------------------------------------------------------------- */
#ifndef BLDC_POLE_PAIRS
#define BLDC_POLE_PAIRS 7
#endif

#define BLDC_HALL_SECTORS_PER_EREV 6

static inline float rpm_to_rad_s(float rpm) {
    return rpm * (2.0f * BLDC_PI / 60.0f);
}

static inline float rad_s_to_rpm(float w) {
    return w * (60.0f / (2.0f * BLDC_PI));
}

/* Mechanical RPM from the measured time between two adjacent Hall sector edges.
 * dt_s <= 0 is treated as "no valid measurement yet" and returns 0. */
static inline float hall_sector_dt_to_rpm(float dt_s) {
    if (dt_s <= 0.0f) {
        return 0.0f;
    }
    const float erev_per_s = 1.0f / (dt_s * (float) BLDC_HALL_SECTORS_PER_EREV);
    const float mrev_per_s = erev_per_s / (float) BLDC_POLE_PAIRS;
    return mrev_per_s * 60.0f;
}

/* Mechanical RPM from a count of Hall sector edges observed over a fixed
 * window (seconds). Useful for a fixed-rate speed estimator at higher RPM. */
static inline float hall_count_to_rpm(uint32_t sector_edges, float window_s) {
    if (window_s <= 0.0f) {
        return 0.0f;
    }
    const float erev = (float) sector_edges / (float) BLDC_HALL_SECTORS_PER_EREV;
    const float mrev = erev / (float) BLDC_POLE_PAIRS;
    return (mrev / window_s) * 60.0f;
}

/* Clamp helper shared by several modules. */
static inline float clampf(float v, float lo, float hi) {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

#endif /* BLDC_UNITS_H */
