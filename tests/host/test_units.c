/* Host build of firmware/src/units.h — no Pico SDK required.
 * Mirrors tests/test_unit_conversion.py.
 */
#include <math.h>
#include <stdio.h>

#include "../../firmware/src/units.h"

static int g_fail = 0;
static int g_total = 0;

#define CHECK(cond, msg)                                                                           \
    do {                                                                                           \
        g_total++;                                                                                 \
        if (!(cond)) {                                                                             \
            g_fail++;                                                                              \
            printf("  FAIL: %s  (%s:%d)\n", (msg), __FILE__, __LINE__);                            \
        }                                                                                          \
    } while (0)

#define CHECK_NEAR(a, b, tol, msg) CHECK(fabs((double) (a) - (double) (b)) <= (tol), msg)

int main(void) {
    printf("test_units (host build of firmware/src/units.h, pole_pairs=%d)\n", BLDC_POLE_PAIRS);

    for (float rpm = 0.0f; rpm <= 3000.0f; rpm += 250.0f) {
        CHECK_NEAR(rad_s_to_rpm(rpm_to_rad_s(rpm)), rpm, 1e-3, "rpm<->rad/s round-trip");
    }
    CHECK_NEAR(rpm_to_rad_s(60.0f), 2.0f * BLDC_PI, 1e-4, "60 RPM == 2*pi rad/s");

    CHECK(hall_sector_dt_to_rpm(0.0f) == 0.0f, "dt=0 guarded");
    CHECK(hall_sector_dt_to_rpm(-1e-3f) == 0.0f, "dt<0 guarded");
    CHECK(hall_count_to_rpm(10, 0.0f) == 0.0f, "window=0 guarded");

    /* 1 ms between sector edges -> known RPM */
    float expected = (1000.0f / (6.0f * (float) BLDC_POLE_PAIRS)) * 60.0f;
    CHECK_NEAR(hall_sector_dt_to_rpm(1e-3f), expected, 1e-2, "sector dt known value");

    /* count method and dt method agree at a fixed cadence */
    float dt = 400e-6f;
    float window = 0.05f;
    uint32_t edges = (uint32_t) (window / dt + 0.5f);
    CHECK_NEAR(hall_count_to_rpm(edges, window), hall_sector_dt_to_rpm(dt), 1e-1,
               "count method matches dt method");

    /* round-trip across the operating range */
    for (float rpm = 500.0f; rpm <= 3000.0f; rpm += 500.0f) {
        float sector_rate = (rpm / 60.0f) * (float) BLDC_POLE_PAIRS * 6.0f;
        CHECK_NEAR(hall_sector_dt_to_rpm(1.0f / sector_rate), rpm, 1e-1, "range round-trip");
    }

    CHECK_NEAR(clampf(5.0f, 0.0f, 1.0f), 1.0f, 0.0, "clampf high");
    CHECK_NEAR(clampf(-5.0f, 0.0f, 1.0f), 0.0f, 0.0, "clampf low");
    CHECK_NEAR(clampf(0.5f, 0.0f, 1.0f), 0.5f, 0.0, "clampf passthrough");

    printf("%d/%d checks passed\n", g_total - g_fail, g_total);
    return g_fail == 0 ? 0 : 1;
}
