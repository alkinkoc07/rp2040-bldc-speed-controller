/* Host test of firmware/src/hall.c with a simulated rotor (SDK calls stubbed).
 *
 * Checks that the 20 kHz service can follow the Hall sectors across the speed
 * range, so commutation keeps up at 3000 RPM.
 */
#include <math.h>
#include <stdbool.h>
#include <stdio.h>

#include "../../firmware/src/commutation.c"
#include "../../firmware/src/hall.c"

uint32_t g_gpio_levels;
uint64_t g_time_us;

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

static void set_hall(uint8_t code) {
    g_gpio_levels = ((uint32_t) (code & 1u) << PIN_HALL_A) |
                    ((uint32_t) ((code >> 1) & 1u) << PIN_HALL_B) |
                    ((uint32_t) ((code >> 2) & 1u) << PIN_HALL_C);
}

static void sample(void) {
    g_time_us += 1000000u / HALL_SAMPLE_HZ;
    hall_service();
}

static void run_at(float rpm) {
    const double sector_us = 1.0e6 / (rpm / 60.0 * BLDC_POLE_PAIRS * BLDC_HALL_SECTORS_PER_EREV);
    g_time_us = 0;
    set_hall(k_fwd_seq[0]);
    hall_init();

    long sectors_seen = 0;
    long last_sector = 0;
    double worst_lag_us = 0.0;
    double speed_sum = 0.0;
    long n = 0;
    while (g_time_us < 1000000u) {
        const long sector = (long) ((double) (g_time_us + 50u) / sector_us);
        set_hall(k_fwd_seq[sector % 6]);
        sample();
        if (sector != last_sector && hall_get_state() == k_fwd_seq[sector % 6]) {
            const double lag = (double) g_time_us - (double) sector * sector_us;
            if (lag > worst_lag_us) {
                worst_lag_us = lag;
            }
            sectors_seen += sector - last_sector == 1;
            last_sector = sector;
        }
        if (g_time_us > 500000u) {
            speed_sum += hall_get_speed_rpm();
            n++;
        }
    }
    const double mean = speed_sum / (double) n;
    printf("  %.0f RPM: sector %.0f us, worst commutation lag %.0f us, mean estimate %.0f RPM\n",
           (double) rpm, sector_us, worst_lag_us, mean);
    CHECK(sectors_seen >= last_sector - 1, "no sector skipped");
    CHECK(worst_lag_us <= 101.0, "new sector seen within two samples");
    CHECK(fabs(mean - (double) rpm) < 0.03 * (double) rpm, "mean speed within 3 %");
    CHECK(hall_get_direction() == BLDC_DIR_FORWARD, "direction");
}

int main(void) {
    printf("test_hall (host build of firmware/src/hall.c)\n");
    run_at(SPEED_MIN_RPM);
    run_at(1500.0f);
    run_at(SPEED_MAX_RPM);

    /* An illegal code is reported once debounced, and clears on a legal one. */
    set_hall(0x7);
    sample();
    sample();
    CHECK(!hall_code_ok(), "111 reported");
    set_hall(k_fwd_seq[0]);
    sample();
    sample();
    CHECK(hall_code_ok(), "legal code accepted again");

    /* A stopped rotor decays to zero speed. */
    for (int i = 0; i < 4000; i++) {
        sample();
    }
    CHECK(hall_get_speed_rpm() < 1.0f, "speed decays when stopped");

    printf("%d/%d checks passed\n", g_total - g_fail, g_total);
    return g_fail == 0 ? 0 : 1;
}
