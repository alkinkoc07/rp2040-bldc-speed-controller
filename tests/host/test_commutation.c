/* Host build of firmware/src/commutation.c — no Pico SDK required. */
#include <stdio.h>

#include "../../firmware/src/commutation.c"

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

static int nonzero_phases(phase_drive_t d) {
    return (d.a != 0) + (d.b != 0) + (d.c != 0);
}

int main(void) {
    printf("test_commutation (host build of firmware/src/commutation.c)\n");

    /* 000 and 111 are illegal. */
    CHECK(!commutation_hall_valid(0x00), "000 invalid");
    CHECK(!commutation_hall_valid(0x07), "111 invalid");
    for (uint8_t c = 1; c <= 6; c++) {
        CHECK(commutation_hall_valid(c), "1..6 valid");
    }

    /* Illegal codes coast. */
    CHECK(nonzero_phases(commutation_lookup(0x00, BLDC_DIR_FORWARD)) == 0, "000 -> coast");
    CHECK(nonzero_phases(commutation_lookup(0x07, BLDC_DIR_FORWARD)) == 0, "111 -> coast");

    /* Every valid sector energises exactly two phases (one sourced, one sunk),
     * one phase floating — the defining property of 120-degree commutation. */
    for (uint8_t c = 1; c <= 6; c++) {
        phase_drive_t d = commutation_lookup(c, BLDC_DIR_FORWARD);
        CHECK(nonzero_phases(d) == 2, "two phases active per sector");
        int sum = d.a + d.b + d.c;
        CHECK(sum == 0, "one +1 and one -1 per sector");
    }

    /* Reverse is the exact negation of forward. */
    for (uint8_t c = 1; c <= 6; c++) {
        phase_drive_t f = commutation_lookup(c, BLDC_DIR_FORWARD);
        phase_drive_t r = commutation_lookup(c, BLDC_DIR_REVERSE);
        CHECK(f.a == -r.a && f.b == -r.b && f.c == -r.c, "reverse negates forward");
    }

    /* Walking the forward Hall sequence must visit six distinct patterns. */
    const uint8_t seq[6] = {0b101, 0b100, 0b110, 0b010, 0b011, 0b001};
    int distinct = 0;
    for (int i = 0; i < 6; i++) {
        phase_drive_t di = commutation_lookup(seq[i], BLDC_DIR_FORWARD);
        int dup = 0;
        for (int j = 0; j < i; j++) {
            phase_drive_t dj = commutation_lookup(seq[j], BLDC_DIR_FORWARD);
            if (di.a == dj.a && di.b == dj.b && di.c == dj.c) {
                dup = 1;
            }
        }
        if (!dup) {
            distinct++;
        }
    }
    CHECK(distinct == 6, "six distinct commutation patterns");

    printf("%d/%d checks passed\n", g_total - g_fail, g_total);
    return g_fail == 0 ? 0 : 1;
}
