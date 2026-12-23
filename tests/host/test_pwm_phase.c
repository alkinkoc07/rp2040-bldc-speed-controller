/* Host test of firmware/src/pwm_phase.h and drive_cmd.h — no Pico SDK required.
 *
 * Steps a model of one RP2040 PWM slice, one count at a time, and checks that
 * the two switches of a leg are never on together.
 */
#include <stdio.h>
#include <stdlib.h>

#include "../../firmware/src/drive_cmd.h"
#include "../../firmware/src/pwm_phase.h"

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

#define WRAP       2500u
#define DEADTIME   125u
#define MIN_OFF_US 80u
#define TICKS_US   125u

/* Phase-correct slice: counter 0 -> WRAP -> 0, compare values latched at 0. */
typedef struct {
    uint32_t pos; /* 0 .. 2*WRAP-1 */
    uint16_t hs, ls;
    pwm_phase_out_t next;
} slice_t;

static void slice_tick(slice_t *s, int *hs_on, int *ls_on) {
    if (s->pos == 0) {
        s->hs = s->next.cc_hs;
        s->ls = s->next.cc_ls;
    }
    const uint32_t ctr = (s->pos <= WRAP) ? s->pos : 2u * WRAP - s->pos;
    /* `drive` models the pin override, which acts at once. */
    *hs_on = s->next.drive && ctr < s->hs;
    *ls_on = s->next.drive && ctr >= s->ls;
    s->pos = (s->pos + 1u) % (2u * WRAP);
}

/* Run one leg with a new command every 50 us. Returns the number of counts with
 * both switches on, and the shortest gap between one switch and the other. */
static long run_leg(int steps, int random_intent, uint16_t fixed_level, long *min_gap) {
    slice_t s = {0};
    s.next = pwm_phase_off(WRAP);
    pwm_phase_t p = {0, 0};
    uint32_t now_us = 1000;
    long overlap = 0;
    int last = 0; /* +1 high side was last on, -1 low side */
    long gap = 0;
    int intent = 1;
    *min_gap = 1000000;

    for (int k = 0; k < steps; k++) {
        uint16_t level = fixed_level;
        if (random_intent) {
            if (rand() % 4 == 0) {
                intent = rand() % 3 - 1;
            }
            level = (uint16_t) (rand() % (WRAP + 1));
        }
        s.next = pwm_phase_step(&p, intent, level, WRAP, DEADTIME, now_us, MIN_OFF_US);
        for (uint32_t i = 0; i < 50u * TICKS_US; i++) {
            int hs, ls;
            slice_tick(&s, &hs, &ls);
            overlap += hs && ls;
            const int on = hs ? 1 : (ls ? -1 : 0);
            if (on == 0) {
                gap++;
            } else {
                if (last != 0 && on != last && gap < *min_gap) {
                    *min_gap = gap;
                }
                last = on;
                gap = 0;
            }
        }
        now_us += 50;
    }
    return overlap;
}

int main(void) {
    printf("test_pwm_phase (host build of firmware/src/pwm_phase.h, drive_cmd.h)\n");
    long gap;

    /* Steady PWM: no overlap, and at least one dead-time at every edge. */
    const uint16_t levels[] = {0, 1, DEADTIME, DEADTIME + 1, 1250, 2375, WRAP};
    for (unsigned i = 0; i < sizeof(levels) / sizeof(levels[0]); i++) {
        CHECK(run_leg(40, 0, levels[i], &gap) == 0, "steady PWM never overlaps");
        CHECK(gap >= (long) DEADTIME - 1, "dead-time present at each edge");
    }

    /* Random commands, including direct +1 <-> -1 reversals. */
    srand(1);
    CHECK(run_leg(4000, 1, 0, &gap) == 0, "random commands never overlap");
    CHECK(gap >= (long) DEADTIME - 1, "dead-time present for random commands");

    /* Off is immediate, and turning back on waits. */
    pwm_phase_t p = {1, 0};
    CHECK(!pwm_phase_step(&p, 0, 1000, WRAP, DEADTIME, 500, MIN_OFF_US).drive, "off at once");
    CHECK(!pwm_phase_step(&p, 1, 1000, WRAP, DEADTIME, 550, MIN_OFF_US).drive, "held off");
    CHECK(pwm_phase_step(&p, 1, 1000, WRAP, DEADTIME, 600, MIN_OFF_US).drive, "then on");

    /* Command word round trip. */
    uint32_t c = drive_cmd_pack(DRIVE_RUN, BLDC_DIR_REVERSE, 0.5f);
    CHECK(drive_cmd_mode(c) == DRIVE_RUN, "mode");
    CHECK(drive_cmd_dir(c) == BLDC_DIR_REVERSE, "direction");
    CHECK(drive_cmd_level(c, WRAP) == 1250, "50 % duty -> half of wrap");
    CHECK(drive_cmd_level(drive_cmd_pack(DRIVE_RUN, 1, 2.0f), WRAP) == WRAP, "duty clamps at 1");
    CHECK(drive_cmd_level(drive_cmd_pack(DRIVE_RUN, 1, -1.0f), WRAP) == 0, "duty clamps at 0");
    CHECK(drive_cmd_mode(0) == DRIVE_COAST, "zero word is coast");

    printf("%d/%d checks passed\n", g_total - g_fail, g_total);
    return g_fail == 0 ? 0 : 1;
}
