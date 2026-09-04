/* Host build of firmware/src/pid.c — no Pico SDK required.
 * Compile with: make -C tests/host   (or see Makefile)
 *
 * Kept in lock-step with tests/test_pid_reference.py so the C and Python
 * implementations are held to the same behaviour.
 */
#include <math.h>
#include <stdio.h>

#include "../../firmware/src/pid.c"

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

static const float WIDE = 1.0e9f;

static void test_output_clamped(void) {
    pid_t p;
    pid_init(&p, 10.0f, 0.1f, 0.0f, 1e-3f);
    pid_set_output_limits(&p, 0.0f, 0.95f);

    float sp[] = {3000, 0, 1500, 5000};
    float mv[] = {0, 3000, 1500, -1000};
    for (int i = 0; i < 4; i++) {
        float out = pid_update(&p, sp[i], mv[i], -1.0f);
        CHECK(out >= 0.0f && out <= 0.95f, "output within [0, 0.95]");
    }
}

static void test_negative_limit(void) {
    pid_t p;
    pid_init(&p, 1.0f, 0.0f, 0.0f, 1e-3f);
    pid_set_output_limits(&p, -0.5f, 0.5f);
    CHECK_NEAR(pid_update(&p, 0.0f, 1000.0f, -1.0f), -0.5f, 1e-6, "clamps to negative limit");
}

static void test_integrator_hard_clamp_isolated(void) {
    pid_t p;
    pid_init(&p, 0.0f, 1.0f, 0.0f, 1e-3f);
    pid_set_output_limits(&p, 0.0f, WIDE);
    pid_set_integrator_limits(&p, 0.0f, 0.30f);
    for (int i = 0; i < 2000; i++) {
        pid_update(&p, 100.0f, 0.0f, -1.0f);
    }
    CHECK_NEAR(p.integ, 0.30f, 1e-6, "integ pinned at explicit clamp");
    CHECK_NEAR(pid_update(&p, 100.0f, 0.0f, -1.0f), 0.30f, 1e-6, "output == clamped integ");
}

static void test_conditional_anti_windup(void) {
    pid_t p;
    pid_init(&p, 0.0f, 0.05f, 0.0f, 1e-3f);
    pid_set_output_limits(&p, 0.0f, 0.30f);
    pid_set_integrator_limits(&p, 0.0f, 1.0f);
    for (int i = 0; i < 4000; i++) {
        pid_update(&p, 100.0f, 0.0f, -1.0f);
    }
    CHECK(p.integ > 0.25f && p.integ < 0.35f, "integ stops near out_max, not at i_max=1.0");

    int recovered = -1;
    for (int k = 0; k < 20; k++) {
        if (pid_update(&p, 0.0f, 100.0f, -1.0f) < 0.30f) {
            recovered = k;
            break;
        }
    }
    CHECK(recovered >= 0 && recovered <= 1, "output leaves saturation within 1 step");
}

static void test_integration_pauses_when_p_saturates(void) {
    pid_t p;
    pid_init(&p, 0.01f, 0.1f, 0.0f, 1e-3f);
    pid_set_output_limits(&p, 0.0f, 1.0f);
    for (int i = 0; i < 50; i++) {
        pid_update(&p, 3000.0f, 0.0f, -1.0f); /* p_term = 30 >> out_max */
    }
    CHECK(p.integ == 0.0f, "integrator frozen while proportional term saturates output");
}

static void test_no_setpoint_kick(void) {
    pid_t p;
    pid_init(&p, 0.0f, 0.0f, 1.0f, 1e-3f);
    pid_set_output_limits(&p, -WIDE, WIDE);
    pid_update(&p, 0.0f, 0.0f, -1.0f);
    CHECK_NEAR(pid_update(&p, 1000.0f, 0.0f, -1.0f), 0.0f, 1e-9,
               "no derivative kick on setpoint step");
}

static void test_derivative_filter_attenuates(void) {
    pid_t a, b;
    pid_init(&a, 0.0f, 0.0f, 1.0f, 1e-3f);
    pid_init(&b, 0.0f, 0.0f, 1.0f, 1e-3f);
    pid_set_output_limits(&a, -WIDE, WIDE);
    pid_set_output_limits(&b, -WIDE, WIDE);
    pid_set_derivative_filter(&a, 1.0f);
    pid_set_derivative_filter(&b, 0.1f);
    pid_update(&a, 0.0f, 0.0f, -1.0f);
    pid_update(&b, 0.0f, 0.0f, -1.0f);
    float da = fabsf(pid_update(&a, 0.0f, 10.0f, -1.0f));
    float db = fabsf(pid_update(&b, 0.0f, 10.0f, -1.0f));
    CHECK(db < da, "low d_lpf_alpha attenuates the derivative term");
}

static void test_reset(void) {
    pid_t p;
    pid_init(&p, 0.0f, 0.1f, 0.0f, 1e-3f);
    pid_set_output_limits(&p, 0.0f, WIDE);
    for (int i = 0; i < 20; i++) {
        pid_update(&p, 1000.0f, 0.0f, -1.0f);
    }
    CHECK(p.integ > 0.0f, "integrator accumulated");
    pid_reset(&p);
    CHECK(p.integ == 0.0f && p.d_filt == 0.0f && !p.initialised, "reset clears state");
    CHECK(p.ki == 0.1f, "reset keeps gains");
}

static void test_dt_actual_override(void) {
    pid_t p;
    pid_init(&p, 0.0f, 1.0f, 0.0f, 1e-3f);
    pid_set_output_limits(&p, -WIDE, WIDE);
    pid_update(&p, 10.0f, 0.0f, 0.5f);
    CHECK_NEAR(p.integ, 5.0f, 1e-6, "dt_actual overrides nominal dt");
}

int main(void) {
    printf("test_pid (host build of firmware/src/pid.c)\n");
    test_output_clamped();
    test_negative_limit();
    test_integrator_hard_clamp_isolated();
    test_conditional_anti_windup();
    test_integration_pauses_when_p_saturates();
    test_no_setpoint_kick();
    test_derivative_filter_attenuates();
    test_reset();
    test_dt_actual_override();
    printf("%d/%d checks passed\n", g_total - g_fail, g_total);
    return g_fail == 0 ? 0 : 1;
}
