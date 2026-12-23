/* Host build of firmware/src/safety.c — no Pico SDK required. */
#include <stdio.h>

#include "../../firmware/src/safety.c"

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

static safety_inputs_t healthy(void) {
    safety_inputs_t in = {.speed_rpm = 1500.0f,
                          .commanded_run = true,
                          .bus_voltage_v = -1.0f,
                          .bus_current_a = -1.0f};
    return in;
}

int main(void) {
    printf("test_safety (host build of firmware/src/safety.c)\n");
    const safety_inputs_t ok = healthy();

    safety_init();
    CHECK(safety_update(&ok, 0) == FAULT_NONE, "healthy");

    /* Overspeed latches after the cause has gone, until cleared. */
    safety_inputs_t in = healthy();
    in.speed_rpm = OVERSPEED_RPM + 1.0f;
    CHECK(safety_update(&in, 1) == FAULT_OVERSPEED, "overspeed");
    CHECK(!safety_clear(&in), "cannot clear while still overspeed");
    CHECK(safety_update(&ok, 2) == FAULT_OVERSPEED, "stays latched");
    CHECK(safety_clear(&ok) && !safety_tripped(), "clears when healthy");

    /* Stall needs the full timeout, and only while running. */
    in = healthy();
    in.speed_rpm = 0.0f;
    CHECK(safety_update(&in, 1000) == FAULT_NONE, "stall timer starts");
    CHECK(safety_update(&in, 1000 + STALL_TIMEOUT_MS - 1) == FAULT_NONE, "not yet");
    CHECK(safety_update(&in, 1000 + STALL_TIMEOUT_MS) == FAULT_STALL, "stall");
    safety_init();
    in.commanded_run = false;
    CHECK(safety_update(&in, 0) == FAULT_NONE, "stopped is not a stall");
    CHECK(safety_update(&in, 10000) == FAULT_NONE, "stopped is still not a stall");

    in = healthy();
    in.hall_invalid_count = HALL_INVALID_STATE_LIMIT;
    CHECK(safety_update(&in, 0) == FAULT_HALL_INVALID, "invalid Hall");

    safety_init();
    in = healthy();
    in.loop_overrun = true;
    CHECK(safety_update(&in, 0) == FAULT_LOOP_OVERRUN, "loop overrun");

    printf("%d/%d checks passed\n", g_total - g_fail, g_total);
    return g_fail == 0 ? 0 : 1;
}
