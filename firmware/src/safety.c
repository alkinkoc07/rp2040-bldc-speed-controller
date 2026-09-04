#include "safety.h"

#include "config.h"

static uint16_t s_faults;
static uint32_t s_below_stall_since_ms;
static bool s_below_stall_active;

void safety_init(void) {
    s_faults = FAULT_NONE;
    s_below_stall_since_ms = 0;
    s_below_stall_active = false;
}

uint16_t safety_update(const safety_inputs_t *in, uint32_t now_ms) {
    /* Overspeed — hard limit regardless of command. */
    if (in->speed_rpm > OVERSPEED_RPM) {
        s_faults |= FAULT_OVERSPEED;
    }

    /* Stall — commanded to run but speed stays below STALL_MIN_RPM for
     * longer than STALL_TIMEOUT_MS. */
    if (in->commanded_run && in->speed_rpm < STALL_MIN_RPM) {
        if (!s_below_stall_active) {
            s_below_stall_active = true;
            s_below_stall_since_ms = now_ms;
        } else if ((now_ms - s_below_stall_since_ms) >= STALL_TIMEOUT_MS) {
            s_faults |= FAULT_STALL;
        }
    } else {
        s_below_stall_active = false;
    }

    /* Hall sensor plausibility. */
    if (in->hall_invalid_count >= (uint32_t) HALL_INVALID_STATE_LIMIT) {
        s_faults |= FAULT_HALL_INVALID;
    }

    /* Loop timing. */
    if (in->loop_overrun) {
        s_faults |= FAULT_LOOP_OVERRUN;
    }

    /* Optional analog protection. */
#if USE_ANALOG_PROTECTION
    if (in->bus_voltage_v >= 0.0f) {
        if (in->bus_voltage_v < VBUS_MIN_V) {
            s_faults |= FAULT_BUS_UV;
        }
        if (in->bus_voltage_v > VBUS_MAX_V) {
            s_faults |= FAULT_BUS_OV;
        }
    }
    if (in->bus_current_a >= 0.0f && in->bus_current_a > IBUS_MAX_A) {
        s_faults |= FAULT_OVERCURRENT;
    }
#else
    (void) in->bus_voltage_v;
    (void) in->bus_current_a;
#endif

    return s_faults;
}

uint16_t safety_faults(void) {
    return s_faults;
}

bool safety_tripped(void) {
    return s_faults != FAULT_NONE;
}

bool safety_clear(const safety_inputs_t *in) {
    /* Refuse to clear while a hard condition is still present. */
    if (in->speed_rpm > OVERSPEED_RPM) {
        return false;
    }
    if (in->hall_invalid_count >= (uint32_t) HALL_INVALID_STATE_LIMIT) {
        return false;
    }
#if USE_ANALOG_PROTECTION
    if (in->bus_voltage_v >= 0.0f &&
        (in->bus_voltage_v < VBUS_MIN_V || in->bus_voltage_v > VBUS_MAX_V)) {
        return false;
    }
#endif
    s_faults = FAULT_NONE;
    s_below_stall_active = false;
    return true;
}
