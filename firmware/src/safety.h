/* safety.h — latching fault supervisor.
 *
 * The control loop calls safety_update() once per tick with the latest
 * measurements. Any tripped fault latches until safety_clear() is called
 * (which main.c only permits from the IDLE state). While any fault is
 * latched, main.c coasts the inverter and refuses to run.
 *
 * This is defensive firmware logic only. It is NOT a substitute for
 * hardware protection (fuse, desat detection, current limit, e-stop).
 */
#ifndef BLDC_SAFETY_H
#define BLDC_SAFETY_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    FAULT_NONE = 0u,
    FAULT_OVERSPEED = 1u << 0,
    FAULT_STALL = 1u << 1,
    FAULT_HALL_INVALID = 1u << 2,
    FAULT_BUS_UV = 1u << 3,
    FAULT_BUS_OV = 1u << 4,
    FAULT_OVERCURRENT = 1u << 5,
    FAULT_LOOP_OVERRUN = 1u << 6,
} fault_bit_t;

typedef struct {
    float speed_rpm;
    bool commanded_run; /* controller currently wants the motor to spin */
    uint32_t hall_invalid_count;
    float bus_voltage_v; /* pass < 0 when not sensed */
    float bus_current_a; /* pass < 0 when not sensed */
    bool loop_overrun;   /* control tick missed its deadline */
} safety_inputs_t;

void safety_init(void);

/* Returns the full latched fault bitfield (0 == healthy). */
uint16_t safety_update(const safety_inputs_t *in, uint32_t now_ms);

uint16_t safety_faults(void);
bool safety_tripped(void);

/* Clears latched faults. Returns false if inputs still indicate a fault. */
bool safety_clear(const safety_inputs_t *in);

#endif /* BLDC_SAFETY_H */
