/* hall.h — Hall-sensor sampling and speed estimation.
 *
 * A repeating timer samples the three Hall lines at HALL_SAMPLE_HZ (20 kHz),
 * debounces them, detects commutation-sector transitions, timestamps each
 * transition with time_us_64(), and maintains a filtered speed estimate.
 *
 * The 20 kHz task is intentionally small and allocation-free so it can run
 * from a timer IRQ (on core 1 — see main.c).
 */
#ifndef BLDC_HALL_H
#define BLDC_HALL_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t raw_code;       /* last raw 3-bit Hall reading            */
    uint8_t stable_code;    /* debounced 3-bit Hall reading           */
    int8_t direction;       /* +1 / -1 inferred from sector order, 0 = unknown */
    uint32_t sector_edges;  /* monotonic count of valid sector transitions */
    uint32_t invalid_count; /* consecutive illegal (000/111) reads    */
    float speed_rpm;        /* filtered mechanical speed estimate      */
    bool timed_out;         /* true when no edge seen within the timeout */
} hall_state_t;

/* Configure the Hall GPIOs with pull-ups and reset the state. main.c starts the timer. */
void hall_init(void);

/* 20 kHz service routine. Call from the HALL_SAMPLE_HZ timer callback. */
void hall_service(void);

/* Snapshot of the current Hall state (safe to call from the control loop). */
void hall_get(hall_state_t *out);

/* Number of samples taken so far. Core 0 uses this to check that core 1 is alive. */
uint32_t hall_sample_count(void);

/* True when the latest debounced code is legal (not 000 / 111). */
bool hall_code_ok(void);

/* Convenience accessors. */
uint8_t hall_get_state(void);
float hall_get_speed_rpm(void);
int8_t hall_get_direction(void);

#endif /* BLDC_HALL_H */
