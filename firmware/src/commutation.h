/* commutation.h — six-step (120-degree) trapezoidal commutation table.
 *
 * Pure C: maps a 3-bit Hall code to which half-bridge each phase should use.
 * Host-testable (no Pico SDK).
 */
#ifndef BLDC_COMMUTATION_H
#define BLDC_COMMUTATION_H

#include <stdbool.h>
#include <stdint.h>

/* Per-phase drive intent for one commutation sector.
 *   +1 : high-side switch is PWM-modulated (source current into this phase)
 *   -1 : low-side switch is held on           (sink current from this phase)
 *    0 : both switches off                    (phase floating / back-EMF sense)
 */
typedef struct {
    int8_t a;
    int8_t b;
    int8_t c;
} phase_drive_t;

/* Direction: +1 forward, -1 reverse. */
#define BLDC_DIR_FORWARD (+1)
#define BLDC_DIR_REVERSE (-1)

/* True when the Hall code is one of the six valid states (not 000 / 111). */
bool commutation_hall_valid(uint8_t hall_code);

/* Look up the phase drive pattern for a Hall code and direction.
 * Returns an all-zero pattern (safe coast) for an invalid Hall code. */
phase_drive_t commutation_lookup(uint8_t hall_code, int dir);

/* Coast pattern: every switch off. */
phase_drive_t commutation_coast(void);

#endif /* BLDC_COMMUTATION_H */
