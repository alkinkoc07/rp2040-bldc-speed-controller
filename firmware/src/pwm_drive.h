/* pwm_drive.h — 3-phase complementary PWM for a MOSFET inverter (RP2040 PWM).
 *
 * Each phase half-bridge uses one PWM slice:
 *   channel A -> high-side gate
 *   channel B -> low-side gate, output polarity inverted (complementary)
 *
 * The RP2040 PWM block has no hardware dead-time generator. This driver runs
 * the slices in phase-correct (centre-aligned) mode and shortens the
 * high-side pulse symmetrically by PWM_DEADTIME_COUNTS so that a both-off
 * window exists on each switching edge. A gate driver with its own dead-time
 * is still strongly recommended (see docs/safety.md).
 *
 * NONE of this has been validated on hardware by the author.
 */
#ifndef BLDC_PWM_DRIVE_H
#define BLDC_PWM_DRIVE_H

#include <stdbool.h>

#include "commutation.h"

/* Configure GPIOs, slices, wrap value, phase-correct mode and polarity.
 * Leaves the inverter in the coast state with the gate-enable line inactive. */
void pwm_drive_init(void);

/* Master output enable. When disabled every gate is driven low and the
 * external gate-enable pin is de-asserted. */
void pwm_drive_enable(bool enable);
bool pwm_drive_is_enabled(void);

/* Apply a commutation pattern at the given duty (0.0 .. PWM_MAX_DUTY).
 * `duty` is clamped to [PWM_MIN_DUTY, PWM_MAX_DUTY]. Phases marked 0 in the
 * pattern are tri-stated (both gates off). Has no effect while disabled. */
void pwm_drive_apply(phase_drive_t pattern, float duty);

/* Immediately tri-state all six switches (freewheel through body diodes). */
void pwm_drive_coast(void);

/* Hold all three low-side switches on (dynamic brake). Use with care: this
 * can pass large currents. Disabled unless BLDC_ALLOW_BRAKE is defined. */
void pwm_drive_brake(void);

#endif /* BLDC_PWM_DRIVE_H */
