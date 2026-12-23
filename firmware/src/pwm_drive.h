/* pwm_drive.h — 3-phase complementary PWM for a MOSFET inverter (RP2040 PWM).
 *
 * Each phase half-bridge uses one PWM slice:
 *   channel A -> high-side gate
 *   channel B -> low-side gate, output polarity inverted (complementary)
 *
 * The RP2040 PWM block has no hardware dead-time generator. This driver runs
 * the slices in phase-correct (centre-aligned) mode and gives the high side a
 * compare level PWM_DEADTIME_COUNTS below the low side's, so both switches are
 * off for that long at each switching edge (see pwm_phase.h). A gate driver with its own dead-time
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

/* Compare value that corresponds to 100 % duty. */
uint16_t pwm_drive_wrap(void);

/* Master output enable. Drives the external gate-enable pin at once, and may be
 * called from either core. While disabled, pwm_drive_apply() coasts. */
void pwm_drive_enable(bool enable);
bool pwm_drive_is_enabled(void);

/* Apply a commutation pattern with the given high-side level (0 .. wrap).
 * Phases marked 0 in the pattern are floated (both gates off). A phase that
 * reverses is held off briefly first, so call this at a steady rate.
 *
 * pwm_drive_apply(), _coast() and _brake() must all be called from one core. */
void pwm_drive_apply(phase_drive_t pattern, uint16_t level);

/* Immediately turn off all six switches (freewheel through body diodes). */
void pwm_drive_coast(void);

/* Hold all three low-side switches on (dynamic brake). Use with care: this
 * can pass large currents. Disabled unless BLDC_ALLOW_BRAKE is defined. */
void pwm_drive_brake(void);

#endif /* BLDC_PWM_DRIVE_H */
