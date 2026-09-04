#include "commutation.h"

/* ---------------------------------------------------------------------------
 * Canonical 120-degree Hall commutation table.
 *
 * Index = Hall code = (C << 2) | (B << 1) | A, i.e. Hall A is bit 0.
 * Codes 0 (000) and 7 (111) are illegal (all-low / all-high) and map to coast.
 *
 * [[PLACEHOLDER]] — the mapping between Hall code and phase energisation is
 * SPECIFIC TO A MOTOR (sensor placement, winding order, magnet polarity).
 * Verify on the bench with a slow open-loop spin while logging
 * hall_get_state(); re-order this table until the rotor turns smoothly in
 * the commanded direction and current draw is minimised.
 *
 * Forward sequence used here: 5 -> 4 -> 6 -> 2 -> 3 -> 1 -> (5).
 * ------------------------------------------------------------------------- */
static const phase_drive_t k_fwd_table[8] = {
    /* 0 000 */ {0, 0, 0},   /* illegal -> coast                */
    /* 1 001 */ {0, -1, +1}, /* C high-side PWM, B low-side on   */
    /* 2 010 */ {-1, +1, 0}, /* B high-side PWM, A low-side on   */
    /* 3 011 */ {-1, 0, +1}, /* C high-side PWM, A low-side on   */
    /* 4 100 */ {+1, 0, -1}, /* A high-side PWM, C low-side on   */
    /* 5 101 */ {+1, -1, 0}, /* A high-side PWM, B low-side on   */
    /* 6 110 */ {0, +1, -1}, /* B high-side PWM, C low-side on   */
    /* 7 111 */ {0, 0, 0},   /* illegal -> coast                */
};

bool commutation_hall_valid(uint8_t hall_code) {
    hall_code &= 0x07u;
    return hall_code != 0x00u && hall_code != 0x07u;
}

phase_drive_t commutation_coast(void) {
    phase_drive_t z = {0, 0, 0};
    return z;
}

phase_drive_t commutation_lookup(uint8_t hall_code, int dir) {
    hall_code &= 0x07u;
    if (!commutation_hall_valid(hall_code)) {
        return commutation_coast();
    }

    phase_drive_t d = k_fwd_table[hall_code];
    if (dir == BLDC_DIR_REVERSE) {
        d.a = (int8_t) -d.a;
        d.b = (int8_t) -d.b;
        d.c = (int8_t) -d.c;
    }
    return d;
}
