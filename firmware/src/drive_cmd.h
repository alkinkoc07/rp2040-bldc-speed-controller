/* drive_cmd.h — drive command passed from core 0 to core 1.
 *
 * Packed into one 32-bit word so that core 1 can never read half of an old
 * command and half of a new one. Pure C, host-testable.
 */
#ifndef BLDC_DRIVE_CMD_H
#define BLDC_DRIVE_CMD_H

#include <stdint.h>

#include "commutation.h"

typedef enum { DRIVE_COAST = 0, DRIVE_ALIGN = 1, DRIVE_RUN = 2 } drive_mode_t;

/* Layout: bits 0-1 mode, bit 2 reverse, bits 16-31 duty (65535 == 1.0). */
static inline uint32_t drive_cmd_pack(drive_mode_t mode, int dir, float duty) {
    if (!(duty > 0.0f)) {
        duty = 0.0f; /* also catches NaN */
    } else if (duty > 1.0f) {
        duty = 1.0f;
    }
    const uint32_t q16 = (uint32_t) (duty * 65535.0f + 0.5f);
    return (uint32_t) mode | ((dir == BLDC_DIR_REVERSE) ? 4u : 0u) | (q16 << 16);
}

static inline drive_mode_t drive_cmd_mode(uint32_t cmd) {
    return (drive_mode_t) (cmd & 3u);
}

static inline int drive_cmd_dir(uint32_t cmd) {
    return (cmd & 4u) ? BLDC_DIR_REVERSE : BLDC_DIR_FORWARD;
}

/* High-side compare level for a slice with the given wrap. */
static inline uint16_t drive_cmd_level(uint32_t cmd, uint16_t wrap) {
    return (uint16_t) (((cmd >> 16) * (uint32_t) wrap + 32767u) / 65535u);
}

#endif /* BLDC_DRIVE_CMD_H */
