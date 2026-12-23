/* Host stand-in for the Pico SDK time call used by hall.c. */
#ifndef STUB_PICO_STDLIB_H
#define STUB_PICO_STDLIB_H

#include <stdint.h>

extern uint64_t g_time_us;

static inline uint64_t time_us_64(void) {
    return g_time_us;
}

#endif /* STUB_PICO_STDLIB_H */
