/* Host stand-in for the Pico SDK GPIO calls used by hall.c. */
#ifndef STUB_HARDWARE_GPIO_H
#define STUB_HARDWARE_GPIO_H

#include <stdint.h>

typedef unsigned int uint;
#define GPIO_IN 0

extern uint32_t g_gpio_levels;

static inline void gpio_init(uint pin) {
    (void) pin;
}
static inline void gpio_set_dir(uint pin, int out) {
    (void) pin;
    (void) out;
}
static inline void gpio_pull_up(uint pin) {
    (void) pin;
}
static inline uint32_t gpio_get_all(void) {
    return g_gpio_levels;
}

#endif /* STUB_HARDWARE_GPIO_H */
