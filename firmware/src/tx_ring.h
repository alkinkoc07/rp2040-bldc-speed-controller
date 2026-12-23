/* tx_ring.h — byte queue for UART telemetry (pure C, host-testable).
 *
 * The RP2040 UART FIFO holds only 32 bytes, less than one telemetry row. Rows
 * are queued here and moved to the FIFO as space frees up. A row is stored
 * whole or dropped whole, never truncated. Single context only: the caller
 * must push and pop from the same loop.
 */
#ifndef TX_RING_H
#define TX_RING_H

#include <stdbool.h>
#include <stdint.h>

#define TX_RING_SIZE 512u /* power of two */

typedef struct {
    char buf[TX_RING_SIZE];
    uint32_t head; /* total bytes pushed */
    uint32_t tail; /* total bytes popped */
} tx_ring_t;

static inline bool tx_ring_push(tx_ring_t *r, const char *data, uint32_t len) {
    if (len > TX_RING_SIZE - (r->head - r->tail)) {
        return false;
    }
    for (uint32_t i = 0; i < len; i++) {
        r->buf[(r->head + i) % TX_RING_SIZE] = data[i];
    }
    r->head += len;
    return true;
}

static inline bool tx_ring_pop(tx_ring_t *r, char *out) {
    if (r->head == r->tail) {
        return false;
    }
    *out = r->buf[r->tail % TX_RING_SIZE];
    r->tail++;
    return true;
}

#endif /* TX_RING_H */
