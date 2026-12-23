/* Host test of firmware/src/tx_ring.h — no Pico SDK required. */
#include <stdio.h>
#include <string.h>

#include "../../firmware/src/tx_ring.h"

static int g_fail = 0;
static int g_total = 0;

#define CHECK(cond, msg)                                                                           \
    do {                                                                                           \
        g_total++;                                                                                 \
        if (!(cond)) {                                                                             \
            g_fail++;                                                                              \
            printf("  FAIL: %s  (%s:%d)\n", (msg), __FILE__, __LINE__);                            \
        }                                                                                          \
    } while (0)

int main(void) {
    printf("test_tx_ring (host build of firmware/src/tx_ring.h)\n");
    static tx_ring_t r;
    char c;
    CHECK(!tx_ring_pop(&r, &c), "starts empty");

    /* Rows longer than the 32-byte UART FIFO come out intact, in order, as
     * the ring wraps around. */
    char in[160];
    char out[160];
    size_t n_out = 0;
    int good = 0;
    for (int row = 0; row < 200; row++) {
        const int n = snprintf(in, sizeof(in), "%d,1500.0,1498.3,21.35,-1,-1,5,0,padding\r\n", row);
        CHECK(tx_ring_push(&r, in, (uint32_t) n), "row accepted");
        while (tx_ring_pop(&r, &c)) {
            out[n_out++] = c;
            if (c == '\n') {
                good += n_out == (size_t) n && memcmp(in, out, n_out) == 0;
                n_out = 0;
            }
        }
    }
    CHECK(good == 200, "every row intact");

    /* A row that does not fit is dropped whole. */
    char row[100];
    memset(row, 'x', sizeof(row));
    int pushed = 0;
    while (tx_ring_push(&r, row, sizeof(row))) {
        pushed++;
    }
    CHECK(pushed == TX_RING_SIZE / 100, "fills to capacity");
    int popped = 0;
    while (tx_ring_pop(&r, &c)) {
        popped++;
    }
    CHECK(popped == pushed * 100, "no partial row stored");

    printf("%d/%d checks passed\n", g_total - g_fail, g_total);
    return g_fail == 0 ? 0 : 1;
}
