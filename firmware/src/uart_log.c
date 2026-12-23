#include "uart_log.h"

#include "config.h"
#include "tx_ring.h"

#include <stdio.h>
#include <string.h>

#include "hardware/uart.h"
#include "pico/stdlib.h"

#if UART_PORT_NUM == 0
#define UART_DEV uart0
#else
#define UART_DEV uart1
#endif

#define CMD_BUF_MAX 32

static char s_cmd[CMD_BUF_MAX];
static uint32_t s_cmd_len;
static tx_ring_t s_tx;

void uart_log_init(void) {
    uart_init(UART_DEV, UART_BAUD);
    gpio_set_function(PIN_UART_TX, GPIO_FUNC_UART);
    gpio_set_function(PIN_UART_RX, GPIO_FUNC_UART);
    uart_set_hw_flow(UART_DEV, false, false);
    uart_set_format(UART_DEV, 8, 1, UART_PARITY_NONE);
    uart_set_fifo_enabled(UART_DEV, true);

    s_cmd_len = 0;
    const char *hdr =
        "# rp2040-bldc-speed-controller telemetry\r\n"
        "t_ms,setpoint_rpm,speed_rpm,duty_pct,bus_mv,phase_current_ma,hall_state,flags\r\n";
    uart_puts(UART_DEV, hdr);
}

void uart_log_write(const telem_sample_t *s) {
    char line[128];
    int n = snprintf(line, sizeof(line), "%lu,%.1f,%.1f,%.2f,%ld,%ld,%u,%u\r\n",
                     (unsigned long) s->t_ms, (double) s->setpoint_rpm, (double) s->speed_rpm,
                     (double) s->duty_pct, (long) s->bus_mv, (long) s->phase_current_ma,
                     (unsigned) s->hall_state, (unsigned) s->flags);
    if (n <= 0 || n >= (int) sizeof(line)) {
        return;
    }
    (void) tx_ring_push(&s_tx, line, (uint32_t) n);
}

void uart_log_pump(void) {
    char c;
    while (uart_is_writable(UART_DEV) && tx_ring_pop(&s_tx, &c)) {
        uart_putc_raw(UART_DEV, c);
    }
}

uint32_t uart_log_poll_command(char *buf, uint32_t buf_len) {
    while (uart_is_readable(UART_DEV)) {
        char c = uart_getc(UART_DEV);
        if (c == '\r' || c == '\n') {
            if (s_cmd_len == 0) {
                continue;
            }
            uint32_t copy = s_cmd_len < buf_len - 1 ? s_cmd_len : buf_len - 1;
            memcpy(buf, s_cmd, copy);
            buf[copy] = '\0';
            s_cmd_len = 0;
            return copy;
        }
        if (s_cmd_len < CMD_BUF_MAX - 1) {
            s_cmd[s_cmd_len++] = c;
        } else {
            s_cmd_len = 0; /* overflow: resync on next newline */
        }
    }
    return 0;
}
