/* uart_log.h — CSV telemetry over UART for offline analysis.
 *
 * One line per logged control tick. The header row is emitted once at start
 * so a capture can be parsed directly by sim/ tools and data/ consumers.
 *
 * Serial format (matches data/*.csv):
 *   t_ms,setpoint_rpm,speed_rpm,duty_pct,bus_mv,phase_current_ma,hall_state,flags
 */
#ifndef BLDC_UART_LOG_H
#define BLDC_UART_LOG_H

#include <stdint.h>

typedef struct {
    uint32_t t_ms;
    float setpoint_rpm;
    float speed_rpm;
    float duty_pct;
    int32_t bus_mv;           /* -1 if bus sensing is not fitted */
    int32_t phase_current_ma; /* -1 if current sensing is not fitted */
    uint8_t hall_state;
    uint16_t flags; /* bitfield: see safety.h fault bits */
} telem_sample_t;

/* Initialise the UART and print the CSV header. */
void uart_log_init(void);

/* Emit one CSV row. Non-blocking-ish: drops the row if the TX FIFO is full. */
void uart_log_write(const telem_sample_t *s);

/* Poll for a single-line command from the host (see main.c command set).
 * Returns the number of bytes copied into `buf` (0 if no complete line). */
uint32_t uart_log_poll_command(char *buf, uint32_t buf_len);

#endif /* BLDC_UART_LOG_H */
