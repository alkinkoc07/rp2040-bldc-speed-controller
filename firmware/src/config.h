/* =====================================================================
 *  rp2040-bldc-speed-controller — build & hardware configuration
 *
 *  Every value marked  [[PLACEHOLDER]]  MUST be verified against your
 *  physical hardware before spinning a motor. The defaults are
 *  deliberately conservative and are NOT tuned for any specific setup.
 *
 *  Nothing in this file has been validated on hardware by the author.
 * ===================================================================== */
#ifndef BLDC_CONFIG_H
#define BLDC_CONFIG_H

/* ---------------- System ---------------- */
#ifndef SYS_CLK_HZ
#define SYS_CLK_HZ 125000000u /* RP2040 default; Pico SDK 2.x also defines this */
#endif

/* ---------------- PWM / 3-phase inverter ---------------- */
#define PWM_FREQ_HZ         25000u
#define PWM_WRAP            (SYS_CLK_HZ / PWM_FREQ_HZ) /* 5000 counts @ 125 MHz, phase-correct halves it */
#define PWM_PHASE_CORRECT   1                          /* required by the software dead-time */
#define PWM_DEADTIME_NS     1000u /* per edge. [[PLACEHOLDER]] gate-driver dependent */
#define PWM_DEADTIME_COUNTS ((SYS_CLK_HZ / 1000000u) * (PWM_DEADTIME_NS) / 1000u)
#define PWM_MIN_DUTY        0.00f
#define PWM_MAX_DUTY        0.95f /* headroom for bootstrap refresh / low-side current sense */

/* GPIO — [[PLACEHOLDER]]. Each half-bridge uses one PWM slice's A (high-side)
 * and B (low-side) channels, so the two pins of a phase must share a slice
 * (GPIO 2n and 2n+1). Verify against your carrier board / gate driver. */
#define PIN_PHASE_A_HS 0
#define PIN_PHASE_A_LS 1
#define PIN_PHASE_B_HS 2
#define PIN_PHASE_B_LS 3
#define PIN_PHASE_C_HS 4
#define PIN_PHASE_C_LS 5

/* Optional single enable line to the gate driver. */
#define PIN_GATE_ENABLE         6
#define GATE_ENABLE_ACTIVE_HIGH 1

/* ---------------- Hall sensors ---------------- */
#define PIN_HALL_A                 7
#define PIN_HALL_B                 8
#define PIN_HALL_C                 9
#define HALL_SAMPLE_HZ             20000u /* Hall sampling and commutation rate */
#define HALL_GLITCH_REJECT_SAMPLES 2      /* debounce, in HALL_SAMPLE_HZ ticks */
#define BLDC_POLE_PAIRS            7      /* [[PLACEHOLDER]] motor-specific (also in units.h) */
/* Forward commutation order as Hall code (C<<2 | B<<1 | A). [[PLACEHOLDER]] —
 * verify by slow open-loop spin and logging hall_get_state(). */
#define HALL_SEQ_FORWARD_0 0b101
#define HALL_SEQ_FORWARD_1 0b100
#define HALL_SEQ_FORWARD_2 0b110
#define HALL_SEQ_FORWARD_3 0b010
#define HALL_SEQ_FORWARD_4 0b011
#define HALL_SEQ_FORWARD_5 0b001

/* ---------------- Control loop ---------------- */
#define PID_LOOP_HZ          1000u
#define SPEED_MIN_RPM        500.0f
#define SPEED_MAX_RPM        3000.0f
#define SPEED_SLEW_RPM_PER_S 8000.0f /* setpoint rate limiter */

/* Model-tuned starting gains from /sim. These are a SIMULATION starting point
 * and MUST be re-tuned on hardware (see docs/tuning-guide.md). [[PLACEHOLDER]] */
#define PID_KP          0.00060f
#define PID_KI          0.04500f
#define PID_KD          0.00000500f
#define PID_D_LPF_ALPHA 0.10f
#define PID_INTEG_MIN   0.00f
#define PID_INTEG_MAX   0.95f

/* Design targets — documentation only, NOT asserted at runtime and NOT
 * measured on hardware by the author. */
#define DESIGN_SETTLING_MS         180.0f
#define DESIGN_SS_ERROR_PCT        1.5f
#define DESIGN_SPEED_RANGE_MIN_RPM 500.0f
#define DESIGN_SPEED_RANGE_MAX_RPM 3000.0f

/* ---------------- Safety ---------------- */
#define STALL_MIN_RPM            120.0f
#define STALL_TIMEOUT_MS         250u
#define OVERSPEED_RPM            3600.0f
#define HALL_INVALID_STATE_LIMIT 10 /* consecutive 000 / 111 reads => fault */
#define STARTUP_ALIGN_MS         300u
#define STARTUP_ALIGN_DUTY       0.10f

/* Optional bus voltage / current protection — [[PLACEHOLDER]], needs external
 * sensing hardware. Left disabled by default (see USE_ANALOG_PROTECTION). */
#define USE_ANALOG_PROTECTION 0
#define PIN_VBUS_SENSE_ADC    26 /* ADC0 */
#define PIN_IBUS_SENSE_ADC    27 /* ADC1 */
#define VBUS_DIVIDER_RATIO    11.0f
#define IBUS_SHUNT_MOHM       5.0f
#define IBUS_AMP_GAIN         20.0f
#define VBUS_MIN_V            9.0f
#define VBUS_MAX_V            30.0f
#define IBUS_MAX_A            10.0f

/* ---------------- UART telemetry ---------------- */
#define UART_PORT_NUM  0
#define PIN_UART_TX    12
#define PIN_UART_RX    13
#define UART_BAUD      115200u /* raise to 921600 for full-rate logging */
#define TELEM_DECIMATE 10      /* log every Nth PID tick => 100 Hz at 1 kHz loop */

#endif /* BLDC_CONFIG_H */
