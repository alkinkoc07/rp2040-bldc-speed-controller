# Pin Map

> **All pin numbers are placeholders** defined in
> [`firmware/src/config.h`](../firmware/src/config.h). They are chosen to be
> internally consistent (see the constraints below), **not** to match any
> particular carrier board or gate-driver breakout. Verify every line against
> your own schematic before powering the inverter.

## RP2040 GPIO assignments (defaults)

| Signal              | `config.h` macro    | GPIO | Direction | Notes |
|---------------------|---------------------|------|-----------|-------|
| Phase A high-side   | `PIN_PHASE_A_HS`    | 0    | PWM out (A)| slice 0, chan A |
| Phase A low-side    | `PIN_PHASE_A_LS`    | 1    | PWM out (B)| slice 0, chan B (inverted) |
| Phase B high-side   | `PIN_PHASE_B_HS`    | 2    | PWM out (A)| slice 1, chan A |
| Phase B low-side    | `PIN_PHASE_B_LS`    | 3    | PWM out (B)| slice 1, chan B (inverted) |
| Phase C high-side   | `PIN_PHASE_C_HS`    | 4    | PWM out (A)| slice 2, chan A |
| Phase C low-side    | `PIN_PHASE_C_LS`    | 5    | PWM out (B)| slice 2, chan B (inverted) |
| Gate-driver enable  | `PIN_GATE_ENABLE`   | 6    | out       | active-high (`GATE_ENABLE_ACTIVE_HIGH`) |
| Hall A              | `PIN_HALL_A`        | 7    | in, pull-up| bit 0 of Hall code |
| Hall B              | `PIN_HALL_B`        | 8    | in, pull-up| bit 1 |
| Hall C              | `PIN_HALL_C`        | 9    | in, pull-up| bit 2 |
| UART TX (telemetry) | `PIN_UART_TX`       | 12   | out       | `uart0` |
| UART RX (commands)  | `PIN_UART_RX`       | 13   | in        | `uart0` |
| Bus voltage sense   | `PIN_VBUS_SENSE_ADC`| 26   | ADC0      | optional, `USE_ANALOG_PROTECTION` |
| Bus current sense   | `PIN_IBUS_SENSE_ADC`| 27   | ADC1      | optional, `USE_ANALOG_PROTECTION` |

## Hard constraints (do not violate when re-assigning)

1. **Each phase's HS/LS pair must be the two channels of one PWM slice.**
   On RP2040 that means GPIO `2n` (channel A) and `2n+1` (channel B) with
   the same `n`. `pwm_drive.c` asserts this at init.
2. High-side is **channel A**, low-side is **channel B** (B runs with
   inverted output polarity to form the complement).
3. The three Hall inputs should be on the same GPIO bank so `gpio_get_all()`
   samples them atomically (GPIO 0–29 are one bank on RP2040, so any three
   work — but keep them together for readability).
4. ADC inputs must be GPIO 26–29.
5. Leave GPIO 23/24/25/29 alone on a stock Pico (they are wired to
   on-board functions).

## External hardware expected

* 3-phase MOSFET inverter with **gate drivers that provide their own
  dead-time** (recommended) — the firmware's software dead-time is a
  fallback, not a substitute.
* Hall sensors with pull-ups (the firmware also enables internal pull-ups).
* Common ground between the Pico, gate drivers, and Hall sensor supply.
* Level shifting if the gate drivers expect 5 V logic (RP2040 is 3.3 V).
