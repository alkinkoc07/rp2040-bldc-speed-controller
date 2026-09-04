# System Architecture

## Scope

A single-board, sensored (Hall) BLDC **speed** controller built on the
Raspberry Pi Pico (RP2040). The firmware closes a PID loop on mechanical
speed and drives a 3-phase MOSFET inverter with six-step (trapezoidal)
commutation.

This repository contains firmware, a simulation/tuning workflow, and
documentation. It has **not** been validated on hardware by the author;
every hardware-dependent number is a marked placeholder.

## Block diagram

See [block-diagram.md](block-diagram.md) for the wiring/signal diagram.

```
            +-----------------------------------------------------------+
            |                        RP2040                             |
  Hall A/B/C|  GPIO in  -> hall.c (20 kHz sampler, debounce, speed est.) |
  --------->|                              |                            |
            |                              v                            |
  UART RX   |  uart_log.c  <-----  main.c control_tick() @ 1 kHz         |
  <-------->|  (commands / CSV)            |   - setpoint slew           |
  UART TX   |                              |   - pid.c update            |
            |                              |   - commutation.c lookup    |
            |                              v                            |
            |  pwm_drive.c (25 kHz phase-correct complementary PWM) ---> | 6x gate
            |  safety.c (latching fault supervisor)                     | signals
            +-----------------------------------------------------------+
                                        |
                                        v
                        3-phase MOSFET inverter  ->  BLDC motor
```

## Module responsibilities

| Module          | Responsibility                                                        | Pico SDK? |
|-----------------|----------------------------------------------------------------------|-----------|
| `config.h`      | All pin assignments, motor parameters, gains, thresholds (placeholders) | no |
| `units.h`       | RPM/rad·s and Hall-timing → RPM conversions                          | no |
| `pid.c`         | Fixed-rate PID: clamp, conditional anti-windup, filtered derivative  | no |
| `commutation.c` | Hall-code → phase-drive lookup, Hall validity                        | no |
| `pwm_drive.c`   | 25 kHz centre-aligned complementary PWM, software dead-time, coast   | yes |
| `hall.c`        | 20 kHz Hall sampling, debounce, sector edges, speed estimate        | yes |
| `uart_log.c`    | CSV telemetry framing + line-command parser                          | yes |
| `safety.c`      | Latching fault state machine (overspeed / stall / Hall / timing)    | no |
| `main.c`        | Init, dual-core scheduling, application state machine               | yes |

The four `no` modules are compiled and unit-tested on the host
(`tests/host`, and the Python mirror in `sim/`).

## Execution model

* **Core 1** runs only the 20 kHz Hall sampler (a repeating timer). Keeping
  it isolated makes its timing independent of UART / USB activity on core 0.
* **Core 0** runs the 1 kHz control tick (repeating timer) and a foreground
  loop that parses host commands and transmits telemetry.
* Shared state between the tick and the foreground loop is limited to
  single-word fields and one telemetry struct with a "pending" flag; a torn
  read is harmless at these rates.

## Application state machine

```
        power-on
           |
           v
        [ IDLE ] --R--> [ ALIGN ] --(STARTUP_ALIGN_MS)--> [ RUN ]
           ^  ^                                              |
           |  |----------------X (stop)----------------------|
           |                                                 |
           |                any latched fault                v
           +----------------- [ FAULT ] <---------------------+
                 (C clears, only from IDLE/FAULT, if safe)
```

* **IDLE / FAULT** – inverter coasts, PID held in reset.
* **ALIGN** – energise a fixed vector at `STARTUP_ALIGN_DUTY` to park the
  rotor before closing the loop.
* **RUN** – closed-loop speed control with slew-limited setpoint.

## Design targets (not measured)

| Parameter            | Target                         | Where enforced        |
|----------------------|--------------------------------|-----------------------|
| Speed range          | 500–3000 RPM                   | setpoint clamp        |
| Settling time        | ~180 ms design target          | gain selection (`sim`)|
| Steady-state error   | < 1.5 %                        | integral action       |
| PWM carrier          | 25 kHz                         | `pwm_drive.c`         |
| Hall sample rate     | 20 kHz                         | core-1 timer          |
| Control rate         | 1 kHz                          | core-0 timer          |

See [control-loop-timing.md](control-loop-timing.md) and
[tuning-guide.md](tuning-guide.md).
