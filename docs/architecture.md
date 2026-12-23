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
  Hall A/B/C|  core 1 @ 20 kHz: hall.c (debounce, speed) -> commutate() |
  --------->|                              |  ^ drive command           |
            |                        speed v  |                         |
  UART RX   |  uart_log.c  <-----  main.c control_tick() @ 1 kHz        |
  <-------->|  (commands / CSV)            |   - setpoint slew          |
  UART TX   |                              |   - pid.c update           |
            |                                                           |
            |  commutate() -> commutation.c -> pwm_drive.c (25 kHz) --->| 6x gate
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
| `pwm_phase.h`   | Compare levels and switching rules for one half-bridge               | no |
| `drive_cmd.h`   | One-word drive command from core 0 to core 1                         | no |
| `tx_ring.h`     | Telemetry byte queue; rows are stored whole or dropped               | no |
| `hall.c`        | 20 kHz Hall sampling, debounce, sector edges, speed estimate        | yes |
| `uart_log.c`    | CSV telemetry framing + line-command parser                          | yes |
| `safety.c`      | Latching fault state machine (overspeed / stall / Hall / timing)    | no |
| `main.c`        | Init, dual-core scheduling, application state machine               | yes |

The `no` modules are compiled and unit-tested on the host (`tests/host`).
`hall.c` is also tested there, with its SDK calls stubbed. `sim/` holds a Python
mirror of `pid.c` and `units.h`.

## Execution model

* **Core 1** runs only the 20 kHz Hall sampler and commutation, from a repeating
  timer in an alarm pool created on core 1. (The SDK's default pool would run
  the callback on core 0.) Keeping it isolated makes its timing independent of
  UART / USB activity on core 0.
* **Core 0** runs the 1 kHz control tick (repeating timer) and a foreground
  loop that parses host commands and transmits telemetry.
* Core 0 sends core 1 its mode, direction and duty in one 32-bit word, so core 1
  never sees half of an update. Core 0 also checks that core 1 is still
  sampling, and drops the gate-driver enable pin itself on a fault.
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

* **IDLE / FAULT** – inverter coasts with the gate drivers disabled, PID held in reset.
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
| Hall + commutation   | 20 kHz                         | core-1 timer          |
| Control rate         | 1 kHz                          | core-0 timer          |

See [control-loop-timing.md](control-loop-timing.md) and
[tuning-guide.md](tuning-guide.md).
