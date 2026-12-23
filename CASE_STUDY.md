# Case study: closed-loop BLDC speed controller

## Problem

Small brushless DC motors are cheap and power-dense, but holding one at a commanded
*speed* (rather than a commanded throttle) needs a closed loop: sensor feedback, a
regulator, and a switching stage driven with correct timing. I wanted a
self-contained reference design on a low-cost MCU (Raspberry Pi Pico / RP2040) that:

- regulates mechanical speed across 500-3000 RPM,
- targets roughly 180 ms settling and under 1.5% steady-state error,
- samples Hall commutation feedback at 20 kHz and drives a three-phase inverter with
  25 kHz complementary PWM,
- logs telemetry over UART for offline analysis,
- and can be tuned in simulation before any hardware is energised.

## Role

Sole designer and implementer: control design, firmware architecture, the
simulation and tuning workflow, the host test suite, and the documentation. The
power stage (inverter, gate drivers, protection) is treated as an external
dependency and is out of scope.

## Approach

**Control.** One PID loop closes on the Hall-derived speed estimate at 1 kHz. It
uses derivative-on-measurement with a first-order low-pass (to reject Hall
quantisation noise and avoid a setpoint-step kick), an explicit clamp to the usable
duty range, an explicit integrator clamp, and conditional anti-windup: the
integrator only advances when doing so would not push an already-saturated output
further into saturation. The setpoint is slew-rate limited so a large step command
does not ask for impossible torque.

**Commutation.** Six-step trapezoidal. The debounced three-bit Hall code indexes a
table that says, per phase, "high-side PWM", "low-side on", or "float". The illegal
`000`/`111` codes map to a safe coast and feed the fault supervisor.

**PWM.** Each half-bridge is one RP2040 PWM slice: channel A drives the high-side,
channel B drives the low-side with inverted output polarity to form the complement.
In phase-correct (centre-aligned) mode the high side gets a lower compare level than
the low side, which gives a both-off dead-time window on each edge. A leg that
changes role is forced off at the pins for two carrier periods first. This is a backstop for a gate driver
that lacks its own dead-time, not a replacement for one.

**Timing.** Hall sampling and commutation run at 20 kHz, alone on core 1, so UART and
USB activity on core 0 cannot jitter them. A sector lasts only 476 us at 3000 RPM, so
commutating from the 1 kHz tick would skip sectors. The 1 kHz control tick runs from a drift-free repeating
timer on core 0 and is passed its measured period, so bounded jitter is compensated
rather than integrated.

**Simulation.** `sim/` integrates a lumped DC-equivalent motor model (RK4) against a
Python PID that is a line-for-line port of the firmware PID. Gains are chosen by a
sweep over the model and carried straight into `config.h`. The same script emits the
README plots and the `data/` CSV logs in the exact UART telemetry format, so a real
capture is a drop-in replacement.

## Architecture

```
core 1: 20 kHz timer -> hall.c        (sample, debounce, sector edges, speed EMA)
                     -> commutation.c -> pwm_drive.c
core 0: 1 kHz timer  -> control_tick  (safety -> state machine -> PID -> drive command)
core 0: main loop    -> uart_log.c    (line commands in, CSV telemetry out)
hardware:            -> pwm_drive.c   (25 kHz phase-correct complementary PWM)
always:             -> safety.c       (latching: overspeed / stall / Hall / loop overrun / bus)
```

The pure-C, SDK-free modules (`pid`, `units`, `commutation`, `pwm_phase`,
`drive_cmd`, `tx_ring`, `safety`) are compiled and tested both on the host and into
the firmware. `hall` is tested on the host with the SDK calls stubbed. Full detail in
[`docs/architecture.md`](docs/architecture.md).

## Validation

There is no bench data yet, so validation is layered, and each layer is explicit
about what it does not cover:

1. **Host unit tests** (`tests/`): PID output and integrator clamping, the
   anti-windup bound and its one-step recovery, no derivative kick, derivative
   filtering, loop-period handling, reset semantics; unit conversions (RPM to rad/s,
   Hall interval to RPM, Hall count to RPM) with operating-range round-trips;
   commutation table properties (two active phases per sector, +1/-1 balance,
   reverse = -forward, six distinct patterns); PWM dead-time and no overlap, found by
   stepping a model of the slice counter; Hall tracking of a simulated rotor at 500,
   1500 and 3000 RPM; fault latching; and whole-row telemetry. The PID assertions run twice, once on
   the Python port and once compiled against `firmware/src/pid.c`, so the two cannot
   drift apart silently.
2. **Closed-loop simulation** (`sim/`): step, staircase, and load-disturbance
   scenarios against the motor model, showing settling, overshoot, steady-state
   error, and disturbance recovery for a generic motor.
3. **CI**: the above plus `ruff`, `clang-format`, and a firmware build against a
   pinned Pico SDK with the `.uf2` uploaded as an artifact.

Still required on hardware: scope-verified dead-time with no shoot-through across all
six Hall codes; a correct Hall-to-phase table and pole-pair count; PID re-tuning
against the real plant; thermal and current behaviour across the speed range; and
the fault thresholds checked against real transients.

## Key decisions

| Decision | Why | Trade-off |
|----------|-----|-----------|
| 1 kHz PID, not faster | mechanical time constant is tens of ms; the Hall estimate only updates per sector edge (476 us to 2.9 ms) | fast disturbances between ticks are unmodelled |
| Hall sampling and commutation alone on core 1 | isolates their timing from UART/USB and follows sectors down to 476 us | the two cores must agree through one command word |
| Derivative on measurement + low-pass | removes the setpoint-step kick and Hall quantisation noise | adds a little phase lag to the D term |
| Conditional anti-windup + hard clamp | simple, no extra tuning constant, provably bounded integrator | the integrator fully freezes while saturated (acceptable for a speed loop) |
| Software dead-time as a backstop | lets the design run on a bare bridge without claiming to replace a real gate driver | takes a fixed slice out of the available duty |
| Firmware-mirrored Python PID | tuning in simulation transfers 1:1 and the tests can cross-check | the two files must stay in step (enforced by the shared tests) |

## Lessons learned

- The first version of the anti-windup tests asserted that the integrator winds up
  and then unwinds. With conditional integration it often never winds up at all.
  Compiling the assertions against the real C file, not just the Python port, forced
  the tests to describe the actual behaviour: bounded near `out_max`, recovering
  within one step.
- A simulator is only useful if it runs the same logic. Making `sim/pid_sim.py` a
  literal port of `pid.c` and testing both against one assertion set is what makes
  "tuned in simulation" mean something.
- The RP2040 PWM block has no hardware dead-time. Designing around that
  (phase-correct mode, inverted channel B, offset compare levels) and being explicit that
  it is a backstop is better than assuming a feature that isn't there.
- A simulation only covers what it models. The averaged motor model never exercised
  the bridge, so a review of the C code found faults it could not show: equal compare
  levels that gave no dead-time, a "coast" that froze the pins, and commutation tied
  to the 1 kHz tick. The host tests now model the PWM counter and the rotor.
- Determinism here is a scheduling problem, not a code-speed one. Drift-free timers,
  core isolation, and passing the measured period into the loop matter more than
  shaving microseconds off the tick.

## Next step

A hardware bring-up: Hall and pole-pair verification, scoped dead-time, on-motor PID
tuning, retained UART captures for each test, and converting every design target in
the docs to a measured value next to its capture. The steps are written out in the
README under "Taking this to hardware".
