# Control-Loop Timing

Three periodic activities run at fixed rates. All are derived from the
125 MHz RP2040 system clock.

| Activity            | Rate    | Period   | Where            | Core |
|---------------------|---------|----------|------------------|------|
| PWM carrier         | 25 kHz  | 40 µs    | `pwm_drive.c`    | HW   |
| Hall + commutation  | 20 kHz  | 50 µs    | `hall_service()`, `commutate()` | 1 |
| PID / faults        | 1 kHz   | 1000 µs  | `control_tick()` | 0    |
| Telemetry row       | 100 Hz  | 10 ms    | `TELEM_DECIMATE` | 0    |

## PWM carrier — 25 kHz

* Phase-correct (centre-aligned) mode: the slice counts up to `wrap` and
  back down, so one carrier period is `2 × wrap` ticks. With
  `wrap = PWM_WRAP / 2 = 2500`, the carrier is `125e6 / (2 × 2500) = 25 kHz`.
* Duty resolution is therefore ~2500 steps (about 11 bits) — adequate for a
  speed loop.
* Software dead-time: the high side's compare level sits `PWM_DEADTIME_COUNTS`
  below the low side's, creating a both-off window of that length at every
  switching edge. Default `PWM_DEADTIME_NS = 1000` → 125 system ticks per edge.
  This takes 5 % off the high-side duty, which the integrator makes up. **Verify against your gate driver.**

## Hall sampling and commutation — 20 kHz (core 1)

* A repeating timer calls `hall_service()`. The routine reads all three Hall
  lines with one `gpio_get_all()`, applies an N-sample debounce
  (`HALL_GLITCH_REJECT_SAMPLES`), and on a debounced sector change
  timestamps the edge with `time_us_64()`.
* Speed estimate: instantaneous RPM from the sector-edge interval
  (`hall_sector_dt_to_rpm`) fed through a first-order EMA
  (`HALL_SPEED_LPF_ALPHA = 0.20`).
* At the top of the speed range (3000 RPM, 7 pole-pairs) sector edges arrive
  every `1 / (3000/60 × 7 × 6) ≈ 476 µs`, i.e. ~9 sampling ticks per sector
  — comfortably oversampled. At 500 RPM the interval is ~2.86 ms.
* `commutate()` runs straight after each sample and applies the pattern for the
  debounced code. With two-sample debounce, the pattern changes within 100 µs of
  the Hall edge. The 1 kHz tick could not do this: above about 1430 RPM a sector
  is shorter than 1 ms.
* Edge timeout: if no sector change occurs within `HALL_EDGE_TIMEOUT_US`
  (40 ms) the estimate decays toward zero and `timed_out` is set.

## Control tick — 1 kHz (core 0)

Order of operations each tick:

1. Compute actual `dt` from `time_us_64()`; flag `loop_overrun` if
   `dt > 1.8 × nominal`, or if core 1 has taken no Hall sample since the last tick.
2. Snapshot Hall state and speed.
3. `safety_update()` — always, in every state.
4. State machine: IDLE/FAULT → coast; ALIGN → fixed vector; RUN →
   setpoint slew → `pid_update()`.
5. Publish the drive command for core 1, and set the gate-driver enable pin.
6. Every `TELEM_DECIMATE`-th tick, publish a telemetry sample.

### Why 1 kHz

* The dominant mechanical time constant of a small BLDC + load is on the
  order of tens of milliseconds; 1 kHz gives ~1–2 decades of margin over
  the closed-loop bandwidth needed for a ~180 ms settling target.
* The Hall speed estimate updates at most once per sector edge (476 µs–2.9 ms
  over the range), so sampling faster than 1 kHz mostly re-processes the
  same measurement.
* 1 kHz keeps the derivative term's `1/dt` factor well-conditioned.

### Jitter and determinism

* The control tick uses a **negative** timer period so each callback is
  scheduled relative to the previous callback's start, preventing drift.
* `pid_update()` accepts the measured `dt`, so bounded jitter is compensated
  rather than accumulated.
* USB CDC servicing and UART telemetry are on core 0's foreground loop, not
  in the tick. Worst case they delay the *foreground* loop, not the control
  callback (timer IRQ preempts the foreground loop).

## Budget (order-of-magnitude, unverified)

`control_tick()` is a handful of float operations plus table lookups —
expected to be a few µs of a 1000 µs budget. `hall_service()` is a GPIO read
plus comparisons — sub-µs of a 50 µs budget. These are estimates; measure
with a GPIO toggle + scope on real hardware.
