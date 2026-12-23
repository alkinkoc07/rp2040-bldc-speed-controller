# rp2040-bldc-speed-controller

Closed-loop BLDC motor speed controller for the Raspberry Pi Pico (RP2040), written in C.
It uses Hall-sensor feedback, a PID speed loop, and 25 kHz complementary PWM for a
three-phase MOSFET inverter. A Python simulation mirrors the firmware controller so
gains can be tuned before touching hardware, and the control-critical math is unit
tested on the host.

[![CI](https://github.com/alkinkoc07/rp2040-bldc-speed-controller/actions/workflows/ci.yml/badge.svg)](https://github.com/alkinkoc07/rp2040-bldc-speed-controller/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-informational.svg)](LICENSE)

> **Status: reference design, bench-validation pending.**
> CI builds the firmware against Pico SDK 2.1.0 and runs the host tests, but I have
> not yet run it on a physical motor. Pin assignments, motor parameters, PID gains
> and dead-time are placeholders marked `[[PLACEHOLDER]]` in `firmware/src/config.h`.
> Every plot and log in this repo comes from the simulation, and the performance
> numbers are design targets, not measurements.

## What it does

- **Fixed-rate control scheduling on both RP2040 cores.** Core 1 runs only the
  20 kHz Hall sampler and commutation, so UART/USB traffic on core 0 can't jitter
  them. Core 0 runs the 1 kHz PID and fault tick from a drift-free repeating timer and feeds the
  measured loop period back into the PID.
- **Six-step trapezoidal commutation** from a debounced Hall code, with the illegal
  `000`/`111` states handled explicitly and routed to the fault path.
- **Complementary PWM** in phase-correct mode. The RP2040 PWM block has no hardware
  dead-time, so the two channels get different compare levels, which opens a both-off window on
  each edge. A host test steps the PWM counter to check that window. A gate driver with
  its own dead-time is still assumed.
- **PID with conditional anti-windup**, explicit output and integrator clamps, and
  derivative-on-measurement through a first-order low-pass (no setpoint kick).
- **Latching fault supervisor**: overspeed, stall, invalid Hall, control-loop
  overrun, plus opt-in bus over/under-voltage and overcurrent.
- **CSV telemetry over UART** in the same format the `sim/` and `data/` tools use,
  with a short line-command protocol (`R`/`X`/`S<rpm>`/`C`/`?`).
- **Simulation and tuning workflow.** `sim/pid_sim.py` is a line-for-line port of
  `firmware/src/pid.c`, so a gain set tuned in the model transfers directly.

## Repository layout

```
firmware/   Pico SDK C project: config, PID, commutation, PWM, Hall, UART, safety, main
sim/        Python motor model + firmware-mirrored PID; generates the plots and CSV logs
data/       Simulated UART-format telemetry logs
docs/       Architecture, pin map, loop timing, safety, tuning guide, block diagram
tests/      Host pytest + compiled-C tests for PID, units, commutation, PWM, Hall, faults, telemetry
.github/    CI: python lint+tests+sim smoke, host C tests, clang-format, firmware build
```

## Hardware

| Item | Notes |
|------|-------|
| Raspberry Pi Pico / Pico H (RP2040) | any RP2040 board; 125 MHz default clock |
| 3-phase MOSFET inverter | rated for your motor's voltage/current; not part of this repo |
| 3x half-bridge gate drivers | dead-time on the driver strongly preferred; 3.3 V logic or level shift |
| BLDC motor with Hall sensors | pole-pair count and Hall order go in `config.h` |
| Bench DC supply with current limit | keep the limit low for first power-up |
| DC-bus fuse and a reachable e-stop / disconnect | see `docs/safety.md` |
| 3.3 V USB-serial adapter | telemetry + commands on `uart0` (GPIO 12/13 by default) |

Pin assignments and the constraints on reassigning them: [`docs/pin-map.md`](docs/pin-map.md).

## Safety

This drives real power into a spinning machine. A wrong Hall table, missing
dead-time, or an absent current limit can destroy the inverter or start a fire.
Read [`docs/safety.md`](docs/safety.md) and follow the bring-up sequence before
connecting a motor or a bus. The firmware fault logic is a backstop, not a
substitute for a fuse, gate-driver desat/OCP, a hardware current limit, and an
e-stop.

## Build and flash

```bash
export PICO_SDK_PATH=/path/to/pico-sdk        # SDK 2.x
cmake -S firmware -B firmware/build
cmake --build firmware/build -j
# -> firmware/build/bldc_speed_controller.uf2  (BOOTSEL copy, or picotool)
```

More detail, including letting CMake fetch the SDK: [`firmware/README.md`](firmware/README.md).

## Simulation

```bash
python -m venv .venv && source .venv/bin/activate
pip install -r sim/requirements.txt
python sim/run_sim.py            # regenerates docs/img/*.png and data/sim_*.csv
```

## Design targets and simulated results

| Parameter | Target | Basis |
|-----------|--------|-------|
| Speed range | 500-3000 RPM | setpoint clamp in `config.h` |
| Settling time | ~180 ms | model-tuned gains; simulation shows ~122-163 ms on 1000-RPM up-steps and ~183 ms on 1500 -> 3000 RPM |
| Steady-state error | < 1.5 % | integral action; simulation shows < 0.1 % on the model |
| PWM carrier | 25 kHz | `pwm_drive.c` |
| Hall sampling and commutation | 20 kHz | core-1 timer |
| Control rate | 1 kHz | core-0 timer |

The settling and error figures come from the generic model in `sim/motor_model.py`,
not a bench. They show the intended operating point and the tuning method.

Step response (500 -> 1500 RPM), commanded duty, and staircase tracking, all from
`sim/run_sim.py`:

![Step response](docs/img/speed_response.png)
![Commanded duty](docs/img/pwm_duty.png)
![Setpoint tracking](docs/img/setpoint_tracking.png)

## Telemetry format

`uart0`, 115200 8N1 by default (`config.h`). One CSV row per logged tick (100 Hz),
header emitted once at boot:

```
t_ms,setpoint_rpm,speed_rpm,duty_pct,bus_mv,phase_current_ma,hall_state,flags
```

`bus_mv` / `phase_current_ma` are `-1` when that sensing isn't fitted; `flags` is the
fault bitfield from `safety.h`. Column detail: [`data/README.md`](data/README.md).

Commands (newline-terminated): `R` run, `X` stop, `S<rpm>` set speed, `C` clear
faults, `?` status.

## Tests

```bash
pip install -r tests/requirements.txt
pytest -q tests/            # PID limits, clamping, anti-windup, unit conversions
make -C tests/host CC=cc    # compiled against firmware/src: PID, units, commutation, PWM dead-time,
                            # Hall tracking, faults, telemetry queue
```

## Limitations

- Not yet run on hardware; no bench measurements are included.
- The `sim/` motor model is a line-to-line-averaged DC equivalent. It's fine for
  outer-loop gain selection, not for torque-ripple or current-loop work, and it has
  no active braking, so large down-steps are friction-limited.
- Software dead-time is checked in a model of the PWM counter, not on a scope. A gate
  driver with its own dead-time is assumed.
- Commutation follows a Hall edge within 100 us (two 50 us samples). That is up to
  about 13 electrical degrees late at 3000 RPM with 7 pole pairs.
- No sensorless start-up; a fixed-vector `ALIGN` step is used.
- The Hall->phase table and `BLDC_POLE_PAIRS` are generic and will need correcting
  per motor.
- Bus V/I protection runs in the 1 kHz loop and cannot protect the bridge from a
  short; hardware protection is required.

## Taking this to hardware

1. **Pins.** Set the `PIN_*` and `PIN_GATE_ENABLE` macros in
   [`firmware/src/config.h`](firmware/src/config.h) for your board, keeping the
   high-side/low-side-same-slice constraint (`docs/pin-map.md`).
2. **Motor.** Set `BLDC_POLE_PAIRS`, confirm the `HALL_SEQ_FORWARD_*` order and the
   `commutation.c` table with a slow open-loop spin, and set `PWM_DEADTIME_NS` from
   the gate-driver datasheet and a scope.
3. **Model (optional).** Put measured `R, L, Ke, Kt, J, B, v_bus` into
   `sim/motor_model.py` and re-run the gain sweep in `docs/tuning-guide.md`.
4. **Tune on the bench** per `docs/tuning-guide.md`, then write the final gains into
   `config.h`.
5. **Capture real logs.** Record the UART CSV for the step and disturbance tests,
   commit them under `data/` (dropping the `sim_` prefix), and swap the plots into
   this README. Replace "design target" wording with measured values shown next to
   their captures.
6. Update the status note at the top once results are real.

## License

MIT. See [LICENSE](LICENSE).

---

**Summary.** A real-time BLDC motor-control platform on the Raspberry Pi Pico:
Hall-sensor feedback, PID speed regulation, and complementary PWM for a three-phase
inverter. The focus is deterministic control-loop timing, safe output handling,
telemetry logging, and a simulation workflow for controller tuning ahead of hardware
validation. Full write-up in [`CASE_STUDY.md`](CASE_STUDY.md).
