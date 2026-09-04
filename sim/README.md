# `sim/` — controller simulation & tuning workflow

A pure-Python closed-loop simulation used to pick starting PID gains and to
generate the plots and CSV logs in this repo. It is **not** hardware-in-the-loop
and it is **not** a validation of the firmware — it is a design aid.

## What's here

| File | Role |
|------|------|
| `motor_model.py` | Lumped DC-equivalent BLDC model (RK4). Generic placeholder parameters. |
| `pid_sim.py`     | Line-by-line Python mirror of `firmware/src/pid.c` and `units.h`. |
| `run_sim.py`     | Runs the scenarios, writes `docs/img/*.png` and `data/sim_*.csv`. |

The mirror in `pid_sim.py` is what the host tests in `tests/` exercise, so
the simulated controller and the firmware controller stay behaviourally
identical.

## Run

```bash
python -m venv .venv && source .venv/bin/activate
pip install -r sim/requirements.txt
python sim/run_sim.py                 # writes plots + CSVs into the repo
python sim/run_sim.py --outdir /tmp/s # smoke test, writes nothing into the repo
```

## Outputs

* `docs/img/speed_response.png` — 500 → 1500 RPM step, ±1.5 % band, model
  settling annotation.
* `docs/img/pwm_duty.png` — commanded duty for the same run.
* `docs/img/setpoint_tracking.png` — 500 → 1000 → 2000 → 3000 → 1500 RPM
  staircase.
* `data/sim_*.csv` — simulated UART telemetry (see `data/README.md`).

## Model caveats

* Line-to-line averaged DC-equivalent — **not** a phase-accurate six-step
  commutation model. Fine for outer-loop bandwidth/gain selection, wrong for
  torque-ripple or current-loop work.
* The motor only ever *drives*; there is no active braking, so large
  down-steps are friction-limited and slow (visible in the staircase plot).
* Parameters in `MotorParams` are generic for "a small hobby BLDC" and are
  not measured from any specific motor.
