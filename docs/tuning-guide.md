# PID Tuning Guide

The gains in `config.h` (`PID_KP`, `PID_KI`, `PID_KD`, `PID_D_LPF_ALPHA`)
are a **simulation starting point only**. They were picked with the sweep
below against the generic model in `sim/motor_model.py` and **must be
re-tuned on your motor**.

## 1. Get a model (optional but recommended)

Measure or estimate for your motor + load and edit `sim/motor_model.py`
(`MotorParams`):

| Symbol | Meaning | How to get it |
|--------|---------|---------------|
| `R`    | line-to-line resistance | milliohm meter across two phases |
| `L`    | line-to-line inductance | LCR meter across two phases |
| `Ke`   | back-EMF constant [V·s/rad] | spin motor, measure V<sub>ll,pk</sub> vs mechanical ω |
| `Kt`   | torque constant | ≈ `Ke` in SI units |
| `J`    | rotor + load inertia | spin-down test, or CAD estimate |
| `B`    | viscous friction | steady-state current at no load vs speed |
| `v_bus`| DC bus voltage | measure |
| `BLDC_POLE_PAIRS` | rotor pole pairs | count magnets / 2, or count Hall periods per turn |

## 2. Sweep in simulation

```bash
python - <<'PY'
import sys
sys.path.insert(0, "sim")
import run_sim as R
best = None
for kp in [0.0006, 0.0008, 0.001, 0.0013]:
  for ki in [0.03, 0.045, 0.06, 0.08]:
    for kd in [5e-6, 1.2e-5, 2.5e-5]:
      R.GAINS = {"kp": kp, "ki": ki, "kd": kd, "d_lpf_alpha": 0.1}
      r = R.simulate([(0.15, 500.0), (0.9, 1500.0)])
      ts = R.settling_time_ms(r, 0.15, 1500.0)
      ov = (r.speed[r.t >= 0.15].max() - 1500.0) / 1500.0 * 100
      sse = R.steady_state_error_pct(r, 1500.0)
      if ts and ov < 8 and sse < 1.0 and (best is None or ts < best[0]):
        best = (ts, ov, sse, kp, ki, kd)
print(best)
PY
```

The sweep picks `ki=0.08` (~147 ms on this step). The committed defaults keep the
same `kp` and `kd` with a lower integral gain:
`kp=0.00060, ki=0.04500, kd=0.0000050, d_lpf_alpha=0.10`, which in the model
gives ~122–163 ms settling on 1000-RPM up-steps (~183 ms for 1500 → 3000 RPM)
with ~2 % overshoot at most and <0.1 % steady-state error. **These are model properties, not measurements.**

## 3. Tune on hardware

Work at a fixed mid-range setpoint (e.g. `S1500`) with the bus
current-limited and the motor unloaded.

1. **Start conservative.** Zero `Ki` and `Kd`. Raise `Kp` until the speed
   responds crisply to `S` changes but does not buzz/oscillate. Back off
   ~30 %.
2. **Add `Ki`** to remove steady-state error. Increase until recovery from a
   setpoint step is quick without a slow oscillation. If it winds up on big
   steps, the conditional anti-windup should contain it — check
   `PID_INTEG_MIN/MAX`.
3. **Add `Kd`** sparingly to damp overshoot. Because the derivative acts on
   measurement, Hall quantisation shows up here as noise — keep
   `PID_D_LPF_ALPHA` low (0.05–0.20) and `Kd` small.
4. **Check the whole range.** Re-verify at 500 RPM and 3000 RPM; a small
   BLDC is fairly linear but friction dominates more at low speed.
5. **Check disturbance rejection.** Apply and remove a hand load; the speed
   dip and recovery time matter as much as the step response.
6. **Log it.** Capture the UART CSV (see the README serial format) for each
   candidate gain set and keep the captures — those become your real
   "expected results".

## 4. Things that are not the gains

If you cannot get a clean response, check these first:

* Wrong Hall→commutation table (`commutation.c`) — the single most common
  cause of rough running.
* Wrong `BLDC_POLE_PAIRS` — makes the speed estimate off by an integer
  factor, so the loop chases the wrong number.
* Dead-time too short (shoot-through, hot bridge) or too long (torque ripple,
  audible whine).
* Slew limit `SPEED_SLEW_RPM_PER_S` set so low that it, not the loop,
  dominates the response.
* Speed-estimate filter (`HALL_SPEED_LPF_ALPHA`) too heavy — adds lag the
  loop cannot tune away.
