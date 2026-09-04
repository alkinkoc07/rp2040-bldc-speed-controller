# `data/` — SIMULATED telemetry logs

> **Every file in this directory is synthetic.** It is produced by
> `sim/run_sim.py` running the Python controller mirror against the lumped
> motor model in `sim/motor_model.py`. **No hardware was involved.** Do not
> cite these as measurements.

Regenerate:

```bash
python sim/run_sim.py
```

## File format

The rows match the firmware's UART telemetry (`firmware/src/uart_log.c`), so
the same parser works on a real capture and on these files. Each file starts
with a `#` comment line, then a header row, then data rows.

| Column             | Unit  | Notes |
|--------------------|-------|-------|
| `t_ms`             | ms    | milliseconds since run start |
| `setpoint_rpm`     | RPM   | slew-limited setpoint |
| `speed_rpm`        | RPM   | estimated mechanical speed (model + synthetic noise) |
| `duty_pct`         | %     | commanded inverter duty, 0–95 |
| `bus_mv`           | mV    | simulated ~12 V bus; `-1` from firmware if unsensed |
| `phase_current_ma` | mA    | model phase current; `-1` from firmware if unsensed |
| `hall_state`       | 0–7   | 3-bit Hall code (C·4 + B·2 + A) |
| `flags`            | bits  | fault bitfield (see `firmware/src/safety.h`); `0` in sim |

Sample rate: 100 Hz (the firmware logs every `TELEM_DECIMATE`-th 1 kHz tick).

## Files

| File | Scenario |
|------|----------|
| `sim_step_500_to_1500rpm.csv`      | setpoint step 500 → 1500 RPM |
| `sim_step_1500_to_3000rpm.csv`     | setpoint step 1500 → 3000 RPM (duty saturates during accel) |
| `sim_load_disturbance_2000rpm.csv` | 2000 RPM hold with a load-torque pulse from 400–700 ms |
