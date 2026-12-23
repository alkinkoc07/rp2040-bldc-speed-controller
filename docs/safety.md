# Safety Notes

> **This project drives a 3-phase inverter from battery or bench-supply DC
> power. Spinning motors and switching power stages can cause injury, fire,
> and equipment damage. The firmware in this repository has NOT been tested
> on hardware by the author. Treat every default as unverified.**

## Before you apply power

- [ ] Bench power supply with an adjustable **current limit** set low
      (e.g. 0.5–1 A) for first bring-up.
- [ ] A **fuse** in the DC bus rated below your inverter's safe limit.
- [ ] A physical **e-stop** / disconnect you can reach without leaning over
      the motor.
- [ ] Motor **mechanically secured** and, ideally, uncoupled from any load.
- [ ] Eye protection. Keep hands, hair, cables, and probes clear of the
      rotor.
- [ ] Verified the **gate-driver dead-time** on a scope with the motor
      disconnected. Confirm high-side and low-side of the same leg are
      never on together.
- [ ] Confirmed common ground between Pico, gate drivers, and Hall supply,
      and correct logic levels (RP2040 is 3.3 V).

## Firmware protections (defensive only — not a safety system)

`firmware/src/safety.c` latches on any of:

| Fault              | Condition                                                        | Default |
|--------------------|-----------------------------------------------------------------|---------|
| `FAULT_OVERSPEED`  | speed > `OVERSPEED_RPM`                                          | 3600 RPM |
| `FAULT_STALL`      | commanded to run but speed < `STALL_MIN_RPM` for `STALL_TIMEOUT_MS` | 120 RPM / 250 ms |
| `FAULT_HALL_INVALID` | `HALL_INVALID_STATE_LIMIT` consecutive 000/111 Hall reads     | 10 |
| `FAULT_LOOP_OVERRUN` | control tick missed its deadline (`dt > 1.8 × nominal`), or core 1 stopped sampling | — |
| `FAULT_BUS_UV/OV`  | bus voltage outside `[VBUS_MIN_V, VBUS_MAX_V]`                  | opt-in |
| `FAULT_OVERCURRENT`| bus current > `IBUS_MAX_A`                                      | opt-in |

On any latched fault, `main.c` forces the state machine to `FAULT`, which
**coasts the inverter** (all six gate signals forced low, gate-driver enable
dropped) and holds the PID in reset.
Faults clear only with the `C` command, only from `IDLE`/`FAULT`, and only
if the underlying condition is no longer present.

### Known limitations of the firmware protection

* **No hardware overcurrent / desaturation response.** `USE_ANALOG_PROTECTION`
  reads an ADC in the 1 kHz loop — far too slow to protect MOSFETs from a
  shoot-through or short. Use gate drivers with desat/OCP and a hardware
  current limit.
* Coast relies on the body diodes for freewheeling. Ensure they (or added
  Schottkys) are rated for the recirculation current.
* `pwm_drive_brake()` (active short of the low side) is compiled out unless
  `BLDC_ALLOW_BRAKE` is defined. It can pass very large currents; do not
  enable it without analysis.
* Software dead-time has only been checked in a model of the PWM counter. It is a
  fallback for a gate driver that already inserts dead-time, not a primary
  mechanism.
* The Hall commutation table in `commutation.c` is a generic pattern. A
  wrong table can command shoot-through-adjacent states or run the motor
  backwards into a mechanical stop.

## First bring-up sequence (suggested)

1. Motor disconnected. Flash firmware. Confirm telemetry header prints.
2. Scope the six gate signals. Verify carrier frequency, dead-time, and
   that no leg is ever HS+LS high together across all six Hall codes
   (force codes by hand-spinning the rotor with power off).
3. Connect the motor with the supply current-limited hard. Send `S600`
   then `R`. Expect a small twitch/rotation during `ALIGN`.
4. If it runs, sweep the setpoint slowly across 500–3000 RPM while watching
   current and temperature. Stop at the first sign of cogging, excessive
   current, or audible distress.
5. Only then start PID tuning (see [tuning-guide.md](tuning-guide.md)).
