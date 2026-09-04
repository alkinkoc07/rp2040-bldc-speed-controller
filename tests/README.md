# `tests/` — host-side tests

All tests run on a development machine. No target hardware, no Pico SDK.

## Layout

| Path | What | Runner |
|------|------|--------|
| `test_pid_reference.py`     | PID clamp / integrator clamp / conditional anti-windup / derivative-on-measurement / reset / dt handling | `pytest` |
| `test_unit_conversion.py`   | RPM↔rad·s, Hall-interval→RPM, Hall-count→RPM, range round-trips | `pytest` |
| `host/test_pid.c`           | Same PID assertions, compiled against `firmware/src/pid.c` | `make` |
| `host/test_units.c`         | Same conversion assertions, compiled against `firmware/src/units.h` | `make` |
| `host/test_commutation.c`   | Six-step table: validity, 2-active-phases, +1/−1 balance, reverse = −forward | `make` |

The Python and C PID tests are intentionally kept in lock-step: `pid_sim.py`
is a direct mirror of `pid.c`, so a divergence in behaviour fails on both
sides.

## Run

```bash
# Python
pip install -r tests/requirements.txt
pytest -q tests/

# Host C
make -C tests/host          # builds and runs; non-zero exit on failure
make -C tests/host clean
```

Both are run in CI (`.github/workflows/ci.yml`).
