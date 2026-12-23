# `firmware/` — Pico SDK C project

## Build

Requires the [Pico SDK](https://github.com/raspberrypi/pico-sdk) and an
`arm-none-eabi` toolchain + CMake.

```bash
export PICO_SDK_PATH=/path/to/pico-sdk       # SDK 2.x
cmake -S firmware -B firmware/build
cmake --build firmware/build -j
```

Output: `firmware/build/bldc_speed_controller.uf2` (plus `.elf/.hex/.bin/.map/.dis`).

If you do not have the SDK checked out, let CMake fetch it:

```bash
cmake -S firmware -B firmware/build -DPICO_SDK_FETCH_FROM_GIT=ON
```

## Flash

* **BOOTSEL:** hold BOOTSEL, plug in USB, copy the `.uf2` to the
  `RPI-RP2` mass-storage device.
* **SWD / picotool:** `picotool load firmware/build/bldc_speed_controller.uf2 -fx`

## Serial

* **Telemetry + commands:** hardware `uart0` on `PIN_UART_TX` / `PIN_UART_RX`
  (GPIO 12/13 by default), `UART_BAUD` (115200), 8N1.
* **`?` status / debug prints:** USB CDC (`stdio`).

Command set (newline-terminated): `R` run, `X` stop, `S<rpm>` set speed,
`C` clear faults, `?` status. See `src/main.c`.

## Source layout

| File | |
|------|--|
| `src/config.h` | **all** pin/motor/gain/threshold placeholders — start here |
| `src/units.h` | pure conversions (host-tested) |
| `src/pid.{c,h}` | PID (host-tested, mirrored by `sim/pid_sim.py`) |
| `src/commutation.{c,h}` | six-step Hall table (host-tested) |
| `src/pwm_drive.{c,h}` | 25 kHz complementary PWM |
| `src/pwm_phase.h` | dead-time and switching rules for one leg (host-tested) |
| `src/drive_cmd.h` | drive command from core 0 to core 1 (host-tested) |
| `src/tx_ring.h` | telemetry queue (host-tested) |
| `src/hall.{c,h}` | 20 kHz Hall sampler + speed estimator (host-tested with stubs) |
| `src/uart_log.{c,h}` | CSV telemetry + command parser |
| `src/safety.{c,h}` | latching fault supervisor (host-tested) |
| `src/main.c` | init, dual-core scheduling, state machine |

## Before running a motor

Read [`../docs/safety.md`](../docs/safety.md) and
[`../docs/pin-map.md`](../docs/pin-map.md). Nothing in this firmware has been
validated on hardware by the author.
