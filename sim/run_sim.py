"""Closed-loop BLDC speed-controller simulation.

Runs the Python mirror of the firmware PID against the lumped motor model and
produces:

  * docs/img/speed_response.png     - step response with the +/-1.5 % band
  * docs/img/pwm_duty.png           - commanded duty for the same run
  * docs/img/setpoint_tracking.png  - multi-step staircase tracking
  * data/sim_*.csv                  - simulated UART-style telemetry logs

Everything produced here is SIMULATED / DEMO DATA from a generic motor model.
No hardware measurements are involved. The reported settling time / error are
properties of the model, quoted to illustrate the design intent only.

Usage:
    python sim/run_sim.py                 # write plots + CSVs in-repo
    python sim/run_sim.py --no-show       # (default in CI) don't open windows
    python sim/run_sim.py --outdir /tmp/x # redirect all output for a smoke test
"""

from __future__ import annotations

import argparse
import math
import os
from dataclasses import dataclass

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from motor_model import MotorModel, MotorParams  # noqa: E402
from pid_sim import PID  # noqa: E402

# --- fixed simulation configuration ------------------------------------
MODEL_DT = 1.0e-5  # 100 kHz model integration step [s]
PID_HZ = 1000.0  # matches firmware PID_LOOP_HZ
PWM_MAX_DUTY = 0.95  # matches firmware config.h
POLE_PAIRS = 7  # matches firmware BLDC_POLE_PAIRS
SPEED_SLEW_RPM_PER_S = 8000.0
MEAS_NOISE_RPM_STD = 4.0  # synthetic Hall speed-estimate noise
SETTLE_BAND = 0.015  # +/-1.5 % design target band
RNG_SEED = 12345

# Model-tuned starting gains from the sweep in docs/tuning-guide.md.
# These are a SIMULATION starting point and MUST be re-tuned on hardware.
# Mirrors firmware/src/config.h (PID_KP / PID_KI / PID_KD / PID_D_LPF_ALPHA).
GAINS = {"kp": 0.00060, "ki": 0.04500, "kd": 0.0000050, "d_lpf_alpha": 0.10}


@dataclass
class SimResult:
    t: np.ndarray
    setpoint: np.ndarray
    speed: np.ndarray
    duty: np.ndarray
    current: np.ndarray
    hall_state: np.ndarray


def _slew(prev: float, target: float, dt: float) -> float:
    step = SPEED_SLEW_RPM_PER_S * dt
    if target > prev + step:
        return prev + step
    if target < prev - step:
        return prev - step
    return target


def _hall_state_from_angle(theta_elec: float) -> int:
    """Map an electrical angle to a 3-bit Hall code (idealised 120-deg spacing)."""
    sector = int(theta_elec / (2.0 * math.pi) * 6.0) % 6
    # Idealised forward Hall pattern (A = bit0, B = bit1, C = bit2).
    pattern = [0b101, 0b100, 0b110, 0b010, 0b011, 0b001]
    return pattern[sector]


def simulate(segments: list[tuple[float, float]], load_profile=None) -> SimResult:
    """segments: list of (duration_s, setpoint_rpm). load_profile(t)->tau_load."""
    rng = np.random.default_rng(RNG_SEED)
    motor = MotorModel(MotorParams())
    pid = PID(dt=1.0 / PID_HZ, **GAINS)
    pid.set_output_limits(0.0, PWM_MAX_DUTY)
    pid.set_integrator_limits(0.0, PWM_MAX_DUTY)

    total_t = sum(d for d, _ in segments)
    n_steps = int(round(total_t / MODEL_DT))
    pid_decim = int(round((1.0 / PID_HZ) / MODEL_DT))

    t_arr = np.empty(n_steps)
    sp_arr = np.empty(n_steps)
    spd_arr = np.empty(n_steps)
    duty_arr = np.empty(n_steps)
    cur_arr = np.empty(n_steps)
    hall_arr = np.empty(n_steps, dtype=int)

    duty = 0.0
    sp_slewed = segments[0][1]
    theta_elec = 0.0

    def raw_setpoint(t: float) -> float:
        acc = 0.0
        for dur, val in segments:
            if t < acc + dur:
                return val
            acc += dur
        return segments[-1][1]

    for k in range(n_steps):
        t = k * MODEL_DT
        tau_load = 0.0 if load_profile is None else load_profile(t)

        sp_slewed = _slew(sp_slewed, raw_setpoint(t), MODEL_DT)

        if k % pid_decim == 0:
            meas = motor.rpm + rng.normal(0.0, MEAS_NOISE_RPM_STD)
            duty = pid.update(sp_slewed, meas, dt_actual=1.0 / PID_HZ)

        motor.step(duty, MODEL_DT, tau_load=tau_load)
        theta_elec = (theta_elec + motor.omega * POLE_PAIRS * MODEL_DT) % (2.0 * math.pi)

        t_arr[k] = t
        sp_arr[k] = sp_slewed
        spd_arr[k] = motor.rpm
        duty_arr[k] = duty
        cur_arr[k] = motor.i
        hall_arr[k] = _hall_state_from_angle(theta_elec)

    return SimResult(t_arr, sp_arr, spd_arr, duty_arr, cur_arr, hall_arr)


def settling_time_ms(res: SimResult, t0: float, final_sp: float) -> float | None:
    """First time after t0 that |speed - final_sp| stays within the band."""
    band = SETTLE_BAND * final_sp
    mask = res.t >= t0
    t = res.t[mask]
    err = np.abs(res.speed[mask] - final_sp)
    inside = err <= band
    for i in range(len(t)):
        if inside[i] and inside[i:].all():
            return (t[i] - t0) * 1e3
    return None


def steady_state_error_pct(res: SimResult, final_sp: float, tail_s: float = 0.1) -> float:
    tail = res.speed[res.t >= res.t[-1] - tail_s]
    return abs(float(np.mean(tail)) - final_sp) / final_sp * 100.0


# --- plots -----------------------------------------------------------------
def plot_step_response(res: SimResult, t_step: float, final_sp: float, path: str) -> None:
    ts = settling_time_ms(res, t_step, final_sp)
    sse = steady_state_error_pct(res, final_sp)
    band = SETTLE_BAND * final_sp

    fig, ax = plt.subplots(figsize=(8, 4.5))
    ax.plot(res.t * 1e3, res.setpoint, "--", color="0.5", label="setpoint (slew-limited)")
    ax.plot(res.t * 1e3, res.speed, color="#1f77b4", label="measured speed (model)")
    ax.axhspan(
        final_sp - band, final_sp + band, color="#2ca02c", alpha=0.12, label="+/-1.5 % design band"
    )
    if ts is not None:
        ax.axvline(
            (t_step * 1e3) + ts,
            color="#d62728",
            lw=1,
            ls=":",
            label=f"model settling ~ {ts:.0f} ms",
        )
    ax.set_xlabel("time [ms]")
    ax.set_ylabel("speed [RPM]")
    ax.set_title(f"Closed-loop step response (SIMULATED)  |  model SS error ~ {sse:.2f} %")
    ax.legend(loc="lower right", fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
    print(
        f"  {os.path.basename(path)}: model settling "
        f"{'n/a' if ts is None else f'{ts:.0f} ms'}, SS error {sse:.2f} %"
    )


def plot_duty(res: SimResult, path: str) -> None:
    fig, ax = plt.subplots(figsize=(8, 4.5))
    ax.plot(res.t * 1e3, res.duty * 100.0, color="#ff7f0e")
    ax.axhline(PWM_MAX_DUTY * 100.0, color="0.5", ls="--", lw=1, label="duty clamp (95 %)")
    ax.set_xlabel("time [ms]")
    ax.set_ylabel("commanded PWM duty [%]")
    ax.set_title("Commanded inverter duty cycle (SIMULATED)")
    ax.set_ylim(-5, 105)
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def plot_tracking(res: SimResult, path: str) -> None:
    fig, ax = plt.subplots(figsize=(8, 4.5))
    ax.plot(res.t, res.setpoint, "--", color="0.5", label="setpoint")
    ax.plot(res.t, res.speed, color="#1f77b4", label="measured speed (model)")
    ax.set_xlabel("time [s]")
    ax.set_ylabel("speed [RPM]")
    ax.set_title("Setpoint tracking across 500-3000 RPM (SIMULATED)")
    ax.legend(loc="lower right", fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


# --- CSV (simulated UART telemetry) -------------------------------------
CSV_HEADER = "t_ms,setpoint_rpm,speed_rpm,duty_pct,bus_mv,phase_current_ma,hall_state,flags"


def write_uart_csv(res: SimResult, path: str, decim_hz: float = 100.0) -> None:
    rng = np.random.default_rng(RNG_SEED + 7)
    step = int(round((1.0 / decim_hz) / MODEL_DT))
    idx = np.arange(0, len(res.t), step)
    with open(path, "w", encoding="utf-8") as f:
        f.write("# SIMULATED DATA - generated by sim/run_sim.py, not a hardware capture\n")
        f.write(CSV_HEADER + "\n")
        for i in idx:
            bus_mv = 12000.0 + rng.normal(0.0, 15.0)
            f.write(
                f"{res.t[i] * 1e3:.1f},"
                f"{res.setpoint[i]:.1f},"
                f"{res.speed[i]:.1f},"
                f"{res.duty[i] * 100.0:.2f},"
                f"{bus_mv:.0f},"
                f"{res.current[i] * 1000.0:.0f},"
                f"{int(res.hall_state[i])},"
                f"0\n"
            )
    print(f"  wrote {path} ({len(idx)} rows @ {decim_hz:.0f} Hz)")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "--outdir", default=None, help="redirect ALL output under this dir (smoke test)"
    )
    ap.add_argument("--img-dir", default=None)
    ap.add_argument("--data-dir", default=None)
    ap.add_argument(
        "--no-show", action="store_true", help="accepted for compatibility (always Agg)"
    )
    args = ap.parse_args()

    here = os.path.dirname(os.path.abspath(__file__))
    repo = os.path.dirname(here)
    if args.outdir:
        img_dir = os.path.join(args.outdir, "img")
        data_dir = os.path.join(args.outdir, "data")
    else:
        img_dir = args.img_dir or os.path.join(repo, "docs", "img")
        data_dir = args.data_dir or os.path.join(repo, "data")
    os.makedirs(img_dir, exist_ok=True)
    os.makedirs(data_dir, exist_ok=True)

    print("Simulating step 500 -> 1500 RPM ...")
    r1 = simulate([(0.15, 500.0), (0.65, 1500.0)])
    plot_step_response(
        r1, t_step=0.15, final_sp=1500.0, path=os.path.join(img_dir, "speed_response.png")
    )
    plot_duty(r1, os.path.join(img_dir, "pwm_duty.png"))
    write_uart_csv(r1, os.path.join(data_dir, "sim_step_500_to_1500rpm.csv"))

    print("Simulating step 1500 -> 3000 RPM ...")
    r2 = simulate([(0.15, 1500.0), (0.65, 3000.0)])
    write_uart_csv(r2, os.path.join(data_dir, "sim_step_1500_to_3000rpm.csv"))

    print("Simulating load disturbance at 2000 RPM ...")

    def load(t: float) -> float:
        return 8.0e-4 if 0.4 <= t < 0.7 else 0.0  # N*m step, [[PLACEHOLDER]] load

    r3 = simulate([(1.0, 2000.0)], load_profile=load)
    write_uart_csv(r3, os.path.join(data_dir, "sim_load_disturbance_2000rpm.csv"))

    print("Simulating staircase tracking ...")
    r4 = simulate([(0.25, 500.0), (0.35, 1000.0), (0.4, 2000.0), (0.4, 3000.0), (0.4, 1500.0)])
    plot_tracking(r4, os.path.join(img_dir, "setpoint_tracking.png"))

    print("Done.")


if __name__ == "__main__":
    main()
