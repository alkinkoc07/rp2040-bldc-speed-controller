"""Python mirror of firmware/src/pid.c and firmware/src/units.h.

Kept deliberately close to the C so host tests can cross-check both
implementations against the same expectations.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

# --- units.h mirror -------------------------------------------------------
HALL_SECTORS_PER_EREV = 6


def rpm_to_rad_s(rpm: float) -> float:
    return rpm * (2.0 * math.pi / 60.0)


def rad_s_to_rpm(w: float) -> float:
    return w * (60.0 / (2.0 * math.pi))


def hall_sector_dt_to_rpm(dt_s: float, pole_pairs: int) -> float:
    if dt_s <= 0.0:
        return 0.0
    erev_per_s = 1.0 / (dt_s * HALL_SECTORS_PER_EREV)
    mrev_per_s = erev_per_s / pole_pairs
    return mrev_per_s * 60.0


def hall_count_to_rpm(sector_edges: int, window_s: float, pole_pairs: int) -> float:
    if window_s <= 0.0:
        return 0.0
    erev = sector_edges / HALL_SECTORS_PER_EREV
    mrev = erev / pole_pairs
    return (mrev / window_s) * 60.0


def clampf(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


# --- pid.c mirror -------------------------------------------------------
@dataclass
class PID:
    kp: float
    ki: float
    kd: float
    dt: float
    out_min: float = 0.0
    out_max: float = 1.0
    integ_min: float = -1e30
    integ_max: float = 1e30
    d_lpf_alpha: float = 1.0

    integ: float = field(default=0.0, init=False)
    prev_meas: float = field(default=0.0, init=False)
    d_filt: float = field(default=0.0, init=False)
    initialised: bool = field(default=False, init=False)

    def __post_init__(self) -> None:
        if self.dt <= 0.0:
            self.dt = 1.0e-3
        self.reset()

    def set_output_limits(self, lo: float, hi: float) -> None:
        if hi < lo:
            lo, hi = hi, lo
        self.out_min, self.out_max = lo, hi

    def set_integrator_limits(self, lo: float, hi: float) -> None:
        if hi < lo:
            lo, hi = hi, lo
        self.integ_min, self.integ_max = lo, hi

    def set_derivative_filter(self, alpha: float) -> None:
        self.d_lpf_alpha = clampf(alpha, 0.0, 1.0)

    def reset(self) -> None:
        self.integ = 0.0
        self.prev_meas = 0.0
        self.d_filt = 0.0
        self.initialised = False

    def update(self, setpoint: float, measurement: float, dt_actual: float = -1.0) -> float:
        dt = dt_actual if dt_actual > 0.0 else self.dt
        error = setpoint - measurement

        if not self.initialised:
            self.prev_meas = measurement
            self.d_filt = 0.0
            self.initialised = True

        p_term = self.kp * error

        d_raw = -(measurement - self.prev_meas) / dt
        self.d_filt += self.d_lpf_alpha * (d_raw - self.d_filt)
        d_term = self.kd * self.d_filt
        self.prev_meas = measurement

        integ_candidate = self.integ + self.ki * error * dt
        integ_candidate = clampf(integ_candidate, self.integ_min, self.integ_max)

        out_raw = p_term + integ_candidate + d_term
        out = clampf(out_raw, self.out_min, self.out_max)

        push_high = (out_raw > self.out_max) and (error > 0.0)
        push_low = (out_raw < self.out_min) and (error < 0.0)
        if not push_high and not push_low:
            self.integ = integ_candidate

        return out
