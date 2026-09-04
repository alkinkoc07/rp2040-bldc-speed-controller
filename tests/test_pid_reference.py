"""Host-side tests for the PID reference implementation (mirror of pid.c).

Covers: output clamping, explicit integrator clamping, conditional
anti-windup (integration pauses while the output is saturated in the
direction of the error), derivative-on-measurement (no setpoint kick),
dt handling, and reset. Kept in lock-step with tests/host/test_pid.c.
"""

import math

import pytest

from pid_sim import PID

WIDE = 1.0e9


def make_pid(**kw):
    p = PID(
        kp=kw.get("kp", 0.0),
        ki=kw.get("ki", 0.0),
        kd=kw.get("kd", 0.0),
        dt=kw.get("dt", 1e-3),
        d_lpf_alpha=kw.get("d_lpf_alpha", 1.0),
    )
    p.set_output_limits(kw.get("out_min", 0.0), kw.get("out_max", 1.0))
    p.set_integrator_limits(kw.get("i_min", -WIDE), kw.get("i_max", WIDE))
    return p


def test_output_never_exceeds_limits():
    p = make_pid(kp=10.0, ki=0.1, out_min=0.0, out_max=0.95)
    for sp, meas in [(3000, 0), (0, 3000), (1500, 1500), (5000, -1000)]:
        assert 0.0 <= p.update(sp, meas) <= 0.95


def test_negative_output_limit_respected():
    p = make_pid(kp=1.0, out_min=-0.5, out_max=0.5)
    assert p.update(0.0, 1000.0) == pytest.approx(-0.5)


def test_integrator_hard_clamp_isolated():
    """With the output unsaturated, integ still cannot pass its explicit clamp."""
    p = make_pid(kp=0.0, ki=1.0, i_min=0.0, i_max=0.30, out_max=WIDE)
    for _ in range(2000):
        p.update(100.0, 0.0)
    assert p.integ == pytest.approx(0.30, abs=1e-9)
    assert p.update(100.0, 0.0) == pytest.approx(0.30, abs=1e-9)


def test_conditional_anti_windup_bounds_integrator_and_recovers_fast():
    """Integrator may creep up to (out_max - p_term) but not to its hard clamp,
    and the output leaves saturation almost immediately once the error flips."""
    p = make_pid(kp=0.0, ki=0.05, i_min=0.0, i_max=1.0, out_max=0.30)
    for _ in range(4000):
        p.update(100.0, 0.0)  # persistent positive error, output pinned at 0.30
    assert 0.25 < p.integ < 0.35, "integ stops near out_max, nowhere near i_max=1.0"

    recovered_at = None
    for k in range(20):
        if p.update(0.0, 100.0) < 0.30:  # error now negative
            recovered_at = k
            break
    assert recovered_at is not None and recovered_at <= 1


def test_integration_pauses_when_proportional_alone_saturates():
    p = make_pid(kp=0.01, ki=0.1, out_max=1.0)
    for _ in range(50):
        p.update(3000.0, 0.0)  # p_term = 30 >> out_max, so integ must not move
    assert p.integ == 0.0


def test_no_derivative_kick_on_setpoint_step():
    p = make_pid(kd=1.0, out_min=-WIDE, out_max=WIDE)
    p.update(0.0, 0.0)
    assert p.update(1000.0, 0.0) == pytest.approx(0.0, abs=1e-9)


def test_derivative_responds_to_measurement_change():
    p = make_pid(kd=1.0, dt=1e-3, out_min=-WIDE, out_max=WIDE)
    p.update(0.0, 0.0)
    assert p.update(0.0, 10.0) < 0.0  # measurement rose -> d/dt(-meas) < 0


def test_derivative_filter_attenuates():
    unfilt = make_pid(kd=1.0, dt=1e-3, d_lpf_alpha=1.0, out_min=-WIDE, out_max=WIDE)
    filt = make_pid(kd=1.0, dt=1e-3, d_lpf_alpha=0.1, out_min=-WIDE, out_max=WIDE)
    unfilt.update(0.0, 0.0)
    filt.update(0.0, 0.0)
    assert abs(filt.update(0.0, 10.0)) < abs(unfilt.update(0.0, 10.0))


def test_reset_clears_state_but_keeps_gains():
    p = make_pid(kp=0.0, ki=0.1, out_max=WIDE)
    for _ in range(20):
        p.update(1000.0, 0.0)
    assert p.integ > 0.0
    p.reset()
    assert p.integ == 0.0 and p.d_filt == 0.0 and not p.initialised
    assert p.ki == 0.1


def test_dt_actual_overrides_nominal():
    p = make_pid(kp=0.0, ki=1.0, dt=1e-3, out_min=-WIDE, out_max=WIDE)
    p.update(10.0, 0.0, dt_actual=0.5)  # 10 * 1 * 0.5
    assert p.integ == pytest.approx(5.0)


def test_zero_error_holds_output_constant():
    p = make_pid(kp=0.02, ki=0.05, kd=0.001)
    p.update(1500.0, 1500.0)
    a = p.update(1500.0, 1500.0)
    b = p.update(1500.0, 1500.0)
    assert a == pytest.approx(b) and math.isfinite(a)
