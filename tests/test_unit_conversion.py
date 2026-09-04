"""Host-side tests for the unit-conversion helpers (mirror of units.h)."""

import math

import pytest

from pid_sim import (
    hall_count_to_rpm,
    hall_sector_dt_to_rpm,
    rad_s_to_rpm,
    rpm_to_rad_s,
)

POLE_PAIRS = 7  # must match firmware BLDC_POLE_PAIRS / config.h


def test_rpm_rad_s_roundtrip():
    for rpm in [0.0, 500.0, 1234.5, 3000.0]:
        assert rad_s_to_rpm(rpm_to_rad_s(rpm)) == pytest.approx(rpm, rel=1e-9)


def test_rpm_to_rad_s_known_value():
    # 60 RPM == 1 rev/s == 2*pi rad/s
    assert rpm_to_rad_s(60.0) == pytest.approx(2.0 * math.pi, rel=1e-12)


def test_hall_sector_dt_zero_and_negative_are_safe():
    assert hall_sector_dt_to_rpm(0.0, POLE_PAIRS) == 0.0
    assert hall_sector_dt_to_rpm(-1e-3, POLE_PAIRS) == 0.0


def test_hall_sector_dt_known_value():
    # One mechanical rev = 6 sectors/erev * pole_pairs erev.
    # If each sector edge is 1 ms apart: sector rate = 1000/s
    # -> erev/s = 1000/6, mrev/s = 1000/(6*7), RPM = that * 60.
    expected = (1000.0 / (6.0 * POLE_PAIRS)) * 60.0
    assert hall_sector_dt_to_rpm(1e-3, POLE_PAIRS) == pytest.approx(expected, rel=1e-9)


def test_hall_count_matches_sector_dt():
    """A fixed cadence of sector edges must give the same RPM both ways."""
    dt = 400e-6  # 2500 sector edges per second
    window = 0.05
    edges = round(window / dt)
    a = hall_sector_dt_to_rpm(dt, POLE_PAIRS)
    b = hall_count_to_rpm(edges, window, POLE_PAIRS)
    assert b == pytest.approx(a, rel=1e-6)


def test_hall_count_window_guard():
    assert hall_count_to_rpm(10, 0.0, POLE_PAIRS) == 0.0


@pytest.mark.parametrize(
    "rpm",
    [500.0, 1000.0, 1500.0, 2000.0, 2500.0, 3000.0],
)
def test_speed_range_conversions_are_finite_and_monotonic(rpm):
    w = rpm_to_rad_s(rpm)
    assert math.isfinite(w) and w > 0.0
    # dt between sector edges at this speed, then convert back.
    erev_per_s = rpm / 60.0 * POLE_PAIRS
    sector_rate = erev_per_s * 6.0
    dt = 1.0 / sector_rate
    assert hall_sector_dt_to_rpm(dt, POLE_PAIRS) == pytest.approx(rpm, rel=1e-6)
