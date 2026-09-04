"""Lumped electromechanical model of a Hall-commutated BLDC motor.

This is a *speed-loop tuning* model, not a phase-accurate commutation model.
The 3-phase machine is reduced to its DC-equivalent (line-to-line averaged)
parameters, which is standard practice for designing an outer speed loop:

    L * di/dt      = v_bus * duty - R * i - Ke * omega
    J * domega/dt  = Kt * i - B * omega - tau_load

State: [i (A), omega (rad/s, mechanical)]. Integrated with fixed-step RK4.

ALL parameters below are generic placeholders for a small hobby BLDC. They are
NOT measured from any specific motor. Replace them with bench measurements
(see docs/tuning-guide.md) before drawing any hardware conclusions.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class MotorParams:
    R: float = 0.50  # line-to-line resistance [ohm]        [[PLACEHOLDER]]
    L: float = 200e-6  # line-to-line inductance [H]           [[PLACEHOLDER]]
    Ke: float = 0.010  # back-EMF constant [V*s/rad]           [[PLACEHOLDER]]
    Kt: float = 0.010  # torque constant [N*m/A] (== Ke SI)    [[PLACEHOLDER]]
    J: float = 2.0e-6  # rotor + load inertia [kg*m^2]         [[PLACEHOLDER]]
    B: float = 2.0e-7  # viscous friction [N*m*s]              [[PLACEHOLDER]]
    v_bus: float = 12.0  # DC bus voltage [V]                    [[PLACEHOLDER]]
    i_max: float = 12.0  # current limit used only to clamp the model [A]


class MotorModel:
    def __init__(self, params: MotorParams | None = None) -> None:
        self.p = params or MotorParams()
        self.i = 0.0
        self.omega = 0.0  # rad/s mechanical

    def _deriv(self, i: float, omega: float, duty: float, tau_load: float) -> tuple[float, float]:
        p = self.p
        v = p.v_bus * duty
        di = (v - p.R * i - p.Ke * omega) / p.L
        dw = (p.Kt * i - p.B * omega - tau_load) / p.J
        return di, dw

    def step(self, duty: float, dt: float, tau_load: float = 0.0) -> None:
        """Advance the model by dt seconds with a held duty (0..1) and load torque."""
        duty = 0.0 if duty < 0.0 else 1.0 if duty > 1.0 else duty
        i, w = self.i, self.omega

        k1i, k1w = self._deriv(i, w, duty, tau_load)
        k2i, k2w = self._deriv(i + 0.5 * dt * k1i, w + 0.5 * dt * k1w, duty, tau_load)
        k3i, k3w = self._deriv(i + 0.5 * dt * k2i, w + 0.5 * dt * k2w, duty, tau_load)
        k4i, k4w = self._deriv(i + dt * k3i, w + dt * k3w, duty, tau_load)

        self.i = i + (dt / 6.0) * (k1i + 2 * k2i + 2 * k3i + k4i)
        self.omega = w + (dt / 6.0) * (k1w + 2 * k2w + 2 * k3w + k4w)

        # Model-only clamp so a bad gain set cannot produce absurd transients.
        if self.i > self.p.i_max:
            self.i = self.p.i_max
        elif self.i < -self.p.i_max:
            self.i = -self.p.i_max
        if self.omega < 0.0:
            self.omega = 0.0

    @property
    def rpm(self) -> float:
        return self.omega * (60.0 / (2.0 * 3.141592653589793))
