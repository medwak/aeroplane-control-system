"""Aircraft flight dynamics (the "real" aeroplane the computers fly).

A point-mass flight-path model with short-period pitch and roll rotational
dynamics. Yaw is assumed coordinated by a yaw damper. State is integrated
with a fixed step; 50 Hz is the intended rate.
"""
import math
from dataclasses import dataclass, replace

from .config import Airframe, G, RHO0, clamp


def isa(alt):
    """ISA troposphere: returns (temperature K, density kg/m^3)."""
    h = clamp(alt, -500.0, 11_000.0)
    temp = 288.15 - 0.0065 * h
    rho = RHO0 * (temp / 288.15) ** 4.2559
    return temp, rho


@dataclass
class AircraftState:
    north: float = 0.0      # m
    east: float = 0.0       # m
    alt: float = 3048.0     # m
    V: float = 150.0        # true airspeed, m/s
    gamma: float = 0.0      # flight-path angle, rad
    psi: float = 0.0        # heading (track), rad
    alpha: float = 0.0      # angle of attack, rad
    q: float = 0.0          # pitch rate, rad/s
    phi: float = 0.0        # bank angle, rad
    p: float = 0.0          # roll rate, rad/s
    thrust: float = 0.0     # current engine thrust, N


@dataclass
class Controls:
    elevator: float = 0.0   # rad, positive nose up
    aileron: float = 0.0    # rad, positive roll right
    throttle: float = 0.5   # 0..1


class AircraftModel:
    def __init__(self, airframe=Airframe, state=None):
        self.af = airframe
        self.s = state or AircraftState()
        self.crashed = False
        self._nz = 1.0

    # ----- aerodynamics -------------------------------------------------
    def lift_coeff(self, alpha):
        af = self.af
        if alpha <= af.alpha_stall:
            return af.CL0 + af.CL_alpha * alpha
        cl_max = af.CL0 + af.CL_alpha * af.alpha_stall
        return max(cl_max + af.CL_post_stall_slope * (alpha - af.alpha_stall), 0.3)

    def forces(self, s):
        _, rho = isa(s.alt)
        qbar = 0.5 * rho * s.V ** 2
        cl = self.lift_coeff(s.alpha)
        cd = self.af.CD0 + self.af.K_induced * cl ** 2
        return rho, qbar, qbar * self.af.S * cl, qbar * self.af.S * cd

    # ----- derived quantities ------------------------------------------
    @property
    def theta(self):
        return self.s.gamma + self.s.alpha * math.cos(self.s.phi)

    @property
    def cas(self):
        _, rho = isa(self.s.alt)
        return self.s.V * math.sqrt(rho / RHO0)

    @property
    def nz(self):
        return self._nz

    def truth(self):
        """True values of everything the sensors measure."""
        s = self.s
        _, rho = isa(s.alt)
        return {
            "cas": self.cas, "tas": s.V, "alt": s.alt, "alpha": s.alpha,
            "theta": self.theta, "phi": s.phi, "q": s.q, "p": s.p,
            "nz": self._nz, "psi": s.psi % (2 * math.pi),
            "gamma": s.gamma, "vs": s.V * math.sin(s.gamma),
        }

    # ----- integration --------------------------------------------------
    def step(self, ctl: Controls, dt: float):
        if self.crashed:
            return
        af, s = self.af, self.s
        rho, qbar, lift, drag = self.forces(s)
        weight = af.mass * G
        V = max(s.V, 20.0)

        thrust_target = clamp(ctl.throttle, af.idle, 1.0) * af.thrust_max * (rho / RHO0) ** 0.75
        thrust = s.thrust + (thrust_target - s.thrust) * min(dt / af.engine_tau, 1.0)

        V_dot = (thrust * math.cos(s.alpha) - drag) / af.mass - G * math.sin(s.gamma)
        gamma_dot = (lift * math.cos(s.phi) - weight * math.cos(s.gamma)) / (af.mass * V)
        psi_dot = lift * math.sin(s.phi) / (af.mass * V * max(math.cos(s.gamma), 0.1))
        # rotation rate of the velocity vector in the aircraft's pitch plane
        omega_w = (lift - weight * math.cos(s.gamma) * math.cos(s.phi)) / (af.mass * V)
        alpha_dot = s.q - omega_w

        cm = af.Cm0 + af.Cm_alpha * s.alpha + af.Cm_q * s.q * af.c / (2 * V) + af.Cm_de * ctl.elevator
        q_dot = qbar * af.S * af.c * cm / af.Iyy
        cl_roll = af.Cl_p * s.p * af.b / (2 * V) + af.Cl_da * ctl.aileron
        p_dot = qbar * af.S * af.b * cl_roll / af.Ixx

        self.s = replace(
            s,
            north=s.north + V * math.cos(s.gamma) * math.cos(s.psi) * dt,
            east=s.east + V * math.cos(s.gamma) * math.sin(s.psi) * dt,
            alt=s.alt + V * math.sin(s.gamma) * dt,
            V=s.V + V_dot * dt,
            gamma=s.gamma + gamma_dot * dt,
            psi=(s.psi + psi_dot * dt) % (2 * math.pi),
            alpha=s.alpha + alpha_dot * dt,
            q=s.q + q_dot * dt,
            phi=s.phi + s.p * dt,
            p=s.p + p_dot * dt,
            thrust=thrust,
        )
        self._nz = lift / weight
        if self.s.alt <= 0.0:
            self.crashed = True

    # ----- trim -------------------------------------------------------
    @classmethod
    def trimmed(cls, alt, cas, heading=0.0, airframe=Airframe):
        """Return (model, controls) in steady wings-level 1 g flight."""
        af = airframe
        _, rho = isa(alt)
        V = cas * math.sqrt(RHO0 / rho)
        qbar = 0.5 * rho * V ** 2
        cl = af.mass * G / (qbar * af.S)
        alpha = (cl - af.CL0) / af.CL_alpha
        elevator = -(af.Cm0 + af.Cm_alpha * alpha) / af.Cm_de
        drag = qbar * af.S * (af.CD0 + af.K_induced * cl ** 2)
        thrust = drag / math.cos(alpha)
        throttle = thrust / (af.thrust_max * (rho / RHO0) ** 0.75)
        state = AircraftState(alt=alt, V=V, psi=heading, alpha=alpha, thrust=thrust)
        model = cls(af, state)
        return model, Controls(elevator=elevator, aileron=0.0, throttle=throttle)
