"""Fly-by-wire control laws.

NORMAL law     pitch: stick commands load factor (g), auto-trimmed, with
               angle-of-attack, pitch-attitude, high-speed and load-factor
               protection. roll: stick commands roll rate; released stick
               holds bank up to 33 deg; bank limited to 67 deg (45 deg when a
               protection is active).
ALTERNATE law  pitch: load-factor command with load-factor limits only.
               roll: direct (stick -> aileron). No envelope protection.
DIRECT law     stick -> surface deflection, trim frozen, manual trim only.
"""
import math
from dataclasses import dataclass, field

from .config import Airframe, Gains, Limits, RHO0, DEG, G, clamp


@dataclass
class PilotInputs:
    pitch: float = 0.0          # sidestick, -1 (full forward) .. +1 (full aft)
    roll: float = 0.0           # sidestick, -1 (left) .. +1 (right)
    thrust_lever: float = None  # 0..1, used when autothrust is off
    trim_rate: float = 0.0      # manual pitch-trim switch, -1..1 (direct law)


@dataclass
class ApCommand:
    nz: float = None            # load factor demand, g
    bank: float = None          # bank angle demand, rad


@dataclass
class LawOutput:
    elevator: float
    aileron: float
    protections: set = field(default_factory=set)
    nz_cmd: float = 1.0


def _sched(s):
    """Gain schedule: inverse of dynamic pressure relative to the reference."""
    qbar = 0.5 * RHO0 * max(s.cas, 60.0) ** 2
    return clamp(Gains.qbar_ref / qbar, 0.3, 4.0)


class NzController:
    """Load-factor inner loop with integral action acting as auto-trim."""

    def __init__(self, trim=0.0):
        self.trim = trim

    def update(self, nz_cmd, s, dt):
        k = _sched(s)
        err = nz_cmd - s.nz
        lim = Airframe.elevator_limit
        out = self.trim + k * (Gains.nz_kp * err - Gains.nz_kq * s.q)
        # anti-windup: stop integrating into a saturated surface
        if not ((out >= lim and err > 0) or (out <= -lim and err < 0)):
            self.trim = clamp(self.trim + k * Gains.nz_ki * err * dt, -lim, lim)
        return clamp(out, -lim, lim)


class RollRateController:
    def __init__(self):
        self.integ = 0.0

    def update(self, p_cmd, s, dt):
        af = Airframe
        k = _sched(s)
        ff = p_cmd * (-af.Cl_p * af.b) / (af.Cl_da * 2.0 * max(s.tas, 50.0))
        err = p_cmd - s.p
        self.integ = clamp(self.integ + k * Gains.roll_ki * err * dt, -0.1, 0.1)
        return clamp(ff + k * Gains.roll_kp * err + self.integ,
                     -af.aileron_limit, af.aileron_limit)


def _nz_from_stick(stick, nz_base):
    if stick >= 0:
        return nz_base + stick * (Limits.nz_max - 1.0)
    return nz_base + stick * (1.0 - Limits.nz_min)


def _nz_base(s, bank_cap=Limits.bank_neutral):
    """1 g flight-path-holding demand, with turn compensation up to 33 deg bank."""
    phi = clamp(s.phi, -bank_cap, bank_cap)
    return math.cos(s.gamma) / math.cos(phi)


class NormalLaw:
    name = "NORMAL"

    def __init__(self, trim=0.0):
        self.pitch = NzController(trim)
        self.roll = RollRateController()
        self.phi_hold = 0.0
        self.alpha_rate = 0.0
        self.alpha_prot_active = False

    def _update_alpha_rate(self, s, dt):
        """Kinematic alpha-rate estimate: pitch rate minus flight-path rotation rate.

        Using q and nz instead of differentiating the vane signal keeps vane
        noise out of the protection loop.
        """
        omega_w = G * (s.nz - math.cos(s.gamma) * math.cos(s.phi)) / max(s.tas, 50.0)
        raw = s.q - omega_w
        self.alpha_rate += (raw - self.alpha_rate) * min(dt / Gains.alpha_rate_tau, 1.0)

    def compute(self, s, pilot: PilotInputs, ap: ApCommand, dt):
        L, K = Limits, Gains
        prot = set()
        nz_base = _nz_base(s)
        ap_pitch = ap is not None and ap.nz is not None

        # ---- pitch demand ------------------------------------------------
        stick = pilot.pitch
        overspeed = s.cas - L.vmo
        if overspeed > 0 and stick < 0:
            # high-speed protection: nose-down authority fades out above VMO
            stick *= clamp(1.0 - overspeed / K.speed_fade, 0.0, 1.0)
        nz_cmd = ap.nz if ap_pitch else _nz_from_stick(stick, nz_base)

        if overspeed > 0:                                   # automatic pull-up above VMO
            nz_cmd = max(nz_cmd, nz_base + K.k_speed * overspeed)
            prot.add("HIGH SPEED PROT")

        nz_cmd = min(nz_cmd, nz_base + K.k_theta * (L.theta_max - s.theta) - K.k_theta_q * s.q)
        nz_cmd = max(nz_cmd, nz_base + K.k_theta * (L.theta_min - s.theta) - K.k_theta_q * s.q)

        stick_aft = 0.0 if ap_pitch else max(pilot.pitch, 0.0)
        alpha_lim = L.alpha_prot + stick_aft * (L.alpha_max - L.alpha_prot)
        self._update_alpha_rate(s, dt)
        alpha_pred = s.alpha + K.alpha_lead * self.alpha_rate      # anticipate alpha growth
        nz_alpha = s.nz + K.k_alpha * (alpha_lim - alpha_pred)
        limiting = nz_alpha < nz_cmd
        if limiting:                                        # angle-of-attack protection
            nz_cmd = nz_alpha
        # annunciation latch with hysteresis so the mode does not flicker
        if limiting and s.alpha > L.alpha_prot - 1.0 * DEG:
            self.alpha_prot_active = True
        elif s.alpha < L.alpha_prot - 2.0 * DEG or pilot.pitch < -0.5:
            self.alpha_prot_active = False
        if self.alpha_prot_active:
            prot.add("ALPHA PROT")

        nz_cmd = clamp(nz_cmd, L.nz_min, L.nz_max)
        elevator = self.pitch.update(nz_cmd, s, dt)

        # ---- roll demand -------------------------------------------------
        bank_lim = L.bank_max_prot if prot else L.bank_max
        if ap is not None and ap.bank is not None:
            p_cmd = clamp(K.k_phi * (ap.bank - s.phi), -K.ap_roll_rate, K.ap_roll_rate)
            self.phi_hold = s.phi
        elif abs(pilot.roll) > 0.05:
            p_cmd = pilot.roll * L.roll_rate_max
            self.phi_hold = clamp(s.phi, -L.bank_neutral, L.bank_neutral)
        else:
            if abs(s.phi) > L.bank_neutral + 0.5 * DEG:     # spiral stability
                self.phi_hold = math.copysign(L.bank_neutral, s.phi)
            p_cmd = clamp(K.k_phi * (self.phi_hold - s.phi), -L.roll_rate_max, L.roll_rate_max)
        p_hi = K.k_phi_limit * (bank_lim - s.phi)
        p_lo = K.k_phi_limit * (-bank_lim - s.phi)
        if p_cmd > p_hi or p_cmd < p_lo:
            prot.add("BANK LIMIT")
        p_cmd = clamp(p_cmd, p_lo, p_hi)
        aileron = self.roll.update(p_cmd, s, dt)
        return LawOutput(elevator, aileron, prot, nz_cmd)


class AlternateLaw:
    name = "ALTERNATE"

    def __init__(self, trim=0.0):
        self.pitch = NzController(trim)

    def compute(self, s, pilot: PilotInputs, ap, dt):
        nz_cmd = clamp(_nz_from_stick(pilot.pitch, _nz_base(s)), Limits.nz_min, Limits.nz_max)
        elevator = self.pitch.update(nz_cmd, s, dt)
        aileron = pilot.roll * Airframe.aileron_limit
        return LawOutput(elevator, aileron, set(), nz_cmd)


class DirectLaw:
    name = "DIRECT"
    trim_rate = 0.5 * DEG       # rad/s of manual trim

    def __init__(self, trim=0.0):
        self.trim = trim

    def compute(self, s, pilot: PilotInputs, ap, dt):
        lim = Airframe.elevator_limit
        self.trim = clamp(self.trim + pilot.trim_rate * self.trim_rate * dt, -lim, lim)
        elevator = clamp(self.trim + pilot.pitch * lim, -lim, lim)
        aileron = pilot.roll * Airframe.aileron_limit
        return LawOutput(elevator, aileron, set(), float("nan"))

    @property
    def pitch_trim(self):
        return self.trim
