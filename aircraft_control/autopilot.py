"""Autopilot (AP) and autothrust (ATHR).

The AP does not move surfaces itself: like a modern fly-by-wire jet it
sends load-factor and bank demands into the NORMAL law, so all envelope
protections stay active while it flies.

Vertical modes: V/S (hold vertical speed) -> ALT* (capture) -> ALT (hold)
Lateral mode:   HDG (fly selected heading)
ATHR modes:     SPEED (hold selected CAS), A.FLOOR/TOGA LK (max thrust
                at high angle of attack, latched until ATHR is reset)
"""
import math

from .config import Airframe, Gains, Limits, G, FPM, FT, clamp, wrap_pi
from .control_laws import ApCommand


class Autopilot:
    def __init__(self):
        self.engaged = False
        self.vert_mode = "ALT"
        self.lat_mode = "HDG"
        self.tgt_alt = None
        self.tgt_vs = 0.0
        self.tgt_hdg = None
        self.events = []

        self.athr_engaged = False
        self.athr_mode = "SPEED"
        self.tgt_spd = 0.0
        self._athr_int = 0.5

    # ----- pilot (FCU) interface ------------------------------------------
    def engage(self, s):
        self.engaged = True
        self.tgt_alt = s.alt if self.tgt_alt is None else self.tgt_alt
        self.tgt_hdg = s.psi if self.tgt_hdg is None else self.tgt_hdg
        self.vert_mode = "ALT*" if abs(self.tgt_alt - s.alt) > 30 * FT else "ALT"
        self.events.append("AP1 ENGAGED")

    def disengage(self, reason="AP OFF"):
        if self.engaged:
            self.engaged = False
            self.events.append(reason)

    def set_altitude(self, alt, vs=1500 * FPM, current_alt=None):
        self.tgt_alt = alt
        if current_alt is not None:
            self.tgt_vs = math.copysign(abs(vs), alt - current_alt)
            self.vert_mode = "V/S"

    def set_heading(self, hdg):
        self.tgt_hdg = hdg % (2 * math.pi)

    def engage_athr(self, speed, throttle_now):
        self.athr_engaged = True
        self.athr_mode = "SPEED"
        self.tgt_spd = speed
        self._athr_int = throttle_now
        self.events.append("ATHR ENGAGED")

    def disengage_athr(self):
        if self.athr_engaged:
            self.athr_engaged = False
            self.events.append("ATHR OFF")

    # ----- guidance ---------------------------------------------------------
    def compute(self, s, dt):
        K = Gains
        err = self.tgt_alt - s.alt
        if self.vert_mode == "V/S":
            vs_cmd = self.tgt_vs
            if err * self.tgt_vs <= 0 or abs(err) < abs(s.vs) * K.ap_tau_alt:
                self.vert_mode = "ALT*"
                self.events.append("ALT* (capture)")
        if self.vert_mode in ("ALT*", "ALT"):
            vs_lim = max(abs(self.tgt_vs), 1000 * FPM)
            vs_cmd = clamp(err / K.ap_tau_alt, -vs_lim, vs_lim)
            if self.vert_mode == "ALT*" and abs(err) < 20 * FT and abs(s.vs) < 150 * FPM:
                self.vert_mode = "ALT"
                self.events.append("ALT (hold)")

        gamma_cmd = math.asin(clamp(vs_cmd / max(s.tas, 50.0), -0.25, 0.25))
        nz_trim = math.cos(s.gamma) / math.cos(clamp(s.phi, -Limits.bank_neutral, Limits.bank_neutral))
        nz = nz_trim + clamp(s.tas / (G * K.ap_tau_gamma) * (gamma_cmd - s.gamma),
                             -K.ap_nz_authority, K.ap_nz_authority)

        hdg_err = wrap_pi(self.tgt_hdg - s.psi)
        bank = clamp(s.tas / (G * K.ap_tau_heading) * hdg_err, -K.ap_max_bank, K.ap_max_bank)
        return ApCommand(nz=nz, bank=bank)

    def autothrust(self, s, dt):
        """Returns throttle demand, or None when ATHR is off."""
        if s.alpha > Limits.alpha_floor and self.athr_mode != "TOGA LK":
            self.athr_engaged = True
            self.athr_mode = "TOGA LK"
            self.events.append("A.FLOOR - TOGA THRUST")
        if not self.athr_engaged:
            return None
        if self.athr_mode == "TOGA LK":
            return 1.0
        err = self.tgt_spd - s.cas
        self._athr_int = clamp(self._athr_int + Gains.athr_ki * err * dt, Airframe.idle, 1.0)
        return clamp(self._athr_int + Gains.athr_kp * err, Airframe.idle, 1.0)
