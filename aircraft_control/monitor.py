"""Flight Warning System: turns aircraft and system state into crew alerts.

WARNING (red, master warning) - immediate action required
CAUTION (amber, master caution) - awareness, later action
MEMO    (green/info)            - mode and status information
"""
import math

from .config import DEG, FPM, FT, KT, Limits, Airframe


class FlightWarningSystem:
    def __init__(self):
        self.active = {}        # message -> level
        self.log = []           # (time, level, message)

    def event(self, t, level, message):
        self.log.append((t, level, message))

    def _conditions(self, s, fcc):
        law = fcc.law.name
        c = {}
        stall_alpha = Airframe.alpha_stall - 1.5 * DEG if law != "NORMAL" else Limits.alpha_max + 1.0 * DEG
        if s.alpha > stall_alpha:
            c["STALL STALL"] = "WARNING"
        if s.cas > Limits.vmo + 4 * KT:
            c["OVERSPEED"] = "WARNING"
        if abs(s.phi) > 45 * DEG:
            c["BANK ANGLE"] = "WARNING"
        if s.alt < 2500 * FT and s.vs < -3000 * FPM:
            c["SINK RATE - PULL UP"] = "WARNING"
        if law == "ALTERNATE":
            c["F/CTL ALTN LAW (PROT LOST)"] = "CAUTION"
        if law == "DIRECT":
            c["F/CTL DIRECT LAW - USE MAN PITCH TRIM"] = "CAUTION"
        for name, act in fcc.actuators.items():
            if act.status != "OK":
                c[f"F/CTL {name.upper()} {act.status}"] = "CAUTION"
        ap = fcc.autopilot
        if ap.engaged and ap.vert_mode == "ALT" and abs(ap.tgt_alt - s.alt) > 250 * FT:
            c["ALTITUDE ALERT"] = "CAUTION"
        if ap.athr_mode == "TOGA LK" and ap.athr_engaged:
            c["A.FLOOR / TOGA LK"] = "MEMO"
        for p in fcc.last_output.protections:
            c[p] = "MEMO"
        return c

    def update(self, t, s, fcc):
        now = self._conditions(s, fcc)
        for msg, level in now.items():
            if msg not in self.active:
                self.event(t, level, msg)
        for msg in list(self.active):
            if msg not in now:
                self.event(t, "CLEAR", msg)
        self.active = now

    @property
    def master_warning(self):
        return "WARNING" in self.active.values()

    @property
    def master_caution(self):
        return "CAUTION" in self.active.values()
