"""Closed-loop simulation: aircraft model + flight control computer + pilot."""
import csv
import math

from .config import DEG, FPM, FT, KT
from .control_laws import PilotInputs
from .dynamics import AircraftModel
from .fcc import FlightControlComputer
from .sensors import Sensed


class Simulation:
    def __init__(self, alt_ft=10_000, cas_kt=250, heading_deg=0.0, dt=0.02, seed=7):
        self.dt = dt
        self.t = 0.0
        self.aircraft, trim = AircraftModel.trimmed(alt_ft * FT, cas_kt * KT, heading_deg * DEG)
        self.fcc = FlightControlComputer(trim, seed=seed)
        self.controls = trim
        self.rows = []
        # one frame so the FCC has voted sensor data before anyone engages the AP
        self.fcc.step(0.0, self.aircraft.truth(), PilotInputs(), dt)

    def run(self, duration, pilot=None, events=(), log_every=0.1):
        """pilot(t, crew_view, fcc) -> PilotInputs; events: [(time, fn(sim), label)]."""
        pending = sorted(events, key=lambda e: e[0])
        next_log = self.t
        end = self.t + duration
        while self.t < end - 1e-9 and not self.aircraft.crashed:
            while pending and pending[0][0] <= self.t + 1e-9:
                t_ev, fn, label = pending.pop(0)
                self.fcc.fws.event(self.t, "EVENT", label)
                fn(self)
            # the crew flies on their own displays and standby instruments
            crew_view = Sensed(self.aircraft.truth(), {})
            inputs = pilot(self.t, crew_view, self.fcc) if pilot else PilotInputs()
            self.controls = self.fcc.step(self.t, self.aircraft.truth(), inputs, self.dt)
            self.aircraft.step(self.controls, self.dt)
            self.t += self.dt
            if self.t >= next_log - 1e-9:
                self._log(inputs)
                next_log += log_every
        if self.aircraft.crashed:
            self.fcc.fws.event(self.t, "WARNING", "GROUND IMPACT")
        return self

    def _log(self, inputs):
        a, s = self.aircraft, self.aircraft.s
        st = self.fcc.status()
        ap = self.fcc.autopilot
        self.rows.append({
            "t": round(self.t, 2),
            "alt_ft": s.alt / FT,
            "cas_kt": a.cas / KT,
            "vs_fpm": s.V * math.sin(s.gamma) / FPM,
            "alpha_deg": s.alpha / DEG,
            "theta_deg": a.theta / DEG,
            "phi_deg": s.phi / DEG,
            "hdg_deg": s.psi / DEG,
            "nz": a.nz,
            "nz_cmd": self.fcc.last_output.nz_cmd,
            "elevator_deg": self.controls.elevator / DEG,
            "aileron_deg": self.controls.aileron / DEG,
            "throttle": self.controls.throttle,
            "thrust_kN": s.thrust / 1000,
            "stick_pitch": inputs.pitch,
            "stick_roll": inputs.roll,
            "law": st["law"],
            "ap": st["ap"],
            "athr": st["athr"],
            "protections": st["prot"],
            "tgt_alt_ft": ap.tgt_alt / FT if ap.engaged and ap.tgt_alt is not None else "",
            "tgt_hdg_deg": ap.tgt_hdg / DEG if ap.engaged and ap.tgt_hdg is not None else "",
        })

    def save_csv(self, path):
        with open(path, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(self.rows[0].keys()))
            w.writeheader()
            for r in self.rows:
                w.writerow({k: (f"{v:.4f}" if isinstance(v, float) else v) for k, v in r.items()})

    def event_log(self):
        return [f"{t:7.1f}s  {lvl:<8} {msg}" for t, lvl, msg in self.fcc.fws.log]
