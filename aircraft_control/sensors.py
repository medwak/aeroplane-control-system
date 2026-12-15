"""Triple-redundant Air Data / Inertial Reference Units and voting.

Each ADIRU has an air-data part (ADR: airspeed, altitude, angle of attack)
and an inertial part (IR: attitude, rates, load factor, heading, flight
path). The voter takes the median of the healthy units, and a unit whose
value stays away from the others for longer than `persist` seconds is
excluded for that parameter for the rest of the flight.
"""
import math
import random
import statistics

from .config import DEG, FPM, KT, FT, wrap_pi

# name: (noise std-dev, disagreement tolerance, group)
PARAMS = {
    "cas":   (0.2 * KT, 10.0 * KT, "air"),
    "tas":   (0.2 * KT, 12.0 * KT, "air"),
    "alt":   (2.0 * FT, 200.0 * FT, "air"),
    "alpha": (0.05 * DEG, 2.5 * DEG, "air"),
    "theta": (0.02 * DEG, 2.0 * DEG, "ir"),
    "phi":   (0.02 * DEG, 2.0 * DEG, "ir"),
    "q":     (0.05 * DEG, 3.0 * DEG, "ir"),
    "p":     (0.05 * DEG, 3.0 * DEG, "ir"),
    "nz":    (0.003, 0.2, "ir"),
    "psi":   (0.05 * DEG, 3.0 * DEG, "ir"),
    "gamma": (0.02 * DEG, 2.0 * DEG, "ir"),
    "vs":    (5.0 * FPM, 500.0 * FPM, "ir"),
}
ANGULAR = {"psi"}


class ADIRU:
    def __init__(self, uid, rng: random.Random):
        self.uid = uid
        self.rng = rng
        self.adr_failed = False
        self.ir_failed = False
        self.faults = {}           # param -> ("bias", value) | ("freeze", None)
        self._last = {}

    def inject_bias(self, param, value):
        self.faults[param] = ("bias", value)

    def inject_freeze(self, param):
        self.faults[param] = ("freeze", None)

    def read(self, truth):
        out = {}
        for name, (noise, _, group) in PARAMS.items():
            failed = self.adr_failed if group == "air" else self.ir_failed
            if failed:
                out[name] = None
                continue
            value = truth[name] + self.rng.gauss(0.0, noise)
            fault = self.faults.get(name)
            if fault and fault[0] == "bias":
                value += fault[1]
            elif fault and fault[0] == "freeze":
                value = self._last.get(name, value)
            self._last[name] = value
            out[name] = value
        return out


class Sensed:
    """Voted sensor data with attribute access (s.alpha, s.cas ...)."""

    def __init__(self, values, sources):
        self.__dict__.update(values)
        self.sources = sources

    def count(self, group):
        return min(n for k, n in self.sources.items() if PARAMS[k][2] == group)


class SensorVoter:
    def __init__(self, n_units=3, persist=1.0):
        self.n = n_units
        self.persist = persist
        self.excluded = set()          # (unit index, param)
        self.timers = {}
        self.last_good = {}
        self.disagree = set()          # params where the last two units disagree
        self.events = []               # new messages for the warning system

    def _diff(self, param, a, b):
        return abs(wrap_pi(a - b)) if param in ANGULAR else abs(a - b)

    def _median(self, param, values):
        if param in ANGULAR:
            ref = values[0]
            return (ref + statistics.median(wrap_pi(v - ref) for v in values)) % (2 * math.pi)
        return statistics.median(values)

    def vote(self, readings, dt):
        values, sources = {}, {}
        for param, (_, tol, _) in PARAMS.items():
            valid = [(i, r[param]) for i, r in enumerate(readings)
                     if r[param] is not None and (i, param) not in self.excluded]
            if len(valid) >= 3:
                med = self._median(param, [v for _, v in valid])
                for i, v in valid:
                    key = (i, param)
                    if self._diff(param, v, med) > tol:
                        self.timers[key] = self.timers.get(key, 0.0) + dt
                        if self.timers[key] > self.persist:
                            self.excluded.add(key)
                            self.events.append(f"ADIRU {i + 1} {param.upper()} REJECTED")
                    else:
                        self.timers[key] = 0.0
                valid = [(i, v) for i, v in valid if (i, param) not in self.excluded]

            n = len(valid)
            if n >= 2:
                vals = [v for _, v in valid]
                if n == 2 and self._diff(param, vals[0], vals[1]) > tol:
                    # two sources disagree: no way to know which is right
                    key = ("pair", param)
                    self.timers[key] = self.timers.get(key, 0.0) + dt
                    if self.timers[key] > self.persist and param not in self.disagree:
                        self.disagree.add(param)
                        self.events.append(f"{param.upper()} DISAGREE")
                value = self._median(param, vals)
            elif n == 1:
                value = valid[0][1]
            else:
                value = self.last_good.get(param, 0.0)
            if param in self.disagree:
                n = min(n, 1)
            values[param] = value
            self.last_good[param] = value
            sources[param] = n
        return Sensed(values, sources)
