"""Flight Control Computer: sensors -> voting -> law -> actuators.

One cycle (`step`) does what a real FCC frame does:
  1. read the three ADIRUs and vote
  2. reconfigure the control law if sensor redundancy has been lost
  3. run autopilot / autothrust guidance
  4. run the active control law
  5. drive the actuators
  6. update the flight warning system
"""
import random

from .actuators import Actuator
from .autopilot import Autopilot
from .config import Airframe, Limits
from .control_laws import AlternateLaw, DirectLaw, LawOutput, NormalLaw, PilotInputs
from .dynamics import Controls
from .monitor import FlightWarningSystem
from .sensors import ADIRU, SensorVoter


class FlightControlComputer:
    AP_OVERRIDE_STICK = 0.5     # stick deflection that disconnects the AP

    def __init__(self, trim: Controls, seed=1):
        rng = random.Random(seed)
        self.adirus = [ADIRU(i + 1, rng) for i in range(3)]
        self.voter = SensorVoter()
        self.law = NormalLaw(trim.elevator)
        self.autopilot = Autopilot()
        self.fws = FlightWarningSystem()
        af = Airframe
        self.actuators = {
            "elevator": Actuator("elevator", af.elevator_limit, af.elevator_rate, af.actuator_tau),
            "aileron": Actuator("aileron", af.aileron_limit, af.aileron_rate, af.actuator_tau),
        }
        self.actuators["elevator"].position = trim.elevator
        self.throttle = trim.throttle
        self.last_output = LawOutput(trim.elevator, 0.0)
        self.sensed = None
        self.ap_cmd = None
        self.t = 0.0

    # ----- reconfiguration ----------------------------------------------------
    def _set_law(self, new_cls):
        if isinstance(self.law, new_cls):
            return
        trim = self.law.pitch_trim if isinstance(self.law, DirectLaw) else self.law.pitch.trim
        self.law = new_cls(trim)
        self.fws.event(self.t, "CAUTION", f"FLIGHT CONTROL LAW -> {self.law.name}")
        self.autopilot.disengage("AP OFF - LAW RECONFIGURATION")

    def _reconfigure(self, s):
        ir_ok = s.count("ir")
        air_ok = s.count("air")
        if ir_ok == 0:
            self._set_law(DirectLaw)
        elif air_ok < 2 and isinstance(self.law, NormalLaw):
            self._set_law(AlternateLaw)        # latched: no automatic return to NORMAL

    # ----- one frame -------------------------------------------------------------
    def step(self, t, truth, pilot: PilotInputs, dt):
        self.t = t
        s = self.voter.vote([u.read(truth) for u in self.adirus], dt)
        self.sensed = s
        self._reconfigure(s)

        ap = self.autopilot
        if ap.engaged and (abs(pilot.pitch) > self.AP_OVERRIDE_STICK or abs(pilot.roll) > self.AP_OVERRIDE_STICK):
            ap.disengage("AP OFF - PILOT TAKEOVER")
        if ap.engaged and "ALPHA PROT" in self.last_output.protections:
            ap.disengage("AP OFF - ALPHA PROT")
        self.ap_cmd = ap.compute(s, dt) if ap.engaged else None

        out = self.law.compute(s, pilot, self.ap_cmd, dt)
        self.last_output = out

        athr = ap.autothrust(s, dt)
        if athr is not None:
            self.throttle = athr
        elif pilot.thrust_lever is not None:
            self.throttle = pilot.thrust_lever

        elevator = self.actuators["elevator"].step(out.elevator, dt)
        aileron = self.actuators["aileron"].step(out.aileron, dt)

        for msg in self.voter.events:
            self.fws.event(t, "CAUTION", msg)
        for msg in ap.events:
            self.fws.event(t, "WARNING" if msg.startswith("AP OFF") else "MEMO", msg)
        self.voter.events.clear()
        ap.events.clear()
        self.fws.update(t, s, self)
        return Controls(elevator=elevator, aileron=aileron, throttle=self.throttle)

    # ----- convenience for crews / scenarios ------------------------------------
    def engage_autopilot(self):
        if isinstance(self.law, NormalLaw) and self.sensed is not None:
            self.autopilot.engage(self.sensed)
        else:
            self.fws.event(self.t, "CAUTION", "AP ENGAGE REFUSED - NOT IN NORMAL LAW")

    def status(self):
        ap = self.autopilot
        return {
            "law": self.law.name,
            "ap": f"{ap.vert_mode}/{ap.lat_mode}" if ap.engaged else "OFF",
            "athr": ap.athr_mode if ap.athr_engaged else "OFF",
            "prot": ",".join(sorted(self.last_output.protections)),
        }
