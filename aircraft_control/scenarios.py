"""Ready-made flight scenarios and a simple pilot model."""
import math

from .config import DEG, FPM, FT, KT, clamp, wrap_pi
from .control_laws import PilotInputs


class PilotModel:
    """A basic 'human pilot' that hand-flies toward a target altitude and heading.

    Works in every law: in NORMAL/ALTERNATE the stick commands g, in DIRECT
    it moves the elevator directly, so the pilot uses smaller inputs and the
    manual trim switch.
    """

    def __init__(self, alt=None, hdg=None):
        self.alt = alt
        self.hdg = hdg

    def __call__(self, s, law_name):
        alt = self.alt if self.alt is not None else s.alt
        vs_cmd = clamp((alt - s.alt) / 15.0, -1500 * FPM, 1500 * FPM)
        vs_err_fpm = (vs_cmd - s.vs) / FPM
        if law_name == "DIRECT":
            pitch = clamp(0.00002 * vs_err_fpm - 0.5 * s.q, -0.15, 0.15)
            trim = clamp(pitch * 20, -1, 1) if abs(pitch) > 0.01 else 0.0
        else:
            pitch = clamp(0.00006 * vs_err_fpm, -0.25, 0.25)
            trim = 0.0
        bank_cmd = 0.0 if self.hdg is None else clamp(1.2 * wrap_pi(self.hdg - s.psi), -25 * DEG, 25 * DEG)
        roll = clamp(2.0 * (bank_cmd - s.phi) - 0.8 * s.p, -0.45, 0.45)
        return PilotInputs(pitch=pitch, roll=roll, trim_rate=trim)


def cruise():
    """Autopilot climb and turn, nothing else."""
    def ap_setup(sim):
        f = sim.fcc
        f.engage_autopilot()
        f.autopilot.engage_athr(250 * KT, f.throttle)
        f.autopilot.set_heading(90 * DEG)
        f.autopilot.set_altitude(14_000 * FT, 2500 * FPM, sim.aircraft.s.alt)

    events = [(0.0, ap_setup, "FCU: AP1 + ATHR ON, HDG 090, ALT 14000 ft, V/S +2500")]
    return 160.0, None, events


def demo():
    """Full demonstration: autopilot, protections, sensor and hydraulic failures."""
    manual = PilotModel()
    phase = {"mode": "ap", "thrust": None}

    def pilot(t, s, fcc):
        m, thr = phase["mode"], phase["thrust"]
        if m == "full_aft":
            return PilotInputs(pitch=1.0, thrust_lever=thr)
        if m == "full_right":
            return PilotInputs(pitch=manual(s, fcc.law.name).pitch, roll=1.0, thrust_lever=thr)
        if m in ("ap", "release"):
            return PilotInputs(thrust_lever=thr)
        inputs = manual(s, fcc.law.name)
        inputs.thrust_lever = thr
        return inputs

    def set_mode(mode, **targets):
        def fn(sim):
            phase["mode"] = mode
            s = sim.fcc.sensed
            if "alt" in targets:
                manual.alt = s.alt if targets["alt"] == "here" else targets["alt"]
            if "hdg" in targets:
                manual.hdg = s.psi if targets["hdg"] == "here" else targets["hdg"]
        return fn

    def ap_setup(sim):
        f = sim.fcc
        f.engage_autopilot()
        f.autopilot.engage_athr(250 * KT, f.throttle)

    def fcu_climb(sim):
        ap = sim.fcc.autopilot
        ap.set_heading(90 * DEG)
        ap.set_altitude(14_000 * FT, 2500 * FPM, sim.fcc.sensed.alt)

    def low_energy(sim):
        ap = sim.fcc.autopilot
        ap.disengage_athr()
        phase["thrust"] = 0.0
        ap.set_altitude(20_000 * FT, 3000 * FPM, sim.fcc.sensed.alt)

    def athr_reset(sim):
        f = sim.fcc
        f.autopilot.disengage_athr()
        f.autopilot.engage_athr(250 * KT, f.throttle)

    def ap_reengage(sim):
        f = sim.fcc
        ap = f.autopilot
        ap.tgt_alt = round(f.sensed.alt / FT / 100) * 100 * FT
        ap.tgt_hdg = 90 * DEG
        phase["mode"] = "ap"
        f.engage_autopilot()

    def aoa_vane_fault(sim):
        sim.fcc.adirus[0].inject_bias("alpha", 12 * DEG)

    def adr2_fault(sim):
        sim.fcc.adirus[1].adr_failed = True
        set_mode("manual", alt="here", hdg=90 * DEG)(sim)

    def aileron_hyd(sim):
        sim.fcc.actuators["aileron"].fail_channel()

    def turn_south(sim):
        set_mode("manual", hdg=180 * DEG)(sim)

    def ir_faults(sim):
        for u in sim.fcc.adirus:
            u.ir_failed = True

    events = [
        (0.0, ap_setup, "AP1 + ATHR engaged (ALT 10000 ft, 250 kt)"),
        (5.0, fcu_climb, "FCU: HDG 090, ALT 14000 ft, V/S +2500 fpm"),
        (125.0, low_energy, "CREW ERROR: ATHR off + thrust idle, FCU ALT 20000 ft V/S +3000"),
        (185.0, set_mode("full_aft"), "PILOT: full aft sidestick (stall attempt)"),
        (195.0, set_mode("manual", alt="here", hdg="here"), "PILOT: release, hand-fly level"),
        (200.0, athr_reset, "PILOT: ATHR reset, SPD 250 kt"),
        (240.0, set_mode("full_right"), "PILOT: full right sidestick"),
        (250.0, set_mode("release"), "PILOT: sidestick released"),
        (258.0, set_mode("manual", hdg=90 * DEG), "PILOT: roll wings level, back to HDG 090"),
        (280.0, ap_reengage, "PILOT: AP1 re-engaged"),
        (300.0, aoa_vane_fault, "FAULT: ADIRU 1 AoA vane stuck (+12 deg)"),
        (320.0, adr2_fault, "FAULT: ADIRU 2 air-data part failed"),
        (340.0, aileron_hyd, "FAULT: one aileron hydraulic channel lost"),
        (350.0, turn_south, "PILOT: hand-fly turn to HDG 180"),
        (390.0, ir_faults, "FAULT: all three IR (inertial) parts failed"),
    ]
    return 480.0, pilot, events


SCENARIOS = {"demo": demo, "cruise": cruise}
