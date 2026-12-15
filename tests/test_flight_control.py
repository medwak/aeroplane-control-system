import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from aircraft_control.config import DEG, FPM, FT, KT, Limits  # noqa: E402
from aircraft_control.control_laws import PilotInputs  # noqa: E402
from aircraft_control.scenarios import demo  # noqa: E402
from aircraft_control.simulation import Simulation  # noqa: E402


def col(sim, key, after=0.0):
    return [r[key] for r in sim.rows if r["t"] >= after]


def test_hands_off_flight_is_stable():
    sim = Simulation().run(60)
    alt = col(sim, "alt_ft")
    assert max(alt) - min(alt) < 30
    assert max(abs(p) for p in col(sim, "phi_deg")) < 0.5


def test_trim_is_held_at_different_speeds():
    for cas in (180, 250, 320):
        sim = Simulation(cas_kt=cas).run(30)
        assert abs(sim.rows[-1]["vs_fpm"]) < 100, cas


def test_alpha_protection_prevents_stall():
    sim = Simulation().run(60, pilot=lambda t, s, f: PilotInputs(pitch=1.0, thrust_lever=0.0))
    assert max(col(sim, "alpha_deg")) <= Limits.alpha_max / DEG + 0.5
    assert sim.fcc.autopilot.athr_mode == "TOGA LK"   # alpha floor fired


def test_neutral_stick_returns_to_alpha_prot():
    pilot = lambda t, s, f: PilotInputs(pitch=1.0 if t < 40 else 0.0, thrust_lever=0.0)  # noqa: E731
    sim = Simulation().run(55, pilot=pilot)
    # A.FLOOR is now giving TOGA thrust, so alpha should settle at or below alpha prot
    assert max(col(sim, "alpha_deg", after=50)) < Limits.alpha_prot / DEG + 0.5


def test_bank_angle_limit():
    sim = Simulation().run(15, pilot=lambda t, s, f: PilotInputs(roll=1.0, pitch=0.3))
    assert max(col(sim, "phi_deg")) <= 67.5


def test_released_stick_returns_bank_to_33():
    sim = Simulation().run(30, pilot=lambda t, s, f: PilotInputs(roll=1.0 if t < 8 else 0.0))
    assert abs(sim.rows[-1]["phi_deg"] - 33.0) < 1.0


def test_pitch_attitude_limit():
    sim = Simulation(cas_kt=320).run(25, pilot=lambda t, s, f: PilotInputs(pitch=0.6))
    assert max(col(sim, "theta_deg")) <= 31.0


def test_high_speed_protection():
    # pilot holds full forward stick: the law fades out nose-down authority and pulls up
    sim = Simulation(cas_kt=330).run(60, pilot=lambda t, s, f: PilotInputs(pitch=-1.0, thrust_lever=0.5))
    vmo = Limits.vmo / KT
    assert max(col(sim, "cas_kt")) < vmo + 30
    assert sim.rows[-1]["cas_kt"] < vmo + 10


def test_autopilot_altitude_and_heading_capture():
    sim = Simulation()
    f = sim.fcc
    f.engage_autopilot()
    f.autopilot.engage_athr(250 * KT, f.throttle)
    f.autopilot.set_heading(90 * DEG)
    f.autopilot.set_altitude(13_000 * FT, 2000 * FPM, sim.aircraft.s.alt)
    sim.run(150)
    last = sim.rows[-1]
    assert abs(last["alt_ft"] - 13_000) < 50
    assert abs(last["hdg_deg"] - 90) < 1.0
    assert abs(last["cas_kt"] - 250) < 8
    assert f.autopilot.vert_mode == "ALT"


def test_pilot_takeover_disconnects_autopilot():
    sim = Simulation()
    sim.fcc.engage_autopilot()
    sim.run(5, pilot=lambda t, s, f: PilotInputs(pitch=0.8 if t > 2 else 0.0))
    assert not sim.fcc.autopilot.engaged


def test_single_bad_aoa_vane_is_voted_out():
    sim = Simulation()
    sim.fcc.adirus[0].inject_bias("alpha", 15 * DEG)
    sim.run(10)
    assert (0, "alpha") in sim.fcc.voter.excluded
    assert sim.fcc.law.name == "NORMAL"
    assert max(col(sim, "alpha_deg")) < 4.0     # the false AoA did not trigger protection


def test_double_adr_failure_gives_alternate_law():
    sim = Simulation()
    sim.fcc.engage_autopilot()
    sim.fcc.adirus[0].adr_failed = True
    sim.fcc.adirus[1].adr_failed = True
    sim.run(5)
    assert sim.fcc.law.name == "ALTERNATE"
    assert not sim.fcc.autopilot.engaged


def test_total_ir_failure_gives_direct_law():
    sim = Simulation()
    for u in sim.fcc.adirus:
        u.ir_failed = True
    sim.run(2)
    assert sim.fcc.law.name == "DIRECT"


def test_jammed_aileron_holds_position():
    sim = Simulation()
    sim.fcc.actuators["aileron"].jam()
    sim.run(3, pilot=lambda t, s, f: PilotInputs(roll=1.0))
    ail = col(sim, "aileron_deg")
    assert max(ail) - min(ail) < 1e-9


def test_full_demo_flight_completes_safely():
    duration, pilot, events = demo()
    sim = Simulation().run(duration, pilot, events)
    assert not sim.aircraft.crashed
    assert sim.fcc.law.name == "DIRECT"
    assert max(col(sim, "alpha_deg")) <= Limits.alpha_max / DEG + 0.5
    assert min(col(sim, "alt_ft")) > 9_000
    messages = [m for _, _, m in sim.fcc.fws.log]
    for expected in ("ALPHA PROT", "A.FLOOR - TOGA THRUST", "BANK LIMIT",
                     "ADIRU 1 ALPHA REJECTED", "FLIGHT CONTROL LAW -> ALTERNATE",
                     "FLIGHT CONTROL LAW -> DIRECT"):
        assert expected in messages, expected
