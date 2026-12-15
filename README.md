# Aeroplane Flight Control System

A fly-by-wire flight control system for an A320-class airliner, written in
Python, together with the flight-physics model it flies. You can run it
as a simulator. It is meant for learning and experimenting. It is not
certified avionics.

```
 Pilot sidestick / FCU                                  Aircraft
        |                                                  ^
        v                                                  |
 +-------------+   +------------------------------+   +-----------+
 | Autopilot + |-->|  Flight Control Computer     |-->| Actuators |
 | Autothrust  |   |  NORMAL / ALTERNATE / DIRECT |   | (elev/ail)|
 +-------------+   +------------------------------+   +-----------+
        ^                 ^              |
        |        +-----------------+     v
        +--------| Sensor voting   |  Flight Warning System
                 | 3 x ADIRU       |  (WARNING / CAUTION / MEMO)
                 +-----------------+
```

## Modules (`aircraft_control/`)

| File | What it does |
|---|---|
| `config.py` | Airframe data, protection limits, and all loop gains |
| `dynamics.py` | Flight physics: ISA atmosphere, lift/drag/stall, short-period pitch, roll, engines, trim solver |
| `sensors.py` | Three ADIRUs (air data + inertial) with noise, fault injection (bias, freeze, failure), and median voting that rejects bad units |
| `actuators.py` | Hydraulic actuators with rate limits, lag, dual channels, jam and loss failures |
| `control_laws.py` | **NORMAL** law (load-factor command, auto-trim, protections for alpha, pitch, bank, high speed and g), **ALTERNATE** law, **DIRECT** law |
| `autopilot.py` | AP modes V/S → ALT* → ALT and HDG. ATHR modes SPEED and A.FLOOR/TOGA LK |
| `fcc.py` | Flight Control Computer frame: vote → reconfigure law → AP → law → actuators → warnings |
| `monitor.py` | Flight Warning System (STALL, OVERSPEED, BANK ANGLE, law and actuator cautions, protection memos) |
| `simulation.py` | Closed-loop 50 Hz simulation, CSV logging |
| `scenarios.py` | Pilot model, `demo` and `cruise` scenarios |
| `plotting.py` | Six-panel flight-data plot |

## Envelope protection (NORMAL law)

| Protection | Limit |
|---|---|
| Angle of attack | Holds 11° (alpha prot) when the stick is released, 13.5° max with full aft stick. A.FLOOR gives TOGA thrust above 12° |
| Pitch attitude | +30° / −15° |
| Bank | Held up to 33° when the stick is released, 67° max (45° while a protection is active) |
| Load factor | +2.5 g / −1.0 g |
| High speed | Above VMO (350 kt) nose-down authority fades out and the law pulls up automatically |

## Run it

```bash
pip install matplotlib pytest          # matplotlib is only needed for the plot
python -m aircraft_control             # full demo flight → output/
python -m aircraft_control --scenario cruise
python -m pytest tests                 # 15 tests
```

The demo flies 480 s:
1. Autopilot climb from 10,000 to 14,000 ft with a turn to heading 090.
2. Crew error (thrust idle during a climb): alpha protection, then the AP disconnects.
3. Full aft stick: alpha is held at 13.5°, A.FLOOR gives TOGA thrust, no stall.
4. Full right stick: bank is limited to 67°. When the stick is released, bank returns to 33°.
5. AP re-engaged. One AoA vane gets stuck (+12°), is voted out, and the law stays NORMAL.
6. A second air-data failure drops the law to ALTERNATE. An aileron hydraulic channel is lost.
7. All inertial references fail. The law drops to DIRECT and the pilot flies with manual trim.

## Using it in your own code

```python
from aircraft_control.simulation import Simulation
from aircraft_control.control_laws import PilotInputs
from aircraft_control.config import DEG, FT, KT, FPM

sim = Simulation(alt_ft=8000, cas_kt=230)
fcc = sim.fcc
fcc.engage_autopilot()
fcc.autopilot.engage_athr(250 * KT, fcc.throttle)
fcc.autopilot.set_altitude(12_000 * FT, 2000 * FPM, sim.aircraft.s.alt)
fcc.autopilot.set_heading(270 * DEG)
sim.run(120)

fcc.adirus[0].inject_bias("alpha", 20 * DEG)      # fault injection
sim.run(30, pilot=lambda t, s, f: PilotInputs(pitch=0.3))
print(sim.event_log())
```
