"""Command-line entry point.

    python -m aircraft_control                    # full demo flight
    python -m aircraft_control --scenario cruise  # autopilot climb and turn only
    python -m aircraft_control --no-plot --out results
"""
import argparse
import os

from .scenarios import SCENARIOS
from .simulation import Simulation


def main():
    ap = argparse.ArgumentParser(description="Fly-by-wire aircraft flight control system simulator")
    ap.add_argument("--scenario", choices=sorted(SCENARIOS), default="demo")
    ap.add_argument("--out", default="output", help="folder for the CSV log, event log and plot")
    ap.add_argument("--seed", type=int, default=7, help="sensor-noise random seed")
    ap.add_argument("--no-plot", action="store_true")
    args = ap.parse_args()

    os.makedirs(args.out, exist_ok=True)
    duration, pilot, events = SCENARIOS[args.scenario]()
    sim = Simulation(seed=args.seed)
    print(f"Flying scenario '{args.scenario}' for {duration:.0f} s ...\n")
    sim.run(duration, pilot, events)

    log = sim.event_log()
    print("\n".join(log))
    last = sim.rows[-1]
    print(f"\nEnd state: {last['alt_ft']:.0f} ft, {last['cas_kt']:.0f} kt, heading {last['hdg_deg']:.0f}, "
          f"law {last['law']}, crashed: {sim.aircraft.crashed}")

    csv_path = os.path.join(args.out, f"{args.scenario}_flight_data.csv")
    sim.save_csv(csv_path)
    with open(os.path.join(args.out, f"{args.scenario}_events.log"), "w") as f:
        f.write("\n".join(log) + "\n")
    print(f"\nFlight data: {csv_path}")
    if not args.no_plot:
        from .plotting import plot_flight
        png = plot_flight(sim, os.path.join(args.out, f"{args.scenario}_flight.png"))
        print(f"Plot:        {png}")


if __name__ == "__main__":
    main()
