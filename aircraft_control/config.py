"""Airframe, control-law and autopilot parameters.

The numbers describe a generic A320-class narrow-body jet in clean
configuration. All internal values are SI units and radians; the helpers
below convert to the units pilots use (knots, feet, degrees, ft/min).
"""
import math

DEG = math.pi / 180.0
KT = 0.514444          # m/s per knot
FT = 0.3048            # m per foot
FPM = FT / 60.0        # m/s per ft/min
G = 9.80665            # m/s^2
RHO0 = 1.225           # sea-level ISA density, kg/m^3


class Airframe:
    """Mass, geometry and aerodynamic model of the aircraft."""

    mass = 64_000.0            # kg
    S = 122.6                  # wing area, m^2
    b = 34.1                   # span, m
    c = 4.19                   # mean aerodynamic chord, m
    Iyy = 3.0e6                # pitch inertia, kg m^2
    Ixx = 1.3e6                # roll inertia, kg m^2

    # Lift
    CL0 = 0.25
    CL_alpha = 5.5             # per rad
    alpha_stall = 15.0 * DEG
    CL_post_stall_slope = -3.0  # per rad beyond the stall
    # Drag polar
    CD0 = 0.022
    K_induced = 0.045
    # Pitching moment (elevator positive = nose up)
    Cm0 = 0.08
    Cm_alpha = -1.0
    Cm_q = -15.0
    Cm_de = 1.2
    # Rolling moment
    Cl_p = -0.45
    Cl_da = 0.08

    # Engines (two)
    thrust_max = 2 * 120_000.0  # N at sea level
    engine_tau = 2.0            # spool-up time constant, s
    idle = 0.05                 # idle thrust fraction

    # Control surfaces
    elevator_limit = 30.0 * DEG
    elevator_rate = 40.0 * DEG  # rad/s with both hydraulic channels
    aileron_limit = 25.0 * DEG
    aileron_rate = 60.0 * DEG
    actuator_tau = 0.05         # s


class Limits:
    """Flight envelope protection limits used by the control laws."""

    alpha_prot = 11.0 * DEG
    alpha_floor = 12.0 * DEG    # autothrust goes to TOGA above this
    alpha_max = 13.5 * DEG
    theta_max = 30.0 * DEG
    theta_min = -15.0 * DEG
    bank_neutral = 33.0 * DEG   # bank is held up to here with stick released
    bank_max = 67.0 * DEG
    bank_max_prot = 45.0 * DEG  # bank limit while a protection is active
    nz_max = 2.5
    nz_min = -1.0
    vmo = 350.0 * KT            # max operating speed (CAS)
    roll_rate_max = 15.0 * DEG  # full-stick roll rate demand


class Gains:
    """Control-loop gains (tuned for the airframe above)."""

    # Load-factor (pitch) inner loop, scheduled with dynamic pressure
    nz_kp = 0.06                # rad elevator per g
    nz_ki = 0.12                # rad elevator per g-second
    nz_kq = 0.35                # rad elevator per rad/s pitch rate
    qbar_ref = 0.5 * RHO0 * (250.0 * KT) ** 2

    # Protections (outer limiters feeding the nz loop)
    k_alpha = 10.0              # g per rad of alpha margin
    alpha_lead = 2.0            # s of alpha-rate anticipation
    alpha_rate_tau = 0.3        # s, alpha-rate filter
    k_theta = 3.0               # g per rad of pitch-attitude margin
    k_theta_q = 2.0
    k_speed = 0.08              # g per m/s above VMO
    speed_fade = 15.0 * KT      # nose-down stick authority is gone at VMO + this

    # Roll
    k_phi = 1.0                 # (rad/s) per rad bank error
    k_phi_limit = 1.0
    roll_kp = 0.4
    roll_ki = 0.4

    # Autopilot
    ap_tau_gamma = 3.0          # flight-path response time, s
    ap_tau_alt = 10.0           # altitude capture time, s
    ap_tau_heading = 12.0       # heading response time, s
    ap_max_bank = 25.0 * DEG
    ap_roll_rate = 5.0 * DEG
    ap_nz_authority = 0.15      # +/- g the AP may command

    # Autothrust
    athr_kp = 0.04              # throttle per m/s
    athr_ki = 0.006


def wrap_pi(angle):
    """Wrap an angle to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x
