"""Time-domain dynamic towing-tank simulator in a JONSWAP spectral seaway.

Integrates coupled longitudinal surge, vertical heave, and pitch dynamics of a
sailboat flying (or hull-borne) over a realistic irregular wave train with
wave orbital velocities, free-surface ventilation breaches, hull wave-slams,
and an active PID foil-flap ride-height controller.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from .boat import BoatDesign
from .constants import DEG_TO_RAD, GRAVITY, MS_TO_KT, RHO_WATER
from .environment import SeaState, WindProfile
from .vpp import solve_steady_speed


@dataclass
class SeawayRunResult:
    boat_name: str
    tws_kt: float
    twa_deg: float
    hs_m: float
    tp_s: float
    t: np.ndarray
    x_m: np.ndarray
    speed_kt: np.ndarray
    heave_m: np.ndarray
    wave_eta_m: np.ndarray
    pitch_deg: np.ndarray
    submergence_m: np.ndarray
    flap_cl: np.ndarray
    slam_events: int
    breach_events: int
    mean_speed_kt: float
    speed_retention: float        # mean_speed_kt / flat_water_speed_kt
    rms_heave_g: float            # RMS vertical acceleration (g)
    airborne_fraction: float      # fraction of time cleanly foiling above waves without breach/slam


def simulate_seaway(
    boat: BoatDesign,
    tws_kt: float = 20.0,
    twa_deg: float = 105.0,
    sea: SeaState | None = None,
    duration_s: float = 25.0,
    dt: float = 0.02,
    gust_factor: float = 0.12,
) -> SeawayRunResult:
    """Run a 3-DOF (surge, heave, pitch) time-domain simulation in irregular waves.

    Parameters
    ----------
    boat : BoatDesign
        Sailboat design to test.
    tws_kt : float
        Mean true wind speed at 10 m (knots).
    twa_deg : float
        True wind angle (degrees).
    sea : SeaState, optional
        JONSWAP wave field. Defaults to fetch-limited sea for ``tws_kt`` (fetch=18 km).
    duration_s : float
        Simulation duration (seconds).
    dt : float
        Fixed integration time step (seconds).
    gust_factor : float
        Fractional aerodynamic gust amplitude (e.g., 0.12 = ±12% gusts).
    """
    sea_eff = sea if sea is not None else SeaState.from_wind_fetch(tws_kt, fetch_km=18.0)

    # Start from the flat-water steady-state equilibrium
    flat_pt = solve_steady_speed(boat, tws_kt=tws_kt, twa_deg=twa_deg, sea=SeaState.flat())
    v0 = max(flat_pt.speed_ms, 1.0)
    st0 = flat_pt.state

    n_steps = int(duration_s / dt) + 1
    t_arr = np.linspace(0.0, duration_s, n_steps)
    x_arr = np.zeros(n_steps)
    v_arr = np.zeros(n_steps)
    z_arr = np.zeros(n_steps)
    eta_arr = np.zeros(n_steps)
    pitch_arr = np.zeros(n_steps)
    sub_arr = np.zeros(n_steps)
    flap_arr = np.zeros(n_steps)

    # Target ride height & foil strut geometry
    m_eff = boat.total_mass_kg * 1.15  # include hydrodynamic added mass in surge/heave
    i_pitch = max(120.0, boat.total_mass_kg * ((0.27 * boat.lwl_m) ** 2) * 1.35)
    weight_n = boat.total_mass_kg * GRAVITY

    # Distance from CG/main foil to aft rudder elevator
    x_rudder = -0.45 * boat.lwl_m
    z_target = boat.ride_height_max_m * 0.88 if boat.can_foil and st0.foiling_fraction > 0.7 else 0.0
    strut_len = boat.ride_height_max_m + boat.foil_submergence_min_m * 1.15

    # State variables: position x, surge speed v, hull bottom z, heave vel w, pitch theta, pitch rate q
    x = 0.0
    v = v0
    z = z_target
    w = 0.0
    theta = 0.0
    q_rate = 0.0

    # Active PID foil-flap controller state (models AC75/F50/Vektor ride-height control)
    flap_cl = 0.0
    z_err_int = 0.0
    # Kites have slower vertical-force control latency due to 38 m elastic tether
    ctrl_rate_limit = 1.6 if boat.rig_type == "kite" else 4.2

    # Base aerodynamic drive & lift at trim (scaled dynamically with gusts & apparent wind)
    base_drive_n = max(st0.aero_drive_n, 10.0)
    base_aero_vert_n = st0.aero_vert_n
    base_drag_n = max(st0.hydro_drag_n, 10.0)

    # Foil lift-curve slope dCL/dalpha (3D finite-wing lift slope)
    ar_h = boat.aspect_ratio_hydro
    cl_alpha_main = (2.0 * math.pi * ar_h) / (ar_h + 2.2)
    ar_r = (boat.rudder_span_m ** 2) / max(boat.rudder_area_m2, 0.04)
    cl_alpha_rud = (2.0 * math.pi * ar_r) / (ar_r + 2.2)

    wind = WindProfile.from_knots(tws_kt, gust_factor=gust_factor)
    w_base_speed = max(wind.speed_at(10.0, t=0.0), 0.5)

    slam_events = 0
    breach_events = 0
    in_slam = False
    in_breach = False
    airborne_steps = 0
    az_samples: list[float] = []

    for i in range(n_steps):
        ti = float(t_arr[i])
        # Sample wave field at main foil (x) and aft rudder (x + x_rudder)
        sub_main_now = max(0.0, (strut_len - z) + 0.0)  # approximate depth for orbital attenuation
        eta_m, slope_m, u_orb_m, w_orb_m = sea_eff.sample(x, ti, depth=max(0.25, sub_main_now * 0.5))
        eta_r, _, u_orb_r, w_orb_r = sea_eff.sample(x + x_rudder, ti, depth=0.35)

        # Actual hull clearance above instantaneous wave surface, and actual foil submergence!
        clearance = z - eta_m
        sub_main = eta_m - (z - strut_len)   # depth of main foil below local free surface
        sub_rud = eta_r - (z + x_rudder * math.sin(theta) - strut_len * 0.92)

        # Record telemetry
        x_arr[i] = x
        v_arr[i] = v * MS_TO_KT
        z_arr[i] = z
        eta_arr[i] = eta_m
        pitch_arr[i] = theta / DEG_TO_RAD
        sub_arr[i] = sub_main
        flap_arr[i] = flap_cl

        # Count distinct hull wave-slam and foil-ventilation breach events
        if boat.can_foil:
            if clearance < 0.0:
                if not in_slam:
                    slam_events += 1
                    in_slam = True
            else:
                in_slam = False

            if sub_main < 0.08:
                if not in_breach:
                    breach_events += 1
                    in_breach = True
            else:
                in_breach = False

            if clearance > 0.02 and sub_main >= 0.08:
                airborne_steps += 1

        # Gust-modulated aerodynamic thrust & vertical lift
        gust_ratio = wind.speed_at(10.0, t=ti) / w_base_speed
        # Speed-dependent aero drive (scales roughly with gust^1.6 and drops as v exceeds v0)
        aero_drive = base_drive_n * (gust_ratio ** 1.55) * max(0.35, 1.0 - 0.55 * (v - v0) / max(v0, 2.0))
        aero_vert = base_aero_vert_n * (gust_ratio ** 1.5)

        # Local water inflow velocity at foils (includes wave orbital velocities!)
        v_rel_m = max(1.0, v - u_orb_m)
        q_m = 0.5 * RHO_WATER * (v_rel_m ** 2)
        v_rel_r = max(1.0, v - u_orb_r)
        q_r = 0.5 * RHO_WATER * (v_rel_r ** 2)

        # Vertical inflow angle at main foil & rudder from boat heave/pitch + wave vertical orbital velocity
        alpha_main = theta + (w_orb_m - w) / v_rel_m
        w_rud = w + x_rudder * q_rate
        alpha_rud = theta + (w_orb_r - w_rud) / v_rel_r

        if boat.can_foil and st0.foiling_fraction > 0.5:
            # Active PID ride-height controller commanding foil flap delta-CL
            # Tracks target clearance above low-pass wave surface (z_target + 0.35 * eta_m)
            z_ref = z_target + 0.35 * eta_m
            z_err = z_ref - z
            z_err_int = max(-0.5, min(0.5, z_err_int + z_err * dt))
            cl_cmd = 1.45 * z_err - 0.72 * w + 0.45 * z_err_int
            cl_cmd = max(-0.48, min(0.48, cl_cmd))
            # Actuator rate limit
            max_step = ctrl_rate_limit * dt
            flap_cl += max(-max_step, min(max_step, cl_cmd - flap_cl))

            # Ventilation lift-drop factor if foil approaches or pierces free surface!
            vent_main = 1.0 if sub_main >= 0.14 else max(0.10, sub_main / 0.14)
            vent_rud = 1.0 if sub_rud >= 0.12 else max(0.15, sub_rud / 0.12)

            # Vertical equilibrium trim force + dynamic delta lift
            f_trim_main = (weight_n - base_aero_vert_n) * 0.86
            f_trim_rud = (weight_n - base_aero_vert_n) * 0.14

            d_cl_main = max(-0.65, min(0.65, cl_alpha_main * alpha_main + flap_cl))
            # Active pitch-damping elevator flap on rudder
            flap_rud = max(-0.40, min(0.40, -2.4 * theta - 0.9 * q_rate))
            d_cl_rud = max(-0.65, min(0.65, cl_alpha_rud * alpha_rud + flap_rud))

            f_z_main = (f_trim_main + q_m * boat.foil_area_m2 * d_cl_main) * vent_main
            f_z_rud = (f_trim_rud + q_r * boat.rudder_area_m2 * d_cl_rud) * vent_rud

            # Hull wave-slam buoyancy & hydrodynamic impact drag if hull kisses/hits a wave crest!
            f_slam_z = 0.0
            f_slam_drag = 0.0
            if clearance < 0.0:
                imm = -clearance
                # Slender wave-piercing hulls experience lower slam force than wide bluff hulls
                slam_k = RHO_WATER * GRAVITY * boat.beam_wl_m * boat.lwl_m * 0.65 * boat.n_hulls
                f_slam_z = slam_k * imm + 0.35 * RHO_WATER * boat.beam_wl_m * boat.lwl_m * max(0.0, -w) * 1.5
                f_slam_drag = 0.28 * q_m * (boat.beam_wl_m * min(imm, 0.6) * boat.n_hulls) * (1.0 + 2.5 * imm)

            # Total vertical acceleration
            f_z_net = aero_vert + f_z_main + f_z_rud + f_slam_z - weight_n
            a_z = f_z_net / m_eff

            # Pitch moment about CG/main foil (rudder at x_rudder < 0 provides restoring torque!)
            m_pitch = x_rudder * (f_z_rud - f_trim_rud) - 0.18 * boat.lwl_m * f_slam_z - 0.15 * i_pitch * q_rate
            a_pitch = m_pitch / i_pitch

            # Surge drag: base quadratic foil/aero drag + wave-induced foil drag + wave-slam drag + breach drag
            drag_quad = base_drag_n * ((v_rel_m / max(v0, 1.0)) ** 1.85)
            induced_wave_drag = 0.08 * q_m * boat.foil_area_m2 * (d_cl_main ** 2)
            breach_drag = (1.0 - vent_main) * weight_n * 0.22
            a_x = (aero_drive - drag_quad - induced_wave_drag - f_slam_drag - breach_drag) / m_eff

        else:
            # Non-foiling displacement hull riding the wave surface
            imm = eta_m - z
            k_heave = RHO_WATER * GRAVITY * boat.beam_wl_m * boat.lwl_m * 0.72
            c_heave = 2.0 * 0.45 * math.sqrt(k_heave * m_eff)
            a_z = (k_heave * imm + c_heave * (w_orb_m - w)) / m_eff
            a_pitch = (18.0 * (slope_m - theta) - 6.0 * q_rate)
            # Added wave resistance proportional to wave steepness & hull beam
            wave_drag = 0.30 * RHO_WATER * GRAVITY * (boat.beam_wl_m ** 2 / boat.lwl_m) * (sea_eff.hs ** 2)
            drag_quad = base_drag_n * ((v / max(v0, 0.5)) ** 2.0)
            a_x = (aero_drive - drag_quad - wave_drag) / m_eff

        if i > int(3.0 / dt):  # ignore first 3 s transient
            az_samples.append(a_z / GRAVITY)

        # Symplectic Euler update with physical safety clamps
        v = max(0.5, v + a_x * dt)
        x += v * dt
        w += a_z * dt
        z = max(eta_m - 0.65, min(boat.ride_height_max_m + 1.8, z + w * dt))
        q_rate += a_pitch * dt
        theta = max(-0.32, min(0.32, theta + q_rate * dt))

    # Compute steady-window performance metrics (after 3 s initial transient)
    start_idx = min(n_steps - 1, int(3.0 / dt))
    mean_v_kt = float(np.mean(v_arr[start_idx:]))
    flat_kt = max(flat_pt.speed_kt, 0.1)
    rms_g = float(np.sqrt(np.mean(np.square(az_samples)))) if az_samples else 0.0
    airborne_frac = airborne_steps / max(n_steps, 1) if boat.can_foil else 0.0

    return SeawayRunResult(
        boat_name=boat.name,
        tws_kt=tws_kt,
        twa_deg=twa_deg,
        hs_m=sea_eff.hs,
        tp_s=sea_eff.tp,
        t=t_arr,
        x_m=x_arr,
        speed_kt=v_arr,
        heave_m=z_arr,
        wave_eta_m=eta_arr,
        pitch_deg=pitch_arr,
        submergence_m=sub_arr,
        flap_cl=flap_arr,
        slam_events=slam_events,
        breach_events=breach_events,
        mean_speed_kt=mean_v_kt,
        speed_retention=mean_v_kt / flat_kt,
        rms_heave_g=rms_g,
        airborne_fraction=airborne_frac,
    )
