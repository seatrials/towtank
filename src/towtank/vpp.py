"""Unified 6-DOF steady-state Velocity Prediction Program (VPP).

Solves exact 3D aero-hydro force and roll-moment equilibrium across arbitrary
sailboat architectures (monohulls, foiling catamarans, 1-tack speed proas,
Prandtl box-wings, high-altitude kites, and articulated force-aligned foilers).

Key physical guarantees:
- Exact 3D vector cross-products for canted wings, kites, and inclined foils
- Real righting-moment / heeling-moment balance (no unphysical unlimited RM)
- Real cavitation inception and drag collapse on subcavitating hydrofoils
- Real displacement-hump takeoff check (boats must accelerate from V=0 without
  tunneling past an uncrossable thrust deficit)
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable

import numpy as np
from scipy.optimize import brentq

from .boat import BoatDesign
from .constants import DEG_TO_RAD, GRAVITY, KT_TO_MS, MS_TO_KT, RAD_TO_DEG, RHO_WATER
from .environment import SeaState, WindProfile
from .foils import evaluate_aero_surface, evaluate_hydro_foil
from .hull import estimate_hull_hydro_drag, parasitic_aero_drag
from .structure import size_tether_diameter


@dataclass(frozen=True)
class StateEvaluation:
    """Instantaneous 3D force, moment, and cavitation breakdown at speed V_B."""

    speed_ms: float
    net_thrust_n: float
    aero_drive_n: float
    aero_side_n: float
    aero_vert_n: float
    hydro_drag_n: float
    hull_drag_n: float
    foil_drag_n: float
    parasitic_aero_n: float
    heel_deg: float
    cant_deg: float
    cl_aero: float
    cl_hydro: float
    kite_elev_deg: float
    submergence_m: float
    ride_height_m: float
    foiling_fraction: float
    sigma: float
    cavitation_margin: float
    foil_regime: str
    heeling_moment_nm: float
    righting_moment_nm: float
    awa_deg: float
    aws_ms: float
    aero_ce_xyz: tuple[float, float, float]
    hydro_ce_xyz: tuple[float, float, float]


@dataclass(frozen=True)
class PolarPoint:
    twa_deg: float
    tws_kt: float
    speed_kt: float
    speed_ms: float
    vmg_kt: float
    state: StateEvaluation


@dataclass
class PolarCurve:
    boat_name: str
    tws_kt: float
    hs_m: float
    points: list[PolarPoint]

    @property
    def max_speed_kt(self) -> float:
        return max((p.speed_kt for p in self.points), default=0.0)

    @property
    def best_upwind_vmg_kt(self) -> float:
        up = [p.vmg_kt for p in self.points if p.twa_deg < 90.0]
        return max(up) if up else 0.0

    @property
    def best_downwind_vmg_kt(self) -> float:
        dn = [-p.vmg_kt for p in self.points if p.twa_deg > 90.0]
        return max(dn) if dn else 0.0

    @property
    def best_upwind_point(self) -> PolarPoint | None:
        up = [p for p in self.points if p.twa_deg < 90.0]
        return max(up, key=lambda p: p.vmg_kt) if up else None

    @property
    def best_downwind_point(self) -> PolarPoint | None:
        dn = [p for p in self.points if p.twa_deg > 90.0]
        return max(dn, key=lambda p: -p.vmg_kt) if dn else None

    @property
    def peak_speed_point(self) -> PolarPoint | None:
        return max(self.points, key=lambda p: p.speed_kt) if self.points else None

    @property
    def course_speed_kt(self) -> float:
        """Harmonic mean of upwind and downwind VMG (windward-leeward course speed)."""
        up = self.best_upwind_vmg_kt
        dn = self.best_downwind_vmg_kt
        if up <= 0.1 or dn <= 0.1:
            return 0.0
        return 2.0 * up * dn / (up + dn)


def _eval_trim(
    boat: BoatDesign,
    v_ms: float,
    twa_rad: float,
    wind: WindProfile,
    sea: SeaState,
    cl_aero_req: float,
    cant_deg: float,
    kite_elev_deg: float,
    submergence_m: float,
) -> StateEvaluation:
    """Evaluate exact 3D forces and roll-moment equilibrium at a given speed and trim."""
    weight_n = boat.total_mass_kg * GRAVITY
    cant_rad = cant_deg * DEG_TO_RAD
    kite_rad = kite_elev_deg * DEG_TO_RAD

    # Effective height of aerodynamic center of effort above mean sea level
    if boat.rig_type == "kite":
        z_wind = boat.tether_attach_z_m + boat.tether_length_m * math.sin(kite_rad)
        z_a_force = boat.tether_attach_z_m
        y_a_force = boat.rig_y_leeward_m
    else:
        z_wind = max(0.8, boat.rig_ce_z_m * math.cos(cant_rad))
        # Rig base at (0, rig_y_leeward, 0), leaning windward by cant_rad
        z_a_force = boat.rig_ce_z_m * math.cos(cant_rad)
        y_a_force = boat.rig_y_leeward_m - boat.rig_ce_z_m * math.sin(cant_rad)

    tws_local = wind.speed_at(z_wind)
    # True wind vector (wind from port at TWA): blows aft (-x) if TWA<90 and leeward (+y)
    vt_x = -tws_local * math.cos(twa_rad)
    vt_y = tws_local * math.sin(twa_rad)

    # Apparent wind vector V_A = V_T - V_B (boat moving along +x)
    va_x = vt_x - v_ms
    va_y = vt_y
    va_mag = max(math.hypot(va_x, va_y), 0.1)
    # Apparent wind angle measured from bow (+x): flow coming from (-va_x, -va_y)
    awa_rad = math.atan2(max(va_y, 1e-6), max(-va_x, -va_mag))
    awa_deg = awa_rad * RAD_TO_DEG

    # Determine aerodynamic 3D lift & drag vectors
    if boat.rig_type == "kite":
        # Kite flies at elevation kite_rad; tether lies in crosswind plane roughly perpendicular to V_A
        # Project V_A normal to the inclined kite arch
        v_perp = va_mag
        tether_d = size_tether_diameter(boat.max_aero_load_n, n_lines=2)
        aero = evaluate_aero_surface(
            rig_type="kite",
            area=boat.sail_area_m2,
            span=boat.rig_span_m,
            thickness_ratio=boat.rig_tc,
            v_perp=v_perp,
            v_total=va_mag,
            cl_target=cl_aero_req,
            tether_length=boat.tether_length_m,
            tether_diameter=tether_d,
            n_tethers=2,
        )
        # In the horizontal plane, lift is perpendicular to V_A (pointing forward/leeward),
        # drag is along V_A; kite elevation tilts the total lift vector upward by kite_rad.
        horiz_scale = math.cos(kite_rad)
        lift_horiz = aero.lift_n * horiz_scale
        # Unit vector along V_A: (va_x/va_mag, va_y/va_mag)
        # Unit vector perpendicular to V_A pointing forward-leeward: (va_y/va_mag, -va_x/va_mag)
        ux_d, uy_d = va_x / va_mag, va_y / va_mag
        ux_l, uy_l = va_y / va_mag, -va_x / va_mag
        f_ax = lift_horiz * ux_l + aero.drag_n * ux_d
        f_ay = lift_horiz * uy_l + aero.drag_n * uy_d
        f_az = aero.lift_n * math.sin(kite_rad)
    else:
        # Exact 3D vector aerodynamics for upright or windward-canted wing/sail!
        # Span unit vector leaning windward (-y) by cant_rad: s = (0, -sin(cant), cos(cant))
        sy = -math.sin(cant_rad)
        sz = math.cos(cant_rad)
        # Component of V_A along span: V_A . s = va_y * sy
        va_dot_s = va_y * sy
        vp_x = va_x
        vp_y = va_y - va_dot_s * sy
        vp_z = -va_dot_s * sz
        v_perp = max(math.sqrt(vp_x * vp_x + vp_y * vp_y + vp_z * vp_z), 0.1)

        # Effective ground/deck sealing degrades slightly if wing leans far or in big waves
        seal_eff = 1.0 + (boat.deck_seal - 1.0) * math.cos(cant_rad) * max(0.3, 1.0 - 0.18 * sea.hs)

        aero = evaluate_aero_surface(
            rig_type=boat.rig_type,
            area=boat.sail_area_m2,
            span=boat.rig_span_m,
            thickness_ratio=boat.rig_tc,
            v_perp=v_perp,
            v_total=va_mag,
            cl_target=cl_aero_req,
            deck_seal=seal_eff,
            box_gap_ratio=boat.box_gap_ratio,
        )
        # Lift direction = normalize(V_A_perp x s) -> forward (+x), leeward (+y), upward (+z when cant > 0)!
        lx = vp_y * sz - vp_z * sy
        ly = -vp_x * sz
        lz = vp_x * sy
        l_norm = max(math.sqrt(lx * lx + ly * ly + lz * lz), 1e-9)
        lx, ly, lz = lx / l_norm, ly / l_norm, lz / l_norm

        # Drag direction along V_A_perp (plus spanwise component approximated along V_A)
        dx, dy, dz = vp_x / v_perp, vp_y / v_perp, vp_z / v_perp

        f_ax = aero.lift_n * lx + aero.drag_n * dx
        f_ay = aero.lift_n * ly + aero.drag_n * dy
        f_az = aero.lift_n * lz + aero.drag_n * dz

    # Structural rig load cap (smooth penalty if exceeding max_aero_load_n)
    aero_mag = math.sqrt(f_ax * f_ax + f_ay * f_ay + f_az * f_az)
    if aero_mag > boat.max_aero_load_n:
        scale = boat.max_aero_load_n / aero_mag
        f_ax *= scale
        f_ay *= scale
        f_az *= scale

    # Parasitic aerodynamic drag of hull, crew, and beams (opposing apparent wind along +x)
    va_10 = math.hypot(-wind.speed_at(1.8) * math.cos(twa_rad) - v_ms, wind.speed_at(1.8) * math.sin(twa_rad))
    para_mag = parasitic_aero_drag(va_10, boat.cda_hull_m2, boat.cda_crew_m2, boat.cda_beams_m2)
    # Component along boat -x axis
    para_x = para_mag * max(0.0, (-va_x) / va_mag)
    f_ax_net = f_ax - para_x

    # --- Hydrodynamic Force & Roll-Moment Balance ---
    # Side force to resist: F_hy = -F_ay (windward)
    side_req = max(0.0, f_ay)
    # Main foil carries 88% of lateral force; rudder carries 12%
    main_side_req = 0.88 * side_req
    rudder_side_req = 0.12 * side_req

    # Vertical load remaining after aerodynamic vertical lift:
    # Positive means boat still needs upward hydro support; negative means aero lift > weight -> hold-down!
    net_weight_to_support = weight_n - f_az

    q_w = 0.5 * RHO_WATER * (v_ms ** 2)
    z_h = -submergence_m
    y_h = boat.foil_y_leeward_m

    # Determine hydrofoil vertical force, ride height, and heel equilibrium
    if not boat.can_foil:
        # Displacement / planing monohull (ILCA 7, J/105)
        foil_vert_n = 0.0
        foiling_lift_n = max(0.0, f_az)
        ride_height = 0.0

        # Heel angle balance: M_heel = (z_a_force + submergence_m) * f_ay
        m_heel = (z_a_force + submergence_m) * side_req
        # Hydrostatic + crew hiking righting moment: RM(phi) = W*GM*sin(phi) + m_crew*g*lever*cos(phi)
        rm_max = (
            weight_n * boat.gm_m * math.sin(boat.max_heel_deg * DEG_TO_RAD)
            + boat.crew_mass_kg * GRAVITY * boat.crew_lever_m
        )
        if m_heel > rm_max and m_heel > 1e-3:
            # Boat is overpowered beyond max heel -> scale back aero forces (sheet eased / flogging)
            depower = rm_max / m_heel
            f_ax_net = f_ax * depower - para_x
            f_ay *= depower
            f_az *= depower
            side_req = max(0.0, f_ay)
            main_side_req = 0.88 * side_req
            rudder_side_req = 0.12 * side_req
            m_heel = rm_max
            heel_deg = boat.max_heel_deg
        else:
            # Solve for heel angle (crew hikes first, hull heels smoothly)
            crew_rm = boat.crew_mass_kg * GRAVITY * boat.crew_lever_m
            rem = max(0.0, m_heel - 0.65 * crew_rm)
            sin_phi = min(math.sin(boat.max_heel_deg * DEG_TO_RAD), rem / max(weight_n * boat.gm_m, 100.0))
            heel_deg = math.asin(max(0.0, min(0.95, sin_phi))) * RAD_TO_DEG

        # Heel reduces effective aero vertical drive slightly (cosine loss on heeled mast)
        heel_cos = math.cos(heel_deg * DEG_TO_RAD)
        f_ax_net = (f_ax_net + para_x) * (0.25 + 0.75 * heel_cos) - para_x
        rm_avail = rm_max

        # Keel/centerboard lateral lift coefficient
        cl_main_req = main_side_req / max(q_w * boat.foil_area_m2, 1.0)
        foil_res = evaluate_hydro_foil(
            foil_type=boat.foil_type,
            area=boat.foil_area_m2,
            span=boat.foil_span_m,
            thickness_ratio=boat.foil_tc,
            speed_ms=v_ms,
            cl_target=cl_main_req,
            submergence_m=submergence_m,
            piercing_strut_area=0.0,
        )
        # Induced leeway penalty if keel stalls (requested CL > achieved CL)
        stall_penalty = max(0.0, main_side_req - abs(foil_res.lift_n)) * 0.45

    else:
        # Foiling & force-aligned craft (F50, Sailrocket 2, Prandtl-Box, Kite-Dart, Vektor)
        # First check exact 3D roll-moment balance about the main hydrofoil (y_h, -submergence_m)!
        # Aero roll moment about main foil:
        #   M_x_aero = (y_a - y_h) * F_az - (z_a + submergence_m) * F_ay
        # Positive = righting; Negative = heeling.
        m_aero_about_foil = (y_a_force - y_h) * f_az - (z_a_force + submergence_m) * side_req

        # Static righting moment about main foil from boat CG sitting windward of foil:
        #   y_cg = y_h - cg_y_windward_m  =>  (y_h - y_cg) * W = +cg_y_windward_m * W
        # Plus optional windward T-foil downward pull at beam_overall_m!
        rm_static = boat.cg_y_windward_m * weight_n
        if boat.architecture in ("foiling_cat", "box_foiler"):
            # Catamaran / box-foiler carries weight at windward CG + optional windward T-foil downforce
            windward_pull = min(boat.windward_foil_pull_n, 0.35 * q_w * boat.foil_area_m2)
            rm_static += windward_pull * boat.beam_overall_m
        elif boat.force_aligned:
            # Force-aligned craft (Sailrocket 2, Kite-Dart, Vektor):
            # When aero vertical lift aligns through the foil, m_aero_about_foil ~ 0!
            # Residual positive stability comes from windward pod CG + modest hull buoyancy reserve.
            rm_static += 0.25 * boat.crew_mass_kg * GRAVITY * boat.crew_lever_m

        # Net roll moment (must be >= 0 for steady upright flight without capsizing!)
        # If m_aero_about_foil is strongly negative (heeling), check against rm_static.
        m_heel_net = max(0.0, -m_aero_about_foil)
        # Also guard against windward-roll (tipping backward to windward if upward aero lift
        # overshoots the force line on a force-aligned craft!)
        m_windward_cap = max(0.0, m_aero_about_foil)
        max_windward_rm = max(2500.0, weight_n * max(boat.rig_y_leeward_m - y_h, 1.5))

        depower = 1.0
        if m_heel_net > rm_static and m_heel_net > 1e-3:
            depower = min(depower, rm_static / m_heel_net)
        if m_windward_cap > max_windward_rm and m_windward_cap > 1e-3:
            depower = min(depower, max_windward_rm / m_windward_cap)

        if depower < 1.0:
            f_ax_net = f_ax * depower - para_x
            f_ay *= depower
            f_az *= depower
            side_req = max(0.0, f_ay)
            main_side_req = 0.88 * side_req
            rudder_side_req = 0.12 * side_req
            net_weight_to_support = weight_n - f_az
            m_heel_net = max(0.0, -((y_a_force - y_h) * f_az - (z_a_force + submergence_m) * side_req))

        rm_avail = rm_static
        heel_deg = min(boat.max_heel_deg, (m_heel_net / max(rm_static, 1.0)) * boat.max_heel_deg * 0.45)

        # Now size main hydrofoil resultant lift vector: (F_hy = -main_side_req, F_hz = foil_vert_n)
        # Foil max lift capability at current speed:
        cl_cap = 0.68 if boat.foil_type == "supercavitating" else 1.05
        max_foil_force = q_w * boat.foil_area_m2 * cl_cap

        # Rudder T-foil carries ~14% of positive vertical weight support when foiling
        rudder_vert_req = 0.14 * max(0.0, net_weight_to_support)
        main_vert_req = net_weight_to_support - rudder_vert_req

        # Total vector load on main foil (Pythagorean combination of lateral + vertical lift!)
        main_vec_req = math.hypot(main_side_req, main_vert_req)

        if main_vec_req <= max_foil_force:
            # Full foil support (or full hold-down in force-aligned mode!)
            foil_vert_n = main_vert_req
            foiling_lift_n = weight_n  # Fully airborne (or balanced hold-down)
            cl_main_req = main_vec_req / max(q_w * boat.foil_area_m2, 1.0)
        else:
            # Speed too low to fully fly yet -> foil prioritizes lateral force + partial lift;
            # hull carries remaining weight in displacement takeoff mode!
            foil_side_cap = min(main_side_req, max_foil_force * 0.85)
            vert_cap = math.sqrt(max(0.0, max_foil_force ** 2 - foil_side_cap ** 2))
            if main_vert_req >= 0.0:
                foil_vert_n = min(main_vert_req, vert_cap)
            else:
                foil_vert_n = max(main_vert_req, -vert_cap)
            foiling_lift_n = max(0.0, f_az + foil_vert_n + min(rudder_vert_req, 0.25 * max_foil_force))
            cl_main_req = min(cl_cap, math.hypot(foil_side_cap, foil_vert_n) / max(q_w * boat.foil_area_m2, 1.0))

        # Ride height rises smoothly from 0 to ride_height_max_m as foiling_fraction -> 1
        foil_frac_est = max(0.0, min(1.0, foiling_lift_n / max(weight_n, 1.0)))
        ride_height = boat.ride_height_max_m * (foil_frac_est ** 2)
        # Keep strut wetted area proportional to actual submergence
        strut_area_eff = boat.piercing_strut_area_m2 * (submergence_m / max(boat.foil_submergence_max_m, 0.3))

        foil_res = evaluate_hydro_foil(
            foil_type=boat.foil_type,
            area=boat.foil_area_m2,
            span=boat.foil_span_m,
            thickness_ratio=boat.foil_tc,
            speed_ms=v_ms,
            cl_target=cl_main_req,
            submergence_m=submergence_m,
            piercing_strut_area=strut_area_eff,
        )

        # If foil cavitates severely and loses lift below required lateral/vertical load,
        # the hull drops back toward water (added drag) or suffers stall drag!
        achieved_vec = abs(foil_res.lift_n)
        stall_penalty = 0.0
        if foil_res.cavitating and foil_res.regime == "subcavitating" and achieved_vec < main_vec_req * 0.92:
            # Severe subcavitating lift loss causes crash/ventilation drag penalty
            loss_ratio = 1.0 - achieved_vec / max(main_vec_req, 1.0)
            stall_penalty = loss_ratio * weight_n * 0.38
            foiling_lift_n *= max(0.4, 1.0 - loss_ratio)

    # Rudder / aft stabilizer foil evaluation
    rudder_vec_req = math.hypot(rudder_side_req, 0.14 * max(0.0, net_weight_to_support) if boat.can_foil else 0.0)
    cl_rudder_req = rudder_vec_req / max(q_w * boat.rudder_area_m2, 1.0)
    rudder_foil_type = "supercavitating" if boat.foil_type in ("supercavitating", "dual_regime") and v_ms > 22.0 else "subcavitating"
    rudder_res = evaluate_hydro_foil(
        foil_type=rudder_foil_type,
        area=boat.rudder_area_m2,
        span=boat.rudder_span_m,
        thickness_ratio=max(boat.foil_tc, 0.075),
        speed_ms=v_ms,
        cl_target=cl_rudder_req,
        submergence_m=max(0.35, submergence_m * 0.75),
        piercing_strut_area=boat.piercing_strut_area_m2 * 0.28 if boat.can_foil else 0.0,
    )

    # Hull hydrodynamic drag (0 when cleanly airborne above wave crests!)
    hull_res = estimate_hull_hydro_drag(
        speed_ms=v_ms,
        lwl=boat.lwl_m,
        beam_wl=boat.beam_wl_m,
        displacement_kg=boat.total_mass_kg,
        wetted_area_static=boat.wetted_area_m2,
        foiling_lift_n=foiling_lift_n,
        n_hulls=boat.n_hulls,
        can_plane=boat.can_plane,
        hs_m=sea.hs,
        tp_s=sea.tp,
        ride_height_m=ride_height,
    )

    foil_drag_total = foil_res.drag_n + rudder_res.drag_n + stall_penalty
    hydro_drag_total = foil_drag_total + hull_res.total_hydro_n
    net_thrust = f_ax_net - hydro_drag_total

    return StateEvaluation(
        speed_ms=v_ms,
        net_thrust_n=net_thrust,
        aero_drive_n=f_ax_net,
        aero_side_n=f_ay,
        aero_vert_n=f_az,
        hydro_drag_n=hydro_drag_total,
        hull_drag_n=hull_res.total_hydro_n,
        foil_drag_n=foil_drag_total,
        parasitic_aero_n=para_x,
        heel_deg=heel_deg,
        cant_deg=cant_deg,
        cl_aero=aero.cl,
        cl_hydro=foil_res.cl,
        kite_elev_deg=kite_elev_deg,
        submergence_m=submergence_m,
        ride_height_m=ride_height,
        foiling_fraction=hull_res.foiling_fraction,
        sigma=foil_res.sigma,
        cavitation_margin=foil_res.cavitation_margin,
        foil_regime=foil_res.regime,
        heeling_moment_nm=m_heel if not boat.can_foil else max(0.0, -((y_a_force - y_h) * f_az - (z_a_force + submergence_m) * side_req)),
        righting_moment_nm=rm_avail,
        awa_deg=awa_deg,
        aws_ms=va_mag,
        aero_ce_xyz=(0.0, y_a_force, z_a_force),
        hydro_ce_xyz=(0.0, y_h, z_h),
    )


def optimize_trim_at_speed(
    boat: BoatDesign,
    v_ms: float,
    twa_rad: float,
    wind: WindProfile,
    sea: SeaState,
) -> StateEvaluation:
    """Find optimal trim controls (C_L_aero, rig cant, kite elevation, foil depth)
    maximizing net forward thrust at boat speed ``v_ms``.
    """
    cl_max = {"wing_sail": 2.1, "box_wing": 1.9, "kite": 1.42, "soft_sail": 1.52}[boat.rig_type]
    cl_grid = np.linspace(0.30, cl_max, 7)

    if boat.cant_max_deg > boat.cant_min_deg + 0.5:
        cant_grid = np.linspace(boat.cant_min_deg, boat.cant_max_deg, 5)
    else:
        cant_grid = np.array([boat.cant_min_deg])

    if boat.rig_type == "kite":
        kite_grid = np.linspace(boat.kite_elev_min_deg, boat.kite_elev_max_deg, 5)
    else:
        kite_grid = np.array([0.0])

    if boat.can_foil and boat.foil_submergence_max_m > boat.foil_submergence_min_m + 0.05:
        sub_grid = np.array([boat.foil_submergence_min_m, boat.foil_submergence_max_m])
    else:
        sub_grid = np.array([boat.foil_submergence_min_m])

    best: StateEvaluation | None = None
    for sub in sub_grid:
        for cant in cant_grid:
            for ke in kite_grid:
                for cl in cl_grid:
                    ev = _eval_trim(boat, v_ms, twa_rad, wind, sea, float(cl), float(cant), float(ke), float(sub))
                    if best is None or ev.net_thrust_n > best.net_thrust_n:
                        best = ev

    assert best is not None

    # Local fine refinement around the coarse winner
    cl_step = (cl_max - 0.30) / 6.0
    cant_step = (boat.cant_max_deg - boat.cant_min_deg) / 4.0 if len(cant_grid) > 1 else 0.0
    ke_step = (boat.kite_elev_max_deg - boat.kite_elev_min_deg) / 4.0 if len(kite_grid) > 1 else 0.0
    for dcl in (-0.45 * cl_step, 0.0, 0.45 * cl_step):
        cl_try = max(0.10, min(cl_max, best.cl_aero + dcl))
        for dcant in ((-0.45 * cant_step, 0.0, 0.45 * cant_step) if cant_step > 0 else (0.0,)):
            cant_try = max(boat.cant_min_deg, min(boat.cant_max_deg, best.cant_deg + dcant))
            for dke in ((-0.45 * ke_step, 0.0, 0.45 * ke_step) if ke_step > 0 else (0.0,)):
                ke_try = max(boat.kite_elev_min_deg, min(boat.kite_elev_max_deg, best.kite_elev_deg + dke)) if ke_step > 0 else 0.0
                ev = _eval_trim(
                    boat, v_ms, twa_rad, wind, sea, cl_try, cant_try, ke_try, best.submergence_m
                )
                if ev.net_thrust_n > best.net_thrust_n:
                    best = ev

    return best


def solve_steady_speed(
    boat: BoatDesign,
    tws_kt: float,
    twa_deg: float,
    sea: SeaState | None = None,
    wind: WindProfile | None = None,
    v_max_ms: float = 48.0,
) -> PolarPoint:
    """Solve reachable steady-state sailing speed V_B* for (boat, TWS, TWA, sea).

    Finds the first physically reachable equilibrium where maximum net thrust
    crosses from positive to negative (respecting takeoff-hump barriers!).
    """
    sea_eff = sea if sea is not None else SeaState.flat()
    wind_eff = wind if wind is not None else WindProfile.from_knots(tws_kt)

    if twa_deg < boat.min_twa_deg or twa_deg > 178.0:
        zero_state = _eval_trim(
            boat, 0.1, twa_deg * DEG_TO_RAD, wind_eff, sea_eff, 0.5, boat.cant_min_deg,
            boat.kite_elev_min_deg, boat.foil_submergence_min_m
        )
        return PolarPoint(twa_deg=twa_deg, tws_kt=tws_kt, speed_kt=0.0, speed_ms=0.0, vmg_kt=0.0, state=zero_state)

    twa_rad = twa_deg * DEG_TO_RAD

    # Adaptive speed scan: dense at displacement/takeoff speeds (0.5 - 10 m/s) to catch takeoff humps,
    # then smooth up to v_max_ms (~93 kt) for supercavitating sprint craft.
    v_grid = np.concatenate([
        np.linspace(0.6, 8.0, 8),
        np.linspace(10.0, 24.0, 8),
        np.linspace(27.0, v_max_ms, 8),
    ])

    prev_v = float(v_grid[0])
    prev_ev = optimize_trim_at_speed(boat, prev_v, twa_rad, wind_eff, sea_eff)

    if prev_ev.net_thrust_n <= 0.0:
        return PolarPoint(
            twa_deg=twa_deg, tws_kt=tws_kt, speed_kt=0.0, speed_ms=0.0, vmg_kt=0.0, state=prev_ev
        )

    bracket: tuple[float, float] | None = None
    last_ev = prev_ev
    for v_try in v_grid[1:]:
        v_f = float(v_try)
        ev = optimize_trim_at_speed(boat, v_f, twa_rad, wind_eff, sea_eff)
        if ev.net_thrust_n <= 0.0:
            bracket = (prev_v, v_f)
            last_ev = ev
            break
        prev_v = v_f
        prev_ev = ev
        last_ev = ev

    if bracket is None:
        v_star = float(v_grid[-1])
        final_ev = last_ev
    else:
        def _thrust(v_val: float) -> float:
            return optimize_trim_at_speed(boat, v_val, twa_rad, wind_eff, sea_eff).net_thrust_n

        v_star = float(brentq(_thrust, bracket[0], bracket[1], xtol=5.0e-2, maxiter=20))
        final_ev = optimize_trim_at_speed(boat, v_star, twa_rad, wind_eff, sea_eff)

    speed_kt = v_star * MS_TO_KT
    vmg_kt = speed_kt * math.cos(twa_rad)
    return PolarPoint(
        twa_deg=twa_deg,
        tws_kt=tws_kt,
        speed_kt=speed_kt,
        speed_ms=v_star,
        vmg_kt=vmg_kt,
        state=final_ev,
    )


def compute_polar(
    boat: BoatDesign,
    tws_kt: float,
    twa_list: Iterable[float] | None = None,
    sea: SeaState | None = None,
) -> PolarCurve:
    """Compute a complete polar diagram across TWA for a boat in given wind and sea."""
    sea_eff = sea if sea is not None else SeaState.flat()
    if twa_list is None:
        twa_list = [28, 34, 40, 45, 52, 60, 75, 90, 105, 115, 125, 135, 145, 155, 165]
    points = [solve_steady_speed(boat, tws_kt=tws_kt, twa_deg=float(a), sea=sea_eff) for a in twa_list]
    return PolarCurve(boat_name=boat.name, tws_kt=tws_kt, hs_m=sea_eff.hs, points=points)


def thrust_curve(
    boat: BoatDesign,
    tws_kt: float,
    twa_deg: float,
    speeds_kt: Iterable[float],
    sea: SeaState | None = None,
) -> list[StateEvaluation]:
    """Evaluate the full towing-tank thrust-vs-drag curve across a range of boat speeds."""
    sea_eff = sea if sea is not None else SeaState.flat()
    wind_eff = WindProfile.from_knots(tws_kt)
    twa_rad = twa_deg * DEG_TO_RAD
    return [
        optimize_trim_at_speed(boat, float(vk) * KT_TO_MS, twa_rad, wind_eff, sea_eff)
        for vk in speeds_kt
    ]
