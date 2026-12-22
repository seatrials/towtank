"""Aerodynamic and hydrodynamic lifting-surface physics models.

Includes:
- Reynolds-dependent laminar/turbulent skin friction (ITTC-1957 & Hoerner form factor)
- Rigid flapped wing sails, soft sails, Prandtl closed-box wings, and tethered kites
- Subcavitating hydrofoils with Brockett pressure-envelope cavitation inception & drag collapse
- Base-ventilated / supercavitating parabolic-wedge hydrofoils (Tulin linearized theory)
- Dual-regime staged hydrofoils (smooth handoff from subcavitating to supercavitating)
- 3D lifting-line induced drag with deck/ground sealing, Prandtl biplane factor,
  and free-surface depth effect (image-vortex Froude correction)
"""

from __future__ import annotations

from dataclasses import dataclass
import math

from .constants import GRAVITY, NU_AIR, NU_WATER, P_ATM, P_VAPOR, RHO_AIR, RHO_WATER


def cf_ittc57(re: float) -> float:
    """ITTC-1957 model-ship correlation turbulent skin-friction coefficient."""
    re_eff = max(float(re), 1.0e4)
    return 0.075 / ((math.log10(re_eff) - 2.0) ** 2)


def foil_profile_cd0(re: float, thickness_ratio: float, laminar_frac: float = 0.35) -> float:
    """2D zero-lift profile drag coefficient for a smooth streamlined section.

    Combines flat-plate laminar/turbulent friction with Hoerner's thickness form factor:
        C_d0 = 2 * C_f * (1 + 2*(t/c) + 60*(t/c)^4)
    """
    re_eff = max(float(re), 2.0e4)
    cf_turb = cf_ittc57(re_eff)
    cf_lam = 1.328 / math.sqrt(re_eff)
    cf = laminar_frac * cf_lam + (1.0 - laminar_frac) * cf_turb
    tc = max(0.03, min(float(thickness_ratio), 0.30))
    form = 1.0 + 2.0 * tc + 60.0 * (tc ** 4)
    return 2.0 * cf * form


def prandtl_box_k(gap_to_span: float) -> float:
    """Prandtl's Best Wing System (1924) induced-drag factor for a closed box-wing.

    For a closed biplane box-wing of gap h and span b, the ratio of induced drag
    to an equivalent-span planar monoplane wing of the same total lift is well
    approximated by Frediani's fit to Prandtl's exact solution:
        k_box = (1 + 0.45 * (h/b)) / (1.04 + 2.81 * (h/b))
    """
    hb = max(0.05, min(float(gap_to_span), 1.0))
    return (1.0 + 0.45 * hb) / (1.04 + 2.81 * hb)


def free_surface_induced_factor(submergence_depth: float, chord: float, froude_c: float) -> float:
    """Induced-drag & lift-slope correction near a free water surface.

    At high chord Froude number (Fn_c > 2), the free surface behaves as a
    constant-pressure boundary (anti-image vortex), which INCREASES induced drag
    as depth/chord -> 0 (Wadlin & Christopher / Breslin biplane-image model).
    """
    hc = max(float(submergence_depth) / max(float(chord), 0.05), 0.15)
    # High-Fn anti-image factor: approaches 1 + 1/(1 + 4*(h/c)^2) as Fn_c -> inf
    hi_fn_weight = (froude_c ** 2) / (froude_c ** 2 + 1.5)
    anti_image = 1.0 + 0.55 / (1.0 + 3.2 * (hc ** 1.6))
    return 1.0 + hi_fn_weight * (anti_image - 1.0)


@dataclass(frozen=True)
class AeroPolarResult:
    cl: float
    cd: float
    cd_profile: float
    cd_induced: float
    cd_extra: float
    lift_n: float
    drag_n: float
    re: float
    effective_ar: float


def evaluate_aero_surface(
    rig_type: str,
    area: float,
    span: float,
    thickness_ratio: float,
    v_perp: float,
    v_total: float,
    cl_target: float,
    deck_seal: float = 1.0,
    box_gap_ratio: float = 0.25,
    tether_length: float = 0.0,
    tether_diameter: float = 0.0025,
    n_tethers: int = 2,
) -> AeroPolarResult:
    """Evaluate 3D aerodynamic lift and drag for any sail/wing/box-wing/kite.

    Parameters
    ----------
    rig_type : str
        One of ``'soft_sail'``, ``'wing_sail'``, ``'box_wing'``, ``'kite'``.
    area : float
        Total aerodynamic planform area (m^2).
    span : float
        Aerodynamic span (m). For ``'box_wing'``, span of one wing plane.
    thickness_ratio : float
        Section thickness-to-chord ratio t/c.
    v_perp : float
        Apparent wind speed component perpendicular to span (m/s).
    v_total : float
        Total apparent wind speed (m/s).
    cl_target : float
        Requested lift coefficient (clamped to physical C_L_max for the rig type).
    deck_seal : float
        Effective aspect-ratio multiplier from endplate / deck sealing (1.0 to 1.45).
    box_gap_ratio : float
        Gap-to-span ratio h/b for ``'box_wing'``.
    tether_length, tether_diameter, n_tethers : float, float, int
        Tether geometry for ``'kite'`` rigs (contributes real cylindrical wire drag).
    """
    v_p = max(float(v_perp), 0.1)
    v_t = max(float(v_total), v_p)
    area_eff = max(float(area), 0.5)
    span_eff = max(float(span), 0.5)

    # Mean geometric chord
    if rig_type == "box_wing":
        # Two staggered wings each of area/2 and span b
        chord = (0.5 * area_eff) / span_eff
        ar_geom = (span_eff ** 2) / area_eff  # based on total area S and span b
        # Prandtl box-wing effective AR: S_total lift over span b gets k_box reduction
        k_ind = prandtl_box_k(box_gap_ratio)
        ar_eff = (ar_geom * deck_seal) / k_ind
        cl_max = 1.95
        re = v_p * chord / NU_AIR
        cd0 = foil_profile_cd0(re, thickness_ratio, laminar_frac=0.40) + 0.004
        # Real endplate skin-friction & corner-interference drag penalty
        endplate_area = 2.0 * (box_gap_ratio * span_eff) * chord
        cd_extra = (endplate_area / area_eff) * foil_profile_cd0(re, 0.08, laminar_frac=0.25) * 1.15
    elif rig_type == "wing_sail":
        chord = area_eff / span_eff
        ar_eff = (span_eff ** 2 / area_eff) * deck_seal
        cl_max = 2.15
        re = v_p * chord / NU_AIR
        # Multi-element slotted wing sail (F50 / AC75 / Sailrocket class)
        cd0 = foil_profile_cd0(re, thickness_ratio, laminar_frac=0.45) + 0.005
        cd_extra = 0.0
    elif rig_type == "kite":
        chord = area_eff / span_eff
        # Projected span loss due to kite arch (~0.86)
        ar_eff = (span_eff ** 2 / area_eff) * 0.86
        cl_max = 1.45
        re = v_p * chord / NU_AIR
        cd0 = foil_profile_cd0(re, max(thickness_ratio, 0.13), laminar_frac=0.15) + 0.018
        # Real tether cylindrical drag (C_D_cyl ~ 1.05 for braided Dyneema,
        # integrated assuming uniform apparent wind along tether -> 0.55 effective velocity factor
        # because line lower end moves at V_B while upper end sees V_A)
        tether_area = n_tethers * tether_diameter * max(tether_length, 0.0)
        cd_extra = 1.05 * 0.65 * (tether_area / area_eff)
    else:  # soft_sail
        chord = area_eff / span_eff
        ar_eff = (span_eff ** 2 / area_eff) * deck_seal
        cl_max = 1.55
        re = v_p * chord / NU_AIR
        # Soft dacron/membrane sail + mast wake + battens
        cd0 = foil_profile_cd0(re, max(thickness_ratio, 0.10), laminar_frac=0.10) + 0.022
        cd_extra = 0.0

    cl = max(-cl_max, min(float(cl_target), cl_max))

    # Viscous camber / separation drag rise near C_L_max
    cl_norm = abs(cl) / max(cl_max, 0.5)
    cd_visc_lift = 0.014 * (cl ** 2) + (0.045 * (max(0.0, cl_norm - 0.72) ** 2))
    cd_profile = cd0 + cd_visc_lift

    # 3D induced drag
    e_oswald = 0.90 if rig_type in ("wing_sail", "box_wing") else 0.82
    cd_induced = (cl ** 2) / (math.pi * max(ar_eff, 0.5) * e_oswald)

    cd = cd_profile + cd_induced + cd_extra

    # Dynamic pressure: lift acts on v_perp^2; profile drag includes spanwise flow v_t * v_p
    q_perp = 0.5 * RHO_AIR * (v_p ** 2)
    q_drag = 0.5 * RHO_AIR * (v_t * v_p)
    lift_n = q_perp * area_eff * cl
    drag_n = q_drag * area_eff * (cd_profile + cd_extra) + q_perp * area_eff * cd_induced

    return AeroPolarResult(
        cl=cl,
        cd=cd,
        cd_profile=cd_profile,
        cd_induced=cd_induced,
        cd_extra=cd_extra,
        lift_n=lift_n,
        drag_n=drag_n,
        re=re,
        effective_ar=ar_eff,
    )


@dataclass(frozen=True)
class HydroPolarResult:
    cl: float
    cd: float
    lift_n: float
    drag_n: float
    sigma: float
    sigma_inception: float
    cavitation_margin: float   # > 0 means cavitation-free (for subcavitating)
    cavitating: bool
    regime: str                # "subcavitating", "supercavitating", "transition"
    ld_ratio: float


def cavitation_number(speed_ms: float, submergence_m: float) -> float:
    """Local cavitation number sigma = (p_atm + rho*g*h - p_v) / (0.5 * rho * V^2)."""
    q = 0.5 * RHO_WATER * max(float(speed_ms), 0.1) ** 2
    p_local = P_ATM + RHO_WATER * GRAVITY * max(float(submergence_m), 0.05)
    return (p_local - P_VAPOR) / q


def _sigmoid(x: float) -> float:
    """Numerically safe logistic sigmoid."""
    if x >= 60.0:
        return 1.0
    if x <= -60.0:
        return 0.0
    return 1.0 / (1.0 + math.exp(-x))


def subcavitating_cp_min(cl: float, thickness_ratio: float) -> float:
    """Magnitude of minimum pressure coefficient (-C_p,min) for a laminar hydrofoil.

    Calibrated to Brockett (1966) cavitation buckets for NACA 63/64 & Eppler
    high-speed hydrofoil sections:
      - At t/c = 0.070, C_L = 0.25 -> -C_p,min ~ 0.275 (cavitation onset ~52-54 kt)
      - At t/c = 0.085, C_L = 0.45 -> -C_p,min ~ 0.44  (cavitation onset ~42-44 kt)
    """
    tc = max(0.04, float(thickness_ratio))
    acl = abs(float(cl))
    return 1.75 * tc + 0.55 * acl + 0.22 * (acl ** 2)


def evaluate_hydro_foil(
    foil_type: str,
    area: float,
    span: float,
    thickness_ratio: float,
    speed_ms: float,
    cl_target: float,
    submergence_m: float = 0.7,
    piercing_strut_area: float = 0.0,
    strut_tc: float = 0.09,
    ventilation_depth_m: float = 0.12,
) -> HydroPolarResult:
    """Evaluate hydrodynamic lift, drag, and cavitation state of a lifting foil.

    Parameters
    ----------
    foil_type : str
        One of ``'subcavitating'``, ``'supercavitating'``, ``'dual_regime'``.
    area : float
        Submerged lifting foil planform area (m^2).
    span : float
        Submerged lifting foil span (m).
    thickness_ratio : float
        Foil thickness-to-chord ratio t/c (constrained by structural bending).
    speed_ms : float
        Boat water speed (m/s).
    cl_target : float
        Requested hydrodynamic lift coefficient.
    submergence_m : float
        Mean foil submergence depth below free surface (m).
    piercing_strut_area : float
        Additional wetted area of surface-piercing vertical strut(s) (m^2).
    strut_tc : float
        Thickness ratio of piercing strut(s).
    ventilation_depth_m : float
        Minimum submergence before free-surface air entrainment degrades lift.
    """
    v = max(float(speed_ms), 0.1)
    area_eff = max(float(area), 0.04)
    span_eff = max(float(span), 0.2)
    chord = area_eff / span_eff
    ar = (span_eff ** 2) / area_eff
    re = v * chord / NU_WATER
    q = 0.5 * RHO_WATER * (v ** 2)

    fn_c = v / math.sqrt(GRAVITY * max(chord, 0.05))
    fs_factor = free_surface_induced_factor(submergence_m, chord, fn_c)

    sigma = cavitation_number(v, submergence_m)

    # Piercing strut viscous + spray drag (Hoerner surface-piercing spray drag)
    strut_drag_n = 0.0
    if piercing_strut_area > 0.0:
        re_strut = v * max(chord * 1.1, 0.12) / NU_WATER
        cd_strut = foil_profile_cd0(re_strut, strut_tc, laminar_frac=0.35)
        # Spray drag proportional to (t/c)^2 * chord^2 * q (Hoerner Ch. 10)
        c_spray = 0.14 * (strut_tc ** 2) * (chord ** 2)
        strut_drag_n = q * (piercing_strut_area * cd_strut + c_spray)

    # Free-surface ventilation loss if foil comes too close to surface
    vent_factor = 1.0
    if submergence_m < ventilation_depth_m:
        vent_factor = max(0.35, submergence_m / max(ventilation_depth_m, 1e-3))

    def _eval_subcav(cl_req: float, tc_val: float, area_val: float, ar_val: float) -> HydroPolarResult:
        cl_max = 1.15 * vent_factor
        cl = max(-cl_max, min(cl_req, cl_max))
        sigma_inc = subcavitating_cp_min(cl, tc_val)
        margin = sigma - sigma_inc

        cd0 = foil_profile_cd0(re, tc_val, laminar_frac=0.45) + 0.0025
        cd_visc = 0.009 * (cl ** 2)
        cd_ind = fs_factor * (cl ** 2) / (math.pi * max(ar_val, 0.5) * 0.90)

        cavitating = margin < 0.0
        if cavitating:
            # Sheet cavitation onset: lift collapses progressively and cavity drag spikes
            deficit = -margin
            lift_drop = 1.0 / (1.0 + 3.2 * (deficit ** 1.35))
            cl_actual = cl * lift_drop
            cd_cav = 0.35 * (deficit ** 1.45) + 0.08 * deficit
        else:
            cl_actual = cl
            cd_cav = 0.0

        cd_tot = cd0 + cd_visc + cd_ind + cd_cav
        lift_n = q * area_val * cl_actual
        drag_n = q * area_val * cd_tot + strut_drag_n
        ld = abs(lift_n) / max(drag_n, 1e-6)
        return HydroPolarResult(
            cl=cl_actual,
            cd=cd_tot,
            lift_n=lift_n,
            drag_n=drag_n,
            sigma=sigma,
            sigma_inception=sigma_inc,
            cavitation_margin=margin,
            cavitating=cavitating,
            regime="subcavitating",
            ld_ratio=ld,
        )

    def _eval_supercav(cl_req: float, tc_val: float, area_val: float, ar_val: float) -> HydroPolarResult:
        # Base-ventilated parabolic wedge section (Tulin / Sailrocket 2 / SP80 class).
        # Because the upper (suction) side rides inside a clean ventilated vapor/air cavity
        # at low sigma, only the pressure face is wetted (~half friction!) while cavity drag
        # scales as (C_L^2 / (2*pi)) * (1 + sigma) + wedge base drag.
        cl_max = 0.72 * vent_factor
        cl = max(-cl_max, min(cl_req, cl_max))

        # Cavity development blends smoothly from wetted base-drag at low speed (sigma > 0.45)
        # to full clean supercavitating cavity at high speed (sigma < 0.25).
        cav_develop = _sigmoid((0.34 - sigma) / 0.08)

        # Wetted friction: only pressure face is wetted when supercavitating (~0.55x of 2-sided foil)
        cf_one_side = cf_ittc57(re) * (1.0 + 1.2 * tc_val)
        cd_fric = cf_one_side * (2.0 - 0.85 * cav_develop)

        # Blunt wedge base drag (high when fully wetted at low speed, low when ventilated cavity forms)
        cd_base_wetted = 0.42 * tc_val
        cd_base_cav = 0.085 * tc_val + 0.012 * (tc_val / max(sigma + 0.08, 0.08)) * 0.12
        cd_base = (1.0 - cav_develop) * cd_base_wetted + cav_develop * cd_base_cav

        # Tulin linearized supercavitating cavity drag ~ (1 + sigma) * C_L^2 / (2*pi)
        # blended with standard 3D induced drag.
        cd_cavity_lift = cav_develop * (0.28 * (1.0 + 0.5 * sigma) * (cl ** 2) / math.pi)
        cd_ind = fs_factor * (cl ** 2) / (math.pi * max(ar_val, 0.5) * 0.84)

        cd_tot = cd_fric + cd_base + cd_cavity_lift + cd_ind
        lift_n = q * area_val * cl
        drag_n = q * area_val * cd_tot + strut_drag_n
        ld = abs(lift_n) / max(drag_n, 1e-6)
        return HydroPolarResult(
            cl=cl,
            cd=cd_tot,
            lift_n=lift_n,
            drag_n=drag_n,
            sigma=sigma,
            sigma_inception=0.0,   # intentionally ventilated/supercavitating: no cavitation wall
            cavitation_margin=max(0.05, sigma),
            cavitating=cav_develop > 0.5,
            regime="supercavitating",
            ld_ratio=ld,
        )

    if foil_type == "subcavitating":
        return _eval_subcav(cl_target, thickness_ratio, area_eff, ar)
    if foil_type == "supercavitating":
        return _eval_supercav(cl_target, thickness_ratio, area_eff, ar)
    if foil_type == "dual_regime":
        # Staged dual-regime hydrofoil (Vektor architecture):
        # Stage 1: high-AR subcavitating foil active at low/mid speed;
        # Stage 2: base-ventilated supercavitating wedge foil takes over smoothly before
        # subcavitating inception (margin < 0.06), paying a 6% stowage/junction interference penalty.
        sub = _eval_subcav(cl_target, thickness_ratio, area_eff, ar)
        sup = _eval_supercav(cl_target, max(thickness_ratio * 0.92, 0.055), area_eff * 0.88, ar * 0.85)
        # Smooth handoff weight w_sup in [0, 1] as cavitation margin approaches 0.04
        w_sup = _sigmoid((0.04 - sub.cavitation_margin) / 0.025)
        # Also switch if supercavitating already has better L/D at high speed
        if sup.drag_n < sub.drag_n and sigma < 0.38:
            w_sup = max(w_sup, 0.85)

        lift_n = (1.0 - w_sup) * sub.lift_n + w_sup * sup.lift_n
        # Real junction/retraction mechanism penalty: +6% drag
        drag_n = ((1.0 - w_sup) * sub.drag_n + w_sup * sup.drag_n) * 1.06
        cl_eff = lift_n / max(q * area_eff, 1e-6)
        cd_eff = (drag_n - strut_drag_n) / max(q * area_eff, 1e-6)
        regime = "subcavitating" if w_sup < 0.25 else ("supercavitating" if w_sup > 0.75 else "transition")
        return HydroPolarResult(
            cl=cl_eff,
            cd=max(cd_eff, 1e-4),
            lift_n=lift_n,
            drag_n=drag_n,
            sigma=sigma,
            sigma_inception=sub.sigma_inception * (1.0 - w_sup),
            cavitation_margin=max(sub.cavitation_margin, 0.05 * w_sup),
            cavitating=(w_sup > 0.5),
            regime=regime,
            ld_ratio=abs(lift_n) / max(drag_n, 1e-6),
        )

    raise ValueError(f"Unknown foil_type: {foil_type!r}")
