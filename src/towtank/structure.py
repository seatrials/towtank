"""Composite carbon-fiber structural sizing and feasibility checks.

Couples aerodynamic and hydrodynamic lifting geometry to real Euler-Bernoulli
bending stress and stiffness limits so no optimizer can invent paper-thin,
weightless, infinitely high-aspect wings or foils.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

from .constants import CARBON_MODULUS, CARBON_RHO, CARBON_SIGMA_ALLOW, DYNEEMA_SIGMA_ALLOW


@dataclass(frozen=True)
class StructuralCheck:
    min_foil_tc: float          # Minimum structurally feasible foil thickness ratio t/c
    foil_mass_kg: float         # Estimated carbon foil + strut mass (kg)
    rig_mass_kg: float          # Estimated wing/mast/box-wing/kite structural mass (kg)
    beam_mass_kg: float         # Cross-beam structural mass (kg)
    hull_mass_kg: float         # Hull shell structural mass (kg)
    total_structural_kg: float
    foil_tip_deflection_ratio: float  # delta / span at design load
    feasible: bool
    reason: str


def size_hydrofoil_structure(
    span_m: float,
    area_m2: float,
    design_load_n: float,
    requested_tc: float,
    n_foils: int = 1,
    cantilever_frac: float = 0.48,
) -> tuple[float, float, float]:
    """Compute structurally required foil thickness ratio, mass, and tip deflection.

    Uses a tapered solid/box HM carbon-epoxy laminate under elliptic lift distribution
    with root bending moment M_root = F_load * (0.42 * L_cantilever).
    For center-mounted T-foils or strut-braced L-foils, cantilever_frac ~ 0.48.
    """
    span = max(float(span_m), 0.25)
    area = max(float(area_m2), 0.04)
    chord_mean = area / span
    chord_root = 1.25 * chord_mean
    l_cant = max(span * cantilever_frac, 0.2)

    # Root bending moment on a single cantilevered foil wing
    load_per_foil = max(float(design_load_n), 500.0) / max(n_foils, 1)
    m_root = load_per_foil * (0.42 * l_cant)

    # Solid UD carbon foil section modulus: S_z ~ 0.062 * c * t^2 (for symmetric/cambered foil)
    t_min_stress = math.sqrt(m_root / (0.062 * chord_root * CARBON_SIGMA_ALLOW))

    # Tip deflection limit: delta / L_cant <= 0.075 (7.5% max bend at peak load)
    i_req = m_root * (l_cant ** 2) / (4.2 * CARBON_MODULUS * (0.075 * l_cant))
    t_min_stiff = (i_req / (0.036 * chord_root)) ** (1.0 / 3.0)

    t_req = max(t_min_stress, t_min_stiff)
    min_tc = max(0.052, min(0.22, t_req / chord_root))
    tc_eff = max(float(requested_tc), min_tc)

    # Actual deflection ratio at effective thickness
    t_eff = tc_eff * chord_root
    i_eff = 0.036 * chord_root * (t_eff ** 3)
    deflection_ratio = (m_root * (l_cant ** 2)) / (4.2 * CARBON_MODULUS * i_eff * l_cant)

    # Mass: solid/high-fill carbon laminate volume ~ 0.68 * area * mean_thickness * 0.72 fill
    # plus 40% for strut/root socket/flap actuators
    vol_foil = 0.68 * area * (tc_eff * chord_mean) * 0.78
    mass_kg = max(4.0, vol_foil * CARBON_RHO * 1.45 * n_foils)
    return min_tc, mass_kg, deflection_ratio


def size_rig_structure(
    rig_type: str,
    area_m2: float,
    span_m: float,
    thickness_ratio: float,
    design_aero_force_n: float,
    box_gap_ratio: float = 0.25,
) -> float:
    """Estimate realistic structural mass (kg) of the wing/sail/box-wing/kite rig."""
    area = max(float(area_m2), 2.0)
    span = max(float(span_m), 2.0)
    chord = area / span

    if rig_type == "kite":
        # Lightweight ripstop / cuben-fiber kite canopy + bridles + Dyneema lines
        return 0.28 * area + 2.5

    if rig_type == "soft_sail":
        # Mast + boom + rigging + cloth
        m_root = max(design_aero_force_n, 400.0) * (0.44 * span)
        mast_spar_mass = 0.00018 * (m_root ** 0.78) * (span ** 0.45)
        return max(6.0, mast_spar_mass + 0.55 * area)

    # Rigid wing_sail or box_wing: carbon skin (~1.1 kg/m^2 both sides) + spar caps sized to M_root
    m_root = max(design_aero_force_n, 800.0) * (0.42 * span)
    t_spar = max(0.06, thickness_ratio * chord)
    # Spar cap area needed at root, tapered linearly -> average 0.55 along span
    cap_area = m_root / (CARBON_SIGMA_ALLOW * 0.80 * t_spar)
    spar_mass = 2.0 * 0.55 * cap_area * span * CARBON_RHO
    skin_mass = 1.25 * area  # ultralight Nomex-honeycomb carbon skin + ribs + flap linkage

    if rig_type == "box_wing":
        # Closed box-wing enjoys ~25% bending relief from frame action, plus endplate skin mass
        endplate_area = 2.0 * (box_gap_ratio * span) * (0.5 * area / span)
        return max(12.0, 0.78 * spar_mass + skin_mass + 1.15 * endplate_area)

    return max(10.0, spar_mass + skin_mass)


def size_crossbeam_mass(beam_span_m: float, design_moment_nm: float) -> float:
    """Carbon cross-beam structural mass for catamarans / proas / force-aligned arms."""
    if beam_span_m <= 0.5:
        return 0.0
    # Circular/elliptic carbon tube of diameter ~ 0.055 * span (min 0.14 m)
    d_tube = max(0.14, 0.055 * beam_span_m)
    a_wall = max(design_moment_nm, 2000.0) / (CARBON_SIGMA_ALLOW * 0.5 * d_tube)
    # Minimum gauge carbon tube wall (2.5 mm)
    a_min = math.pi * d_tube * 0.0025
    a_eff = max(a_wall * 1.35, a_min)
    return max(4.0, a_eff * beam_span_m * CARBON_RHO * 1.25)


def size_tether_diameter(max_tension_n: float, n_lines: int = 2) -> float:
    """Minimum safe Dyneema SK99 tether diameter (m) for kite tension."""
    t_per_line = max(float(max_tension_n), 500.0) / max(n_lines, 1)
    area = t_per_line / DYNEEMA_SIGMA_ALLOW
    return max(0.0018, 2.0 * math.sqrt(area / math.pi))


def check_boat_structure(
    rig_type: str,
    sail_area: float,
    rig_span: float,
    rig_tc: float,
    foil_area: float,
    foil_span: float,
    foil_tc: float,
    beam_m: float,
    hull_lwl: float,
    n_hulls: int,
    total_mass_kg: float,
    peak_aero_n: float,
    peak_hydro_n: float,
    box_gap_ratio: float = 0.25,
    n_main_foils: int = 1,
) -> StructuralCheck:
    """Perform a coupled structural feasibility check for a complete boat."""
    min_tc, foil_mass, defl = size_hydrofoil_structure(
        span_m=foil_span,
        area_m2=foil_area,
        design_load_n=peak_hydro_n,
        requested_tc=foil_tc,
        n_foils=n_main_foils,
    )
    rig_mass = size_rig_structure(
        rig_type=rig_type,
        area_m2=sail_area,
        span_m=rig_span,
        thickness_ratio=rig_tc,
        design_aero_force_n=peak_aero_n,
        box_gap_ratio=box_gap_ratio,
    )
    beam_mass = size_crossbeam_mass(
        beam_span_m=beam_m if n_hulls >= 2 or beam_m > 2.2 else 0.0,
        design_moment_nm=peak_hydro_n * 0.45 * max(beam_m, 1.0),
    )
    # Slender carbon fuselage/hull shell mass scaling (~ 3.2 kg/m^2 of surface area)
    hull_mass = max(18.0, 2.8 * hull_lwl * (1.2 + 0.55 * (n_hulls - 1)) * (hull_lwl / 8.0) ** 0.35)

    total_struct = foil_mass + rig_mass + beam_mass + hull_mass
    feasible = (foil_tc >= min_tc - 1e-3) and (defl <= 0.085) and (total_struct <= total_mass_kg * 0.92)
    reasons = []
    if foil_tc < min_tc - 1e-3:
        reasons.append(f"foil t/c={foil_tc:.3f} < min_tc={min_tc:.3f}")
    if defl > 0.085:
        reasons.append(f"foil tip deflection {defl:.3f} > 0.085")
    if total_struct > total_mass_kg * 0.92:
        reasons.append(f"structural mass {total_struct:.0f} kg exceeds lightship budget")
    return StructuralCheck(
        min_foil_tc=min_tc,
        foil_mass_kg=foil_mass,
        rig_mass_kg=rig_mass,
        beam_mass_kg=beam_mass,
        hull_mass_kg=hull_mass,
        total_structural_kg=total_struct,
        foil_tip_deflection_ratio=defl,
        feasible=feasible,
        reason="ok" if feasible else "; ".join(reasons),
    )
