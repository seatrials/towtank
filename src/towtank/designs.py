"""Built-in benchmark sailboats (calibrated against published real-world polars)
and novel maximum-performance concepts tested in the virtual towing tank.
"""

from __future__ import annotations

from .boat import BoatDesign


def ilca7() -> BoatDesign:
    """ILCA 7 (Laser Standard) — single-handed planing dinghy benchmark.

    Reference published performance (12-16 kt TWS):
    - Upwind (TWA 42-45°): ~4.8 - 5.6 kt
    - Beam reach (TWA 90°): ~6.5 - 8.2 kt
    - Broad reach / planing (TWA 120-135°): ~7.5 - 10.5 kt
    """
    return BoatDesign(
        name="ILCA 7",
        category="benchmark",
        architecture="monohull",
        description="Single-handed Olympic planing dinghy (benchmark calibration craft).",
        hull_mass_kg=59.0,
        crew_mass_kg=80.0,
        ballast_kg=0.0,
        lwl_m=3.81,
        beam_wl_m=1.18,
        beam_overall_m=1.39,
        n_hulls=1,
        wetted_area_m2=3.1,
        can_plane=True,
        gm_m=0.45,
        crew_lever_m=1.12,
        max_heel_deg=25.0,
        min_twa_deg=35.0,
        rig_type="soft_sail",
        sail_area_m2=7.06,
        rig_span_m=5.15,
        rig_ce_z_m=2.75,
        rig_tc=0.10,
        deck_seal=1.02,
        can_foil=False,
        foil_type="subcavitating",
        foil_area_m2=0.28,
        foil_span_m=0.82,
        foil_tc=0.09,
        foil_submergence_min_m=0.45,
        foil_submergence_max_m=0.45,
        piercing_strut_area_m2=0.0,
        rudder_area_m2=0.14,
        rudder_span_m=0.55,
        max_aero_load_n=1800.0,
        cda_hull_m2=0.18,
        cda_crew_m2=0.28,
        cda_beams_m2=0.04,
        notes={"reference_speeds_14kt": {"upwind_kt": 5.2, "reach_kt": 7.5, "broad_kt": 8.6}},
    )


def j105() -> BoatDesign:
    """J/105 — 10.5 m one-design keelboat benchmark.

    Reference published North Sails / US Sailing polars (12-16 kt TWS):
    - Upwind (TWA 42-45°): ~6.3 - 6.8 kt
    - Beam reach (TWA 90°): ~7.6 - 8.4 kt
    - Downwind (TWA 135-150°): ~7.5 - 9.8 kt
    """
    return BoatDesign(
        name="J/105",
        category="benchmark",
        architecture="monohull",
        description="10.5 m one-design displacement keelboat (benchmark calibration craft).",
        hull_mass_kg=3520.0,
        crew_mass_kg=450.0,
        ballast_kg=1540.0,
        lwl_m=8.99,
        beam_wl_m=2.65,
        beam_overall_m=3.35,
        n_hulls=1,
        wetted_area_m2=21.5,
        can_plane=False,
        gm_m=1.18,
        crew_lever_m=1.55,
        max_heel_deg=32.0,
        min_twa_deg=34.0,
        rig_type="soft_sail",
        sail_area_m2=61.0,  # Main + Jib (~61 m^2; downwind spinnaker mode boosted in VPP if needed)
        rig_span_m=13.5,
        rig_ce_z_m=6.4,
        rig_tc=0.10,
        deck_seal=1.08,
        can_foil=False,
        foil_type="subcavitating",
        foil_area_m2=2.2,
        foil_span_m=1.68,
        foil_tc=0.11,
        foil_submergence_min_m=1.1,
        foil_submergence_max_m=1.1,
        piercing_strut_area_m2=0.0,
        rudder_area_m2=0.68,
        rudder_span_m=1.45,
        max_aero_load_n=28000.0,
        cda_hull_m2=1.45,
        cda_crew_m2=0.55,
        cda_beams_m2=0.25,
        notes={"reference_speeds_14kt": {"upwind_kt": 6.6, "reach_kt": 8.0, "broad_kt": 8.4}},
    )


def f50() -> BoatDesign:
    """SailGP F50 — 15 m one-design wing-sail foiling catamaran benchmark.

    Reference published SailGP telemetry:
    - 12-14 kt TWS: ~24-27 kt upwind, ~36-40 kt reaching/downwind
    - 20 kt TWS: ~31-35 kt upwind, ~50-53 kt peak reaching (cavitation wall ~53 kt!)
    """
    return BoatDesign(
        name="F50",
        category="benchmark",
        architecture="foiling_cat",
        description="SailGP F50 wing-sail foiling catamaran (subcavitating L-foil benchmark).",
        hull_mass_kg=2400.0,
        crew_mass_kg=525.0,  # 6 crew
        ballast_kg=0.0,
        lwl_m=15.0,
        beam_wl_m=0.82,
        beam_overall_m=8.8,
        n_hulls=2,
        wetted_area_m2=24.0,
        can_plane=False,
        gm_m=4.0,
        crew_lever_m=3.8,
        max_heel_deg=12.0,
        cg_y_windward_m=4.1,
        min_twa_deg=30.0,
        rig_type="wing_sail",
        sail_area_m2=102.0,  # 24 m modular wing + jib
        rig_span_m=24.0,
        rig_ce_z_m=11.0,
        rig_y_leeward_m=0.0,
        rig_tc=0.13,
        deck_seal=1.18,
        can_foil=True,
        foil_type="subcavitating",
        foil_area_m2=0.92,   # Active leeward L-foil (tip + vertical lift section)
        foil_span_m=2.35,
        foil_tc=0.084,       # Structurally feasible HM carbon foil thickness ratio
        foil_y_leeward_m=4.2,
        foil_submergence_min_m=0.55,
        foil_submergence_max_m=1.35,
        ride_height_max_m=1.15,
        piercing_strut_area_m2=0.46,
        rudder_area_m2=0.22,
        rudder_span_m=1.15,
        force_aligned=False,
        windward_foil_pull_n=2800.0,
        max_aero_load_n=38000.0,
        cda_hull_m2=1.32,
        cda_crew_m2=0.20,
        cda_beams_m2=0.42,
        notes={"reference_speeds_20kt": {"upwind_kt": 32.0, "peak_kt": 52.0}},
    )


def sailrocket2() -> BoatDesign:
    """Vestas Sailrocket 2 — 65.45 kt world sailing speed record proa benchmark.

    Reference published telemetry (Walvis Bay, 25-27 kt TWS, flat water, TWA ~108-115°):
    - Peak 500 m average: 65.45 kt (instantaneous 68 kt)
    - Force-line geometry satisfies (y_root - y_h) * sin(cant) ≈ r_CE + d * cos(cant)
      (~7.2 m leeward wing-root offset, ~3.4 m wing CE radius, ~33° windward cant).
    - Strictly 1-tack speed-strip machine; cannot beat upwind or tack.
    """
    return BoatDesign(
        name="Sailrocket 2",
        category="benchmark",
        architecture="speed_proa",
        description="Vestas Sailrocket 2 — 1-tack force-aligned supercavitating speed-record proa.",
        hull_mass_kg=195.0,
        crew_mass_kg=80.0,
        ballast_kg=0.0,
        lwl_m=12.2,
        beam_wl_m=0.42,
        beam_overall_m=8.6,
        n_hulls=1,
        wetted_area_m2=4.6,
        can_plane=False,
        gm_m=2.2,
        crew_lever_m=3.2,
        max_heel_deg=6.0,
        cg_y_windward_m=1.4,
        shunting=False,
        one_tack_only=True,
        min_twa_deg=78.0,
        rig_type="wing_sail",
        sail_area_m2=21.5,
        rig_span_m=8.6,
        rig_ce_z_m=3.55,       # Compact low-mounted rigid wing
        rig_y_leeward_m=7.6,   # Far leeward cross-beam mount -> lift line shoots straight through main foil!
        rig_tc=0.135,
        deck_seal=1.18,
        cant_min_deg=33.0,     # Fixed windward cant (~33°) aligning force line through foil
        cant_max_deg=33.0,
        can_foil=True,
        foil_type="supercavitating",
        foil_area_m2=0.22,     # Compact ventilated parabolic-wedge main foil
        foil_span_m=1.18,
        foil_tc=0.076,
        foil_y_leeward_m=0.45,
        foil_submergence_min_m=0.45,
        foil_submergence_max_m=0.80,
        ride_height_max_m=0.30,  # Flat-water speed-strip specialist (skims waves if H_s > 0.5 m!)
        piercing_strut_area_m2=0.10,
        rudder_area_m2=0.05,
        rudder_span_m=0.45,
        force_aligned=True,
        max_aero_load_n=14000.0,
        cda_hull_m2=0.22,
        cda_crew_m2=0.0,       # Fully enclosed aerodynamic pilot pod
        cda_beams_m2=0.11,
        notes={"reference_speeds_25kt": {"peak_kt": 65.4}},
    )


def prandtl_box_foiler() -> BoatDesign:
    """Novel Candidate A — Prandtl Closed-Box Wing Differential-T Foiler.

    Replaces the tall single wing-mast with a compact staggered closed box-wing:
    - Prandtl Best Wing System reduces induced drag by ~28% for the same span
    - Splits area across two planes, slashing center-of-effort height by ~35%
    - Differential leeward/windward T-foils maximize righting moment for upwind VMG
    """
    return BoatDesign(
        name="Prandtl-Box",
        category="novel",
        architecture="box_foiler",
        description="Staggered Prandtl closed-box wing foiling catamaran with differential T-foils.",
        hull_mass_kg=540.0,
        crew_mass_kg=160.0,
        lwl_m=10.5,
        beam_wl_m=0.48,
        beam_overall_m=6.6,
        n_hulls=2,
        wetted_area_m2=9.2,
        can_plane=False,
        gm_m=3.2,
        crew_lever_m=2.8,
        max_heel_deg=10.0,
        cg_y_windward_m=3.0,
        min_twa_deg=26.0,
        rig_type="box_wing",
        sail_area_m2=46.0,
        rig_span_m=11.0,
        rig_ce_z_m=5.5,
        rig_y_leeward_m=0.0,
        rig_tc=0.125,
        deck_seal=1.24,
        box_gap_ratio=0.28,
        can_foil=True,
        foil_type="dual_regime",
        foil_area_m2=0.48,
        foil_span_m=1.95,
        foil_tc=0.078,
        foil_y_leeward_m=3.1,
        foil_submergence_min_m=0.55,
        foil_submergence_max_m=1.25,
        ride_height_max_m=1.10,
        piercing_strut_area_m2=0.22,
        rudder_area_m2=0.13,
        rudder_span_m=0.85,
        force_aligned=False,
        windward_foil_pull_n=3500.0,
        max_aero_load_n=22000.0,
        cda_hull_m2=0.42,
        cda_crew_m2=0.0,
        cda_beams_m2=0.16,
    )


def kite_dart() -> BoatDesign:
    """Novel Candidate B — High-Altitude Tethered Kite + Submerged Hydro-Dart.

    Eliminates the mast and surface hull windage; harvests stronger logarithmic
    boundary-layer wind at z ~ 25-40 m and attaches the kite tether via a leeward
    power-module arm so tether tension passes right through the main hydrofoil!
    """
    return BoatDesign(
        name="Kite-Dart",
        category="novel",
        architecture="kite_dart",
        description="High-altitude ram-air kite towing a force-aligned supercavitating hydro-dart.",
        hull_mass_kg=185.0,
        crew_mass_kg=80.0,
        lwl_m=8.0,
        beam_wl_m=0.44,
        beam_overall_m=2.8,
        n_hulls=1,
        wetted_area_m2=3.6,
        can_plane=False,
        gm_m=1.4,
        crew_lever_m=1.0,
        max_heel_deg=12.0,
        cg_y_windward_m=0.45,
        min_twa_deg=34.0,
        rig_type="kite",
        sail_area_m2=28.0,
        rig_span_m=11.5,
        rig_ce_z_m=24.0,
        rig_y_leeward_m=1.55,  # Leeward power-module tether gimbal aligning line through foil!
        rig_tc=0.14,
        tether_length_m=38.0,
        tether_attach_z_m=0.25,
        kite_elev_min_deg=18.0,
        kite_elev_max_deg=48.0,
        can_foil=True,
        foil_type="dual_regime",
        foil_area_m2=0.28,
        foil_span_m=1.38,
        foil_tc=0.078,
        foil_y_leeward_m=0.0,
        foil_submergence_min_m=0.55,
        foil_submergence_max_m=1.15,
        ride_height_max_m=0.95,
        piercing_strut_area_m2=0.11,
        rudder_area_m2=0.07,
        rudder_span_m=0.58,
        force_aligned=True,
        max_aero_load_n=16000.0,
        cda_hull_m2=0.18,
        cda_crew_m2=0.0,
        cda_beams_m2=0.04,
    )


def vektor_1() -> BoatDesign:
    """Novel Candidate C — Vektor-1 (Articulated Shunting Box-Wing Dual-Regime Foiler).

    Synthesizes FOUR breakthroughs discovered from first-principles geometry & fluid mechanics:
    1. Low-CE Prandtl Closed-Box Reversible Wing: splits 34 m^2 across two staggered planes,
       cutting center-of-effort radius r_CE to 3.85 m while reducing induced drag by ~28%!
    2. Exact Force-Line Alignment on a Compact Beam: because r_CE is only 3.85 m, the exact
       alignment condition (y_root - y_h)*sin(cant) = r_CE + d*cos(cant) closes on a compact
       7.4 m articulated cross-beam at cant ~ 37° — eliminating >95% of heeling moment!
    3. Double-Ended Micronesian Shunting Symmetry: symmetrical bow/stern wave-piercing
       fuselage reverses ends to change tacks (~4 s shunt), preserving optimal geometry on BOTH tacks.
    4. Dual-Regime Staged Hydrofoil: high-AR laminar subcavitating foil for early takeoff &
       upwind VMG, handing off seamlessly past ~42 kt to a base-ventilated supercavitating wedge!
    """
    return BoatDesign(
        name="Vektor-1",
        category="novel",
        architecture="vektor",
        description=(
            "Articulated shunting proa uniting a low-CE Prandtl closed-box reversible wing, "
            "active force-line alignment, and a dual-regime sub/supercavitating hydrofoil."
        ),
        hull_mass_kg=340.0,
        crew_mass_kg=160.0,  # 2-person crew in enclosed tandem wave-piercing fuselage
        lwl_m=11.5,
        beam_wl_m=0.44,
        beam_overall_m=8.0,
        n_hulls=1,
        wetted_area_m2=5.2,
        can_plane=False,
        gm_m=2.5,
        crew_lever_m=2.6,
        max_heel_deg=8.0,
        cg_y_windward_m=1.45,
        shunting=True,
        one_tack_only=False,
        min_twa_deg=25.0,
        rig_type="box_wing",
        sail_area_m2=34.0,
        rig_span_m=8.4,
        rig_ce_z_m=3.85,        # Compact low-CE staggered Prandtl box-wing!
        rig_y_leeward_m=7.6,    # Mounted on leeward articulated carbon A-beam
        rig_tc=0.125,
        deck_seal=1.24,
        box_gap_ratio=0.30,
        cant_min_deg=12.0,      # Active cant: 12° light-air/upwind -> 40° force-line lock!
        cant_max_deg=42.0,
        can_foil=True,
        foil_type="dual_regime",
        foil_area_m2=0.34,
        foil_span_m=1.55,
        foil_tc=0.078,
        foil_y_leeward_m=0.35,
        foil_submergence_min_m=0.55,
        foil_submergence_max_m=1.35,
        ride_height_max_m=1.20, # High wave-piercing clearance for open-ocean seaway!
        piercing_strut_area_m2=0.14,
        rudder_area_m2=0.08,
        rudder_span_m=0.68,
        force_aligned=True,
        max_aero_load_n=24000.0,
        cda_hull_m2=0.22,
        cda_crew_m2=0.0,        # Tandem reclined enclosed carbon fuselage
        cda_beams_m2=0.11,      # Airfoil-faired carbon cross-beam
    )


def all_benchmarks() -> list[BoatDesign]:
    return [ilca7(), j105(), f50(), sailrocket2()]


def all_novel_candidates() -> list[BoatDesign]:
    return [prandtl_box_foiler(), kite_dart(), vektor_1()]


def get_design(name: str) -> BoatDesign:
    registry = {
        d.name.lower().replace(" ", "").replace("-", "").replace("/", ""): d
        for d in all_benchmarks() + all_novel_candidates()
    }
    key = name.lower().replace(" ", "").replace("-", "").replace("/", "")
    if key not in registry:
        known = ", ".join(d.name for d in all_benchmarks() + all_novel_candidates())
        raise KeyError(f"Unknown design {name!r}. Built-ins: {known}")
    return registry[key]
