"""Unit tests for core fluid dynamics, cavitation, Prandtl box-wing, hull, and structure models."""

from __future__ import annotations

import math

import pytest

from towtank.constants import KT_TO_MS
from towtank.environment import SeaState, WindProfile
from towtank.foils import (
    cavitation_number,
    cf_ittc57,
    evaluate_aero_surface,
    evaluate_hydro_foil,
    prandtl_box_k,
    subcavitating_cp_min,
)
from towtank.hull import estimate_hull_hydro_drag
from towtank.structure import check_boat_structure, size_hydrofoil_structure


def test_logarithmic_wind_profile_increases_with_height() -> None:
    w = WindProfile.from_knots(20.0)
    v2 = w.speed_at(2.0)
    v10 = w.speed_at(10.0)
    v35 = w.speed_at(35.0)
    assert math.isclose(v10, 20.0 * KT_TO_MS, rel_tol=1e-6)
    assert v2 < v10 < v35
    # 35 m wind should be ~10-15% stronger than 10 m wind over open sea
    assert 1.08 < (v35 / v10) < 1.18


def test_jonswap_sea_state_variance_matches_hs() -> None:
    sea = SeaState(hs=1.5, tp=5.5, n_components=40, seed=123)
    # Theoretical variance of surface elevation is (H_s / 4)^2
    var_theory = (1.5 / 4.0) ** 2
    var_spec = float(0.5 * sum(a * a for a in sea.amplitudes))
    assert math.isclose(var_spec, var_theory, rel_tol=1e-3)
    # Deep water orbital velocities decay with depth
    _, _, u0, w0 = sea.sample(10.0, 2.0, depth=0.0)
    _, _, u5, w5 = sea.sample(10.0, 2.0, depth=5.0)
    assert math.hypot(u5, w5) < math.hypot(u0, w0)


def test_prandtl_box_wing_reduces_induced_drag() -> None:
    k_box = prandtl_box_k(0.30)
    assert 0.55 < k_box < 0.75
    mono = evaluate_aero_surface("wing_sail", area=34.0, span=8.4, thickness_ratio=0.125, v_perp=20.0, v_total=20.0, cl_target=1.2)
    box = evaluate_aero_surface("box_wing", area=34.0, span=8.4, thickness_ratio=0.125, v_perp=20.0, v_total=20.0, cl_target=1.2, box_gap_ratio=0.30)
    assert box.cd_induced < mono.cd_induced


def test_subcavitating_foil_hits_cavitation_wall_while_dual_regime_passes() -> None:
    # At 60 kt, subcavitating foil is already past inception; by 72 kt L/D collapses below half of dual-regime
    v_60 = 60.0 * KT_TO_MS
    sub60 = evaluate_hydro_foil("subcavitating", area=0.36, span=1.6, thickness_ratio=0.078, speed_ms=v_60, cl_target=0.30, submergence_m=0.75)
    dual60 = evaluate_hydro_foil("dual_regime", area=0.36, span=1.6, thickness_ratio=0.078, speed_ms=v_60, cl_target=0.30, submergence_m=0.75)
    assert sub60.cavitating is True
    assert sub60.cavitation_margin < 0.0
    assert dual60.regime == "supercavitating"
    assert dual60.ld_ratio > sub60.ld_ratio * 1.2

    v_72 = 72.0 * KT_TO_MS
    sub72 = evaluate_hydro_foil("subcavitating", area=0.36, span=1.6, thickness_ratio=0.078, speed_ms=v_72, cl_target=0.30, submergence_m=0.75)
    dual72 = evaluate_hydro_foil("dual_regime", area=0.36, span=1.6, thickness_ratio=0.078, speed_ms=v_72, cl_target=0.30, submergence_m=0.75)
    assert dual72.ld_ratio > sub72.ld_ratio * 2.0


def test_cavitation_number_and_ittc_monotonicity() -> None:
    assert cavitation_number(10.0, 0.8) > cavitation_number(30.0, 0.8)
    assert cavitation_number(20.0, 1.5) > cavitation_number(20.0, 0.3)
    assert cf_ittc57(1e6) > cf_ittc57(1e7)
    assert subcavitating_cp_min(0.4, 0.08) > subcavitating_cp_min(0.1, 0.08)


def test_hull_foiling_eliminates_waterborne_drag() -> None:
    disp = estimate_hull_hydro_drag(
        speed_ms=10.0, lwl=11.0, beam_wl=0.45, displacement_kg=500.0,
        wetted_area_static=5.0, foiling_lift_n=0.0,
    )
    flying = estimate_hull_hydro_drag(
        speed_ms=10.0, lwl=11.0, beam_wl=0.45, displacement_kg=500.0,
        wetted_area_static=5.0, foiling_lift_n=500.0 * 9.81,
    )
    assert disp.total_hydro_n > 200.0
    assert flying.total_hydro_n == 0.0
    assert flying.foiling_fraction == 1.0


def test_structural_sizing_rejects_paper_thin_foil() -> None:
    min_tc, mass, _ = size_hydrofoil_structure(span_m=2.0, area_m2=0.40, design_load_n=18000.0, requested_tc=0.03)
    assert min_tc > 0.055
    assert mass > 5.0
    bad = check_boat_structure(
        rig_type="box_wing", sail_area=34.0, rig_span=8.4, rig_tc=0.125,
        foil_area=0.34, foil_span=1.6, foil_tc=0.03,
        beam_m=7.8, hull_lwl=11.5, n_hulls=1, total_mass_kg=500.0,
        peak_aero_n=20000.0, peak_hydro_n=22000.0,
    )
    assert not bad.feasible
