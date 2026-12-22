"""Calibration tests validating built-in benchmark boats against published real-world polars."""

from __future__ import annotations

from towtank import all_benchmarks, all_novel_candidates, compute_polar, f50, ilca7, j105, sailrocket2, vektor_1


def test_all_builtin_designs_pass_structural_audit() -> None:
    for boat in all_benchmarks() + all_novel_candidates():
        audit = boat.structural_audit()
        assert audit.feasible, f"{boat.name} failed structural audit: {audit.reason}"


def test_ilca7_benchmark_calibration() -> None:
    pol = compute_polar(ilca7(), tws_kt=14.0, twa_list=[45, 60, 90, 120, 145])
    # Real ILCA 7 in 14 kt: upwind ~5-6.5 kt, reach ~7.5-9.5 kt
    assert 7.0 <= pol.max_speed_kt <= 10.5
    assert 3.0 <= pol.best_upwind_vmg_kt <= 5.0


def test_j105_benchmark_calibration() -> None:
    pol = compute_polar(j105(), tws_kt=14.0, twa_list=[40, 45, 60, 90, 135, 155])
    # Real J/105 in 14 kt: upwind ~5.8-6.8 kt, beam reach ~7.4-8.8 kt
    assert 7.0 <= pol.max_speed_kt <= 9.2
    assert 4.0 <= pol.best_upwind_vmg_kt <= 5.5


def test_f50_benchmark_hits_real_cavitation_envelope() -> None:
    pol = compute_polar(f50(), tws_kt=20.0, twa_list=[40, 60, 95, 115, 145])
    # Real SailGP F50 in 20 kt: ~50-54 kt peak near cavitation wall, ~24-34 kt course speed
    assert 47.0 <= pol.max_speed_kt <= 56.0
    assert 22.0 <= pol.course_speed_kt <= 36.0


def test_sailrocket2_benchmark_supercavitating_sprint() -> None:
    pol = compute_polar(sailrocket2(), tws_kt=27.0, twa_list=[45, 95, 105, 115, 135])
    # Real Sailrocket 2 in 27 kt: ~60-68 kt supercavitating sprint, cannot sail upwind (TWA < 78°)
    assert 56.0 <= pol.max_speed_kt <= 70.0
    assert pol.best_upwind_vmg_kt == 0.0
    assert pol.peak_speed_point is not None
    assert pol.peak_speed_point.state.foil_regime == "supercavitating"


def test_vektor1_beats_f50_on_sprint_and_sailrocket_on_course() -> None:
    p_f50 = compute_polar(f50(), tws_kt=25.0, twa_list=[40, 60, 105, 115, 145])
    p_sr2 = compute_polar(sailrocket2(), tws_kt=25.0, twa_list=[40, 95, 105, 115])
    p_vek = compute_polar(vektor_1(), tws_kt=25.0, twa_list=[40, 60, 105, 115, 145])
    assert p_vek.max_speed_kt > p_f50.max_speed_kt + 5.0
    assert p_vek.course_speed_kt > 30.0
    assert p_sr2.course_speed_kt == 0.0
