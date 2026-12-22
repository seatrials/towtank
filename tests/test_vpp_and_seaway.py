"""Tests for VPP convergence, force-line alignment, seaway simulation, evolution, and STL export."""

from __future__ import annotations

from pathlib import Path

import numpy as np

from towtank import (
    BoatDesign,
    SeaState,
    build_boat_mesh,
    decode_vektor_genome,
    evolve_sailboat,
    f50,
    sailrocket2,
    simulate_seaway,
    solve_steady_speed,
    vektor_1,
)


def test_vpp_equilibrium_residual_and_force_alignment() -> None:
    pt_f50 = solve_steady_speed(f50(), tws_kt=20.0, twa_deg=110.0)
    pt_vek = solve_steady_speed(vektor_1(), tws_kt=20.0, twa_deg=105.0)
    # Net thrust should be close to zero at steady-state equilibrium
    assert abs(pt_f50.state.net_thrust_n) < 250.0
    assert abs(pt_vek.state.net_thrust_n) < 250.0
    # Force-aligned Vektor-1 should have dramatically lower heeling moment than upright F50
    assert pt_vek.state.heeling_moment_nm < pt_f50.state.heeling_moment_nm * 0.25


def test_seaway_vektor_evo_outperforms_sailrocket_in_waves() -> None:
    sea = SeaState(hs=1.25, tp=5.2, seed=7)
    vektor_evo = BoatDesign.from_yaml(Path(__file__).resolve().parents[1] / "designs" / "vektor_evo.yaml")
    res_sr2 = simulate_seaway(sailrocket2(), tws_kt=20.0, twa_deg=105.0, sea=sea, duration_s=15.0, dt=0.02)
    res_evo = simulate_seaway(vektor_evo, tws_kt=20.0, twa_deg=105.0, sea=sea, duration_s=15.0, dt=0.02)
    # Sailrocket 2's 0.30 m clearance slams in 1.25 m seas; Vektor-Evo's smaller, low-gust-gain foil stays airborne!
    assert res_sr2.slam_events > res_evo.slam_events
    assert res_evo.airborne_fraction > 0.90
    assert res_evo.airborne_fraction > res_sr2.airborne_fraction
    assert res_evo.mean_speed_kt > res_sr2.mean_speed_kt + 15.0


def test_yaml_roundtrip_and_stl_obj_export(tmp_path: Path) -> None:
    boat = vektor_1()
    yaml_path = boat.to_yaml(tmp_path / "vektor.yaml")
    loaded = BoatDesign.from_yaml(yaml_path)
    assert loaded.name == boat.name
    assert loaded.sail_area_m2 == boat.sail_area_m2

    mesh = build_boat_mesh(boat)
    assert mesh.n_triangles > 1000
    stl_path = mesh.write_stl(tmp_path / "vektor.stl")
    obj_path = mesh.write_obj(tmp_path / "vektor.obj")
    # Binary STL exact size check: 80-byte header + 4-byte count + 50 bytes/triangle
    assert stl_path.stat().st_size == 84 + 50 * mesh.n_triangles
    assert obj_path.read_text().startswith("# towtank")


def test_evolutionary_designer_returns_feasible_champion() -> None:
    evo = evolve_sailboat(pop_size=4, generations=1, seed=11)
    assert evo.champion.structural_ok
    assert evo.champion.peak_speed_25kt > 55.0
    assert evo.champion.course_speed_20kt > 28.0
    assert len(evo.pareto) >= 1
    # Check genome decoding preserves structural feasibility
    d = decode_vektor_genome(np.array([35.0, 8.5, 0.30, 7.6, 0.35, 1.55, 0.082, 1.20, 11.5]))
    assert d.structural_audit().feasible
