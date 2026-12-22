"""Command-line interface for the towtank virtual towing tank."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

from .boat import BoatDesign
from .designs import all_benchmarks, all_novel_candidates, f50, get_design, kite_dart, prandtl_box_foiler, sailrocket2, vektor_1
from .environment import SeaState
from .evolve import evolve_sailboat
from .geometry import build_boat_mesh
from .seaway import simulate_seaway
from .vpp import compute_polar


def _load_or_builtin(spec: str) -> BoatDesign:
    p = Path(spec)
    if p.exists() and p.suffix in (".yaml", ".yml"):
        return BoatDesign.from_yaml(p)
    return get_design(spec)


def cmd_benchmarks(args: argparse.Namespace) -> int:
    print(f"{'Boat':14s} {'TWS':>5s} {'Peak':>8s} {'@TWA':>6s} {'UpVMG':>8s} {'DnVMG':>8s} {'Course':>8s} {'Regime':>15s} {'Struct':>6s}")
    print("-" * 88)
    cases = [
        ("ILCA 7", 14.0),
        ("J/105", 14.0),
        ("F50", 14.0),
        ("F50", 20.0),
        ("Sailrocket 2", 25.0),
        ("Sailrocket 2", 27.0),
    ]
    for name, tws in cases:
        b = get_design(name)
        pol = compute_polar(b, tws_kt=tws)
        pk = pol.peak_speed_point
        assert pk is not None
        print(
            f"{b.name:14s} {tws:5.0f} {pk.speed_kt:7.1f}k {pk.twa_deg:5.0f}° "
            f"{pol.best_upwind_vmg_kt:7.1f}k {pol.best_downwind_vmg_kt:7.1f}k "
            f"{pol.course_speed_kt:7.1f}k {pk.state.foil_regime:>15s} {str(b.structural_audit().feasible):>6s}"
        )
    return 0


def cmd_vpp(args: argparse.Namespace) -> int:
    boat = _load_or_builtin(args.design)
    sea = SeaState(hs=args.hs, tp=args.tp) if args.hs > 0 else SeaState.flat()
    pol = compute_polar(boat, tws_kt=args.tws, sea=sea)
    print(f"=== {boat.name} | TWS={args.tws:.1f} kt | H_s={sea.hs:.2f} m | Struct OK={boat.structural_audit().feasible} ===")
    print(f"{'TWA':>5s} {'Speed':>8s} {'VMG':>8s} {'Heel':>6s} {'Cant':>6s} {'Foil%':>6s} {'Sigma':>6s} {'Regime':>15s}")
    for pt in pol.points:
        st = pt.state
        print(
            f"{pt.twa_deg:5.0f} {pt.speed_kt:7.1f}k {pt.vmg_kt:7.1f}k {st.heel_deg:5.1f}° "
            f"{st.cant_deg:5.1f}° {100*st.foiling_fraction:5.0f}% {st.sigma:6.2f} {st.foil_regime:>15s}"
        )
    print(f"Peak: {pol.max_speed_kt:.1f} kt | UpVMG: {pol.best_upwind_vmg_kt:.1f} kt | DnVMG: {pol.best_downwind_vmg_kt:.1f} kt | Course: {pol.course_speed_kt:.1f} kt")
    return 0


def cmd_evolve(args: argparse.Namespace) -> int:
    def _log(gen: int, best) -> None:
        print(
            f"[Gen {gen:2d}] fitness={best.scalar_fitness:6.2f} | Peak25={best.peak_speed_25kt:5.1f} kt "
            f"| Course20={best.course_speed_20kt:5.1f} kt | Sea20={best.seaway_speed_20kt:5.1f} kt "
            f"| Light10={best.light_air_vmg_10kt:4.1f} kt | Struct={best.structural_ok}"
        )

    res = evolve_sailboat(pop_size=args.pop, generations=args.gens, seed=args.seed, on_generation=_log)
    out_yaml = Path(args.out)
    res.champion.design.to_yaml(out_yaml)
    print(f"\nSaved evolved champion '{res.champion.design.name}' to {out_yaml}")
    print(f"Pareto front size: {len(res.pareto)} non-dominated feasible designs")
    return 0


def cmd_export_stl(args: argparse.Namespace) -> int:
    boat = _load_or_builtin(args.design)
    mesh = build_boat_mesh(boat)
    out = Path(args.out)
    if out.suffix.lower() == ".obj":
        mesh.write_obj(out)
    else:
        mesh.write_stl(out)
    print(f"Exported {boat.name} 3D mesh ({mesh.n_triangles} triangles) -> {out}")
    return 0


def cmd_seaway(args: argparse.Namespace) -> int:
    boat = _load_or_builtin(args.design)
    sea = SeaState(hs=args.hs, tp=args.tp)
    res = simulate_seaway(boat, tws_kt=args.tws, twa_deg=args.twa, sea=sea, duration_s=args.duration)
    print(
        f"{boat.name} in H_s={sea.hs:.2f} m seaway @ {args.tws:.0f} kt (TWA {args.twa:.0f}°):\n"
        f"  Mean speed: {res.mean_speed_kt:.1f} kt ({100*res.speed_retention:.0f}% flat-water retention)\n"
        f"  Airborne:   {100*res.airborne_fraction:.1f}%  |  Slams: {res.slam_events}  |  Breaches: {res.breach_events}\n"
        f"  RMS heave:  {res.rms_heave_g:.2f} g"
    )
    return 0


def cmd_figures(args: argparse.Namespace) -> int:
    from .plots import (
        plot_cavitation_and_thrust,
        plot_force_triangle,
        plot_pareto_evolution,
        plot_polar_comparison,
        plot_seaway_comparison,
        plot_three_view,
    )

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    evo_yaml = Path(args.evo_yaml)

    print("1/6 Running evolutionary naval architect...")
    evo = evolve_sailboat(pop_size=args.pop, generations=args.gens, seed=args.seed)
    vektor_evo = evo.champion.design
    vektor_evo.to_yaml(evo_yaml)
    print(
        f"    Champion Vektor-Evo: Peak25={evo.champion.peak_speed_25kt:.1f} kt, "
        f"Course20={evo.champion.course_speed_20kt:.1f} kt, Sea20={evo.champion.seaway_speed_20kt:.1f} kt"
    )

    # Export 3D STL + OBJ for Vektor-Evo
    exports_dir = Path("exports")
    mesh = build_boat_mesh(vektor_evo)
    mesh.write_stl(exports_dir / "vektor_evo.stl")
    mesh.write_obj(exports_dir / "vektor_evo.obj")
    print(f"    Exported 3D CAD mesh ({mesh.n_triangles} triangles) to exports/vektor_evo.{{stl,obj}}")

    boats_all = all_benchmarks() + [prandtl_box_foiler(), kite_dart(), vektor_evo]

    print("2/6 Generating polar comparison...")
    pol20 = [compute_polar(b, tws_kt=20.0) for b in boats_all]
    pol25 = [compute_polar(b, tws_kt=25.0) for b in [f50(), sailrocket2(), prandtl_box_foiler(), kite_dart(), vektor_evo]]
    plot_polar_comparison(pol20, pol25, out_dir / "polar_comparison.png")

    print("3/6 Generating cavitation & towing-tank thrust curves...")
    plot_cavitation_and_thrust(
        [f50(), sailrocket2(), prandtl_box_foiler(), vektor_evo],
        tws_kt=25.0, twa_deg=105.0, out_path=out_dir / "cavitation_envelope.png",
    )

    print("4/6 Generating 3D force-triangle bow-view comparison...")
    plot_force_triangle(f50(), vektor_evo, out_dir / "force_triangle_3d.png")

    print("5/6 Generating Vektor-Evo 3-view general arrangement & Pareto front...")
    plot_three_view(vektor_evo, out_dir / "vektor_three_view.png")

    ref_pts = []
    for rb in [f50(), sailrocket2(), prandtl_box_foiler(), kite_dart(), vektor_1()]:
        p20 = compute_polar(rb, tws_kt=20.0, twa_list=[35, 42, 60, 95, 108, 130, 148])
        p25 = compute_polar(rb, tws_kt=25.0, twa_list=[95, 105, 115])
        ref_pts.append((rb.name, p25.max_speed_kt, p20.course_speed_kt, 0.0))
    plot_pareto_evolution(evo, ref_pts, out_dir / "pareto_evolution.png")

    print("6/6 Running JONSWAP seaway time-domain trials...")
    sea = SeaState(hs=1.25, tp=5.2, seed=7)
    sea_runs = [
        simulate_seaway(b, tws_kt=20.0, twa_deg=105.0, sea=sea, duration_s=24.0, dt=0.02, gust_factor=0.12)
        for b in [sailrocket2(), f50(), kite_dart(), vektor_evo]
    ]
    plot_seaway_comparison(sea_runs, out_dir / "seaway_time_domain.png")
    for r in sea_runs:
        print(
            f"    Seaway {r.boat_name:14s}: mean={r.mean_speed_kt:5.1f} kt "
            f"({100*r.speed_retention:3.0f}% retention), slams={r.slam_events}, "
            f"breaches={r.breach_events}, airborne={100*r.airborne_fraction:4.1f}%, rms={r.rms_heave_g:.2f}g"
        )
    print(f"Done! Figures written to {out_dir}/")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="towtank", description="Virtual towing tank & evolutionary sailboat design lab")
    sub = parser.add_subparsers(dest="cmd", required=True)

    sub.add_parser("benchmarks", help="Run calibration checks on ILCA 7, J/105, F50, and Sailrocket 2")

    p_vpp = sub.add_parser("vpp", help="Compute full VPP polar for a built-in design or YAML file")
    p_vpp.add_argument("design", help="Design name (e.g. 'Vektor-1', 'F50') or path to YAML")
    p_vpp.add_argument("--tws", type=float, default=20.0, help="True wind speed at 10 m (knots)")
    p_vpp.add_argument("--hs", type=float, default=0.0, help="Significant wave height H_s (m)")
    p_vpp.add_argument("--tp", type=float, default=5.2, help="Peak wave period T_p (s)")

    p_sea = sub.add_parser("seaway", help="Run 3-DOF time-domain simulation in irregular JONSWAP waves")
    p_sea.add_argument("design", help="Design name or YAML path")
    p_sea.add_argument("--tws", type=float, default=20.0)
    p_sea.add_argument("--twa", type=float, default=105.0)
    p_sea.add_argument("--hs", type=float, default=1.25)
    p_sea.add_argument("--tp", type=float, default=5.2)
    p_sea.add_argument("--duration", type=float, default=24.0)

    p_evo = sub.add_parser("evolve", help="Evolve a maximum-performance Vektor design via Differential Evolution")
    p_evo.add_argument("--pop", type=int, default=12)
    p_evo.add_argument("--gens", type=int, default=8)
    p_evo.add_argument("--seed", type=int, default=42)
    p_evo.add_argument("--out", default="designs/vektor_evo.yaml")

    p_stl = sub.add_parser("export-stl", help="Export 3D procedural CAD mesh (.stl or .obj)")
    p_stl.add_argument("design", help="Design name or YAML path")
    p_stl.add_argument("--out", default="exports/boat.stl")

    p_fig = sub.add_parser("figures", help="Run evolution and rebuild all engineering figures & STL exports")
    p_fig.add_argument("--out-dir", default="docs/figures")
    p_fig.add_argument("--evo-yaml", default="designs/vektor_evo.yaml")
    p_fig.add_argument("--pop", type=int, default=12)
    p_fig.add_argument("--gens", type=int, default=8)
    p_fig.add_argument("--seed", type=int, default=42)

    args = parser.parse_args(argv)
    dispatch = {
        "benchmarks": cmd_benchmarks,
        "vpp": cmd_vpp,
        "seaway": cmd_seaway,
        "evolve": cmd_evolve,
        "export-stl": cmd_export_stl,
        "figures": cmd_figures,
    }
    return dispatch[args.cmd](args)


if __name__ == "__main__":
    raise SystemExit(main())
