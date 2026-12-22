"""Publication-grade engineering figures for the virtual towing tank."""

from __future__ import annotations

import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np

from .boat import BoatDesign
from .constants import DEG_TO_RAD, KT_TO_MS, MS_TO_KT
from .environment import SeaState
from .evolve import EvolutionResult
from .foils import evaluate_hydro_foil
from .geometry import build_boat_mesh
from .seaway import SeawayRunResult
from .vpp import PolarCurve, solve_steady_speed, thrust_curve

# Clean engineering palette
PALETTE = {
    "ILCA 7": "#7f8c8d",
    "J/105": "#5d6d7e",
    "F50": "#2980b9",
    "Sailrocket 2": "#e67e22",
    "Prandtl-Box": "#16a085",
    "Kite-Dart": "#8e44ad",
    "Vektor-1": "#c0392b",
    "Vektor-Evo": "#e11d48",
}


def _color(name: str) -> str:
    return PALETTE.get(name, "#0f766e")


def _style_ax(ax: plt.Axes) -> None:
    ax.grid(True, linestyle="--", alpha=0.35, color="#94a3b8")
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)


def plot_polar_comparison(
    polars_20: list[PolarCurve],
    polars_25: list[PolarCurve],
    out_path: str | Path,
) -> Path:
    """Side-by-side half-polar diagrams at 20 kt and 25 kt TWS."""
    fig = plt.figure(figsize=(13.5, 6.2), dpi=180, facecolor="white")

    for idx, (title, curves, r_max) in enumerate([
        ("20 kt True Wind (All-Round Racing & Takeoff)", polars_20, 68.0),
        ("25 kt True Wind (Supercavitating Sprint Regime)", polars_25, 80.0),
    ]):
        ax = fig.add_subplot(1, 2, idx + 1, projection="polar")
        ax.set_theta_zero_location("N")
        ax.set_theta_direction(-1)
        ax.set_thetamin(0)
        ax.set_thetamax(180)
        ax.set_rlim(0, r_max)
        ax.set_title(title, pad=18, fontsize=11.5, fontweight="bold", color="#0f172a")
        ax.grid(True, linestyle="--", alpha=0.35, color="#64748b")

        # Mark approximate ~52 kt subcavitating cavitation wall
        th_ring = np.linspace(0, math.pi, 120)
        ax.plot(th_ring, np.full_like(th_ring, 52.0), linestyle=":", linewidth=1.4, color="#64748b", alpha=0.8)
        ax.text(math.radians(17), 53.5, "Subcav. wall (~52 kt)", fontsize=7.5, color="#475569")

        for curve in curves:
            valid = [p for p in curve.points if p.speed_kt > 0.2]
            if not valid:
                continue
            thetas = [p.twa_deg * DEG_TO_RAD for p in valid]
            radii = [p.speed_kt for p in valid]
            lw = 2.8 if "Vektor" in curve.boat_name else (2.0 if curve.boat_name in ("F50", "Sailrocket 2", "Kite-Dart") else 1.5)
            ls = "--" if curve.boat_name == "Sailrocket 2" else "-"
            zorder = 5 if "Vektor-Evo" in curve.boat_name else 3
            ax.plot(
                thetas, radii,
                label=f"{curve.boat_name} (max {curve.max_speed_kt:.1f} kt)",
                color=_color(curve.boat_name),
                linewidth=lw,
                linestyle=ls,
                zorder=zorder,
            )

        ax.legend(loc="lower left", bbox_to_anchor=(-0.18, -0.14), fontsize=8.2, frameon=True, facecolor="white", framealpha=0.92)

    fig.suptitle("Virtual Towing Tank — Velocity Prediction Polars (Flat Water)", fontsize=13.5, fontweight="bold", color="#0f172a", y=0.99)
    fig.tight_layout(rect=[0, 0.04, 1, 0.94])
    p = Path(out_path)
    p.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(p, dpi=180)
    plt.close(fig)
    return p


def plot_cavitation_and_thrust(
    boats: list[BoatDesign],
    tws_kt: float,
    twa_deg: float,
    out_path: str | Path,
) -> Path:
    """Two-panel physics plot: Hydrofoil L/D across the cavitation wall & Towing-Tank Net Thrust curves."""
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 5.4), dpi=180, facecolor="white")

    # Panel 1: Hydrofoil L/D vs boat speed (10 - 78 kt) at constant lift coefficient C_L = 0.28
    speeds_kt = np.linspace(10.0, 78.0, 140)
    for label, ftype, col, ls in [
        ("Subcavitating laminar foil (F50 class)", "subcavitating", "#2980b9", "-"),
        ("Base-ventilated supercavitating wedge (Sailrocket 2)", "supercavitating", "#e67e22", "--"),
        ("Dual-regime staged foil (Vektor-Evo)", "dual_regime", "#e11d48", "-"),
    ]:
        lds = []
        for vk in speeds_kt:
            res = evaluate_hydro_foil(
                foil_type=ftype, area=0.36, span=1.6, thickness_ratio=0.078,
                speed_ms=float(vk) * KT_TO_MS, cl_target=0.28, submergence_m=0.75,
            )
            lds.append(res.ld_ratio)
        lw = 2.8 if ftype == "dual_regime" else 2.0
        ax1.plot(speeds_kt, lds, label=label, color=col, linewidth=lw, linestyle=ls)

    ax1.axvspan(48.0, 56.0, color="#fef3c7", alpha=0.7, label="Subcavitating inception zone (48-56 kt)")
    ax1.set_title("Hydrofoil L/D Across the Cavitation Wall (C_L = 0.28, h = 0.75 m)", fontsize=10.5, fontweight="bold")
    ax1.set_xlabel("Boat Speed (knots)")
    ax1.set_ylabel("Hydrodynamic Lift-to-Drag Ratio (L/D)")
    ax1.set_ylim(0, 26)
    _style_ax(ax1)
    ax1.legend(fontsize=8.2, loc="upper right", frameon=True)

    # Panel 2: Towing-Tank Net Forward Thrust vs Speed at TWS & TWA
    v_scan = np.linspace(4.0, 76.0, 38)
    ax2.axhline(0.0, color="#0f172a", linewidth=1.2, linestyle="-")
    for b in boats:
        evs = thrust_curve(b, tws_kt=tws_kt, twa_deg=twa_deg, speeds_kt=v_scan)
        net_kn = [e.net_thrust_n / 1000.0 for e in evs]
        lw = 2.8 if "Vektor" in b.name else 2.0
        ls = "--" if b.name == "Sailrocket 2" else "-"
        ax2.plot(v_scan, net_kn, label=b.name, color=_color(b.name), linewidth=lw, linestyle=ls)

    ax2.set_title(f"Towing-Tank Net Thrust Curve (TWS = {tws_kt:.0f} kt, TWA = {twa_deg:.0f}°)", fontsize=10.5, fontweight="bold")
    ax2.set_xlabel("Boat Speed (knots)")
    ax2.set_ylabel("Net Forward Thrust  F_aero,x - D_hydro  (kN)")
    ax2.set_ylim(-6.0, 9.0)
    _style_ax(ax2)
    ax2.legend(fontsize=8.5, loc="upper right", frameon=True)

    fig.tight_layout()
    p = Path(out_path)
    p.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(p, dpi=180)
    plt.close(fig)
    return p


def plot_force_triangle(f50_boat: BoatDesign, vektor_boat: BoatDesign, out_path: str | Path) -> Path:
    """Front-elevation (bow view) force-balance comparison: Conventional Foiler vs Vektor Force-Line Lock."""
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.2, 6.0), dpi=180, facecolor="white")

    pt_f50 = solve_steady_speed(f50_boat, tws_kt=20.0, twa_deg=110.0)
    pt_vek = solve_steady_speed(vektor_boat, tws_kt=20.0, twa_deg=105.0)

    for ax, boat, pt, subtitle in [
        (ax1, f50_boat, pt_f50, "Conventional Upright Foiler (F50): Huge Heeling Couple"),
        (ax2, vektor_boat, pt_vek, f"{vektor_boat.name}: Collinear Force-Line Lock (>90% RM Relief)"),
    ]:
        st = pt.state
        # Waterline
        ax.axhline(0.0, color="#0284c7", linewidth=1.6, linestyle="-", alpha=0.8)
        ax.fill_between([-7, 11], -4, 0, color="#e0f2fe", alpha=0.45)

        # Draw boat front silhouette (y horizontal, z vertical)
        if boat.n_hulls == 2:
            hb = 0.5 * boat.beam_overall_m
            ax.plot([-hb, hb], [0.8, 0.8], color="#334155", linewidth=4.0)
            ax.scatter([-hb, hb], [0.8, 0.8], s=140, color="#334155", zorder=4)
            # Upright wing
            ax.plot([0.0, 0.0], [0.8, 0.8 + boat.rig_span_m * 0.55], color="#2980b9", linewidth=5.0, label="Wing-sail")
            # Leeward L-foil
            ax.plot([boat.foil_y_leeward_m, boat.foil_y_leeward_m], [0.8, -st.submergence_m], color="#0f172a", linewidth=3.5)
            ax.plot([boat.foil_y_leeward_m - 1.0, boat.foil_y_leeward_m + 0.8], [-st.submergence_m, -st.submergence_m], color="#0f172a", linewidth=4.5)
        else:
            # Windward fuselage & leeward wing pod + crossbeam
            ax.plot([0.0, boat.rig_y_leeward_m], [0.9, 0.85], color="#334155", linewidth=3.5)
            ax.scatter([0.0], [0.9], s=180, color="#1e293b", zorder=5, label="Windward fuselage")
            ax.scatter([boat.rig_y_leeward_m], [0.85], s=90, color="#475569", zorder=5)
            # Canted box-wing
            cr = st.cant_deg * DEG_TO_RAD
            tip_y = boat.rig_y_leeward_m - boat.rig_span_m * math.sin(cr)
            tip_z = 0.85 + boat.rig_span_m * math.cos(cr)
            ax.plot([boat.rig_y_leeward_m, tip_y], [0.85, tip_z], color="#e11d48", linewidth=5.0, label=f"Box-wing (cant {st.cant_deg:.1f}°)")
            # Inclined dual-regime foil
            ax.plot([boat.foil_y_leeward_m, boat.foil_y_leeward_m], [0.9, -st.submergence_m], color="#0f172a", linewidth=3.0)
            ax.plot([boat.foil_y_leeward_m - 0.7, boat.foil_y_leeward_m + 0.7], [-st.submergence_m + 0.4, -st.submergence_m - 0.4], color="#0f172a", linewidth=4.5)

        # Plot Aero & Hydro Force Vectors scaled cleanly
        ya, za = st.aero_ce_xyz[1], st.aero_ce_xyz[2]
        yh, zh = st.hydro_ce_xyz[1], st.hydro_ce_xyz[2]
        scale = 3.8 / max(math.hypot(st.aero_side_n, st.aero_vert_n), 100.0)

        # Aero force vector (leeward +y, upward +z)
        ax.annotate(
            "", xy=(ya + st.aero_side_n * scale, za + st.aero_vert_n * scale), xytext=(ya, za),
            arrowprops=dict(arrowstyle="-|>", color="#dc2626", lw=2.6, mutation_scale=16),
        )
        ax.text(ya + st.aero_side_n * scale + 0.25, za + st.aero_vert_n * scale, "F_aero", color="#dc2626", fontweight="bold", fontsize=9.5)

        # Dashed line of action extending back from Aero CE
        dir_y, dir_z = st.aero_side_n, st.aero_vert_n
        dnorm = max(math.hypot(dir_y, dir_z), 1e-6)
        ux, uz = dir_y / dnorm, dir_z / dnorm
        ax.plot([ya - 11.0 * ux, ya + 4.5 * ux], [za - 11.0 * uz, za + 4.5 * uz], linestyle="--", color="#dc2626", alpha=0.55, linewidth=1.3)

        # Hydro resultant force vector (windward -y, vertical W - F_az)
        w_n = boat.total_mass_kg * 9.80665
        f_hy = -st.aero_side_n
        f_hz = w_n - st.aero_vert_n
        ax.annotate(
            "", xy=(yh + f_hy * scale, zh + f_hz * scale), xytext=(yh, zh),
            arrowprops=dict(arrowstyle="-|>", color="#0369a1", lw=2.6, mutation_scale=16),
        )
        ax.text(yh + f_hy * scale - 1.5, zh + f_hz * scale - 0.4, "F_hydro", color="#0369a1", fontweight="bold", fontsize=9.5)

        # Summary callout box
        hm_knm = st.heeling_moment_nm / 1000.0
        txt = (
            f"Speed @ 20 kt TWS: {pt.speed_kt:.1f} kt\n"
            f"Net Heeling Moment: {hm_knm:.1f} kN·m\n"
            f"Aero Vertical Lift: {st.aero_vert_n/1000.0:+.1f} kN\n"
            f"Mass: {boat.total_mass_kg:.0f} kg  |  Heel: {st.heel_deg:.1f}°"
        )
        ax.text(
            0.03, 0.96, txt, transform=ax.transAxes, va="top", ha="left", fontsize=8.5,
            bbox=dict(boxstyle="round,pad=0.45", facecolor="white", edgecolor="#cbd5e1", alpha=0.94),
        )

        ax.set_title(subtitle, fontsize=10.2, fontweight="bold", color="#0f172a")
        ax.set_xlabel("Transverse Position y — Windward (-) to Leeward (+) [m]")
        ax.set_ylabel("Vertical Position z [m]")
        ax.set_xlim(-6.5, 10.5)
        ax.set_ylim(-3.5, 14.5)
        ax.set_aspect("equal", adjustable="box")
        _style_ax(ax)

    fig.suptitle("Why Force-Line Alignment Breaks the Righting-Moment Wall (Bow View, Wind from Left)", fontsize=12.5, fontweight="bold", color="#0f172a")
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    p = Path(out_path)
    p.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(p, dpi=180)
    plt.close(fig)
    return p


def plot_three_view(boat: BoatDesign, out_path: str | Path) -> Path:
    """Engineering 3-view + 3D isometric rendering directly from procedural CAD mesh."""
    mesh = build_boat_mesh(boat)
    verts = mesh.vertices
    faces = mesh.faces

    fig = plt.figure(figsize=(13.5, 8.2), dpi=180, facecolor="white")

    part_colors = {
        "main_fuselage": "#1e293b",
        "leeward_wing_pod": "#475569",
        "aframe_beam_0": "#64748b",
        "aframe_beam_1": "#64748b",
        "box_wing_fwd": "#e11d48",
        "box_wing_aft": "#be123c",
        "box_endplate_root": "#9f1239",
        "box_endplate_tip": "#9f1239",
        "main_wing": "#e11d48",
        "main_strut": "#0284c7",
        "main_hydrofoil": "#0369a1",
        "rudder_strut_0": "#0284c7",
        "rudder_strut_1": "#0284c7",
        "rudder_elevator_0": "#0369a1",
        "rudder_elevator_1": "#0369a1",
    }

    from matplotlib.collections import PolyCollection

    # Helper to draw 2D orthographic projection of triangulated parts cleanly solid
    def _draw_ortho(ax: plt.Axes, ix: int, iy: int, title: str, xlabel: str, ylabel: str, waterline: bool = False) -> None:
        if waterline:
            ax.axhline(0.0, color="#0ea5e9", linestyle="--", linewidth=1.2, alpha=0.8)
        for name, f0, f1 in mesh.part_names:
            col = part_colors.get(name, "#334155")
            tris = verts[faces[f0:f1]]
            polys = np.stack([tris[:, :, ix], tris[:, :, iy]], axis=-1)
            pc = PolyCollection(polys, facecolors=col, edgecolors=col, linewidths=0.12, alpha=0.90)
            ax.add_collection(pc)
        ax.autoscale_view()
        ax.set_title(title, fontsize=10.5, fontweight="bold", color="#0f172a")
        ax.set_xlabel(xlabel)
        ax.set_ylabel(ylabel)
        ax.set_aspect("equal", adjustable="datalim")
        _style_ax(ax)

    ax_prof = fig.add_subplot(2, 2, 1)
    _draw_ortho(ax_prof, 0, 2, "Profile View (Side Elevation — Shunting Symmetric)", "x (m)", "z (m)", waterline=True)

    ax_bow = fig.add_subplot(2, 2, 2)
    _draw_ortho(ax_bow, 1, 2, "Bow View (Force-Aligned Canted Box-Wing & Foil)", "y leeward (m)", "z (m)", waterline=True)

    ax_plan = fig.add_subplot(2, 2, 3)
    _draw_ortho(ax_plan, 0, 1, "Plan View (Top Down — A-Frame Beam & Staggered Wings)", "x (m)", "y leeward (m)", waterline=False)

    # 3D Isometric view
    ax_iso = fig.add_subplot(2, 2, 4, projection="3d")
    for name, f0, f1 in mesh.part_names:
        col = part_colors.get(name, "#334155")
        tris = verts[faces[f0:f1]]
        poly = Poly3DCollection(tris, facecolors=col, edgecolors="#0f172a", linewidths=0.06, alpha=0.90)
        ax_iso.add_collection3d(poly)
    lo, hi = mesh.bounds()
    mid = 0.5 * (lo + hi)
    span = max(hi - lo) * 0.55
    ax_iso.set_xlim(mid[0] - span, mid[0] + span)
    ax_iso.set_ylim(mid[1] - span, mid[1] + span)
    ax_iso.set_zlim(mid[2] - span, mid[2] + span)
    ax_iso.view_init(elev=22, azim=-48)
    ax_iso.set_title("3D Isometric CAD Mesh (STL/OBJ Exportable)", fontsize=10.5, fontweight="bold", color="#0f172a")
    ax_iso.set_xlabel("x (m)")
    ax_iso.set_ylabel("y (m)")
    ax_iso.set_zlabel("z (m)")

    fig.suptitle(
        f"{boat.name} — General Arrangement  |  LWL {boat.lwl_m:.1f} m · Beam {boat.beam_overall_m:.1f} m · "
        f"Box-Wing {boat.sail_area_m2:.1f} m² · Foil {boat.foil_area_m2:.2f} m² · Mass {boat.total_mass_kg:.0f} kg",
        fontsize=12.0, fontweight="bold", color="#0f172a",
    )
    fig.tight_layout(rect=[0, 0, 1, 0.95])
    p = Path(out_path)
    p.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(p, dpi=180)
    plt.close(fig)
    return p


def plot_pareto_evolution(
    evo: EvolutionResult,
    reference_points: list[tuple[str, float, float, float]],
    out_path: str | Path,
) -> Path:
    """Plot multi-objective evolutionary Pareto frontier vs benchmarks."""
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 5.5), dpi=180, facecolor="white")

    feas = [s for s in evo.history if s.structural_ok]
    infeas = [s for s in evo.history if not s.structural_ok]

    if infeas:
        ax1.scatter(
            [s.course_speed_20kt for s in infeas],
            [s.peak_speed_25kt for s in infeas],
            c="#cbd5e1", s=22, marker="x", alpha=0.55, label="Structurally infeasible genomes",
        )

    sc = ax1.scatter(
        [s.course_speed_20kt for s in feas],
        [s.peak_speed_25kt for s in feas],
        c=[s.seaway_speed_20kt for s in feas],
        cmap="viridis", s=40, alpha=0.82, edgecolors="none", label="Feasible evolved candidates",
    )
    cb = fig.colorbar(sc, ax=ax1, pad=0.02)
    cb.set_label("Seaway Mean Speed @ 20 kt, H_s=1.25 m (kt)", fontsize=8.5)

    # 2D non-dominated envelope over (course_speed_20kt, peak_speed_25kt) for clean monotone curve
    pf2d = []
    for a in sorted(feas, key=lambda s: -s.course_speed_20kt):
        if not pf2d or a.peak_speed_25kt > pf2d[-1].peak_speed_25kt:
            pf2d.append(a)
    pf2d.sort(key=lambda s: s.course_speed_20kt)
    ax1.plot([s.course_speed_20kt for s in pf2d], [s.peak_speed_25kt for s in pf2d], color="#e11d48", linewidth=2.2, linestyle="-", label="2D Sprint/Course frontier")

    # Highlight 3D Pareto-optimal seaway-aware points
    ax1.scatter(
        [s.course_speed_20kt for s in evo.pareto],
        [s.peak_speed_25kt for s in evo.pareto],
        facecolors="none", edgecolors="#e11d48", linewidths=1.3, s=68, zorder=6, label="3D Pareto archive (incl. seaway)",
    )

    # Champion star
    ch = evo.champion
    ax1.scatter([ch.course_speed_20kt], [ch.peak_speed_25kt], s=220, marker="*", color="#e11d48", edgecolors="#0f172a", linewidths=1.0, zorder=8, label=f"Vektor-Evo ({ch.peak_speed_25kt:.1f} / {ch.course_speed_20kt:.1f} kt)")

    # Reference benchmarks & novel candidates with clean non-overlapping label offsets
    offsets = {
        "Sailrocket 2": (8, 5),
        "F50": (-34, -14),
        "Prandtl-Box": (8, -3),
        "Vektor-1": (-56, 3),
        "Kite-Dart": (-56, 7),
    }
    for name, pk25, crs20, _ in reference_points:
        ax1.scatter([crs20], [pk25], s=85, marker="D", color=_color(name), edgecolors="#0f172a", linewidths=0.9, zorder=7)
        dx, dy = offsets.get(name, (6, 4))
        ax1.annotate(name, (crs20, pk25), xytext=(dx, dy), textcoords="offset points", fontsize=8.5, fontweight="bold", color=_color(name))

    ax1.set_xlim(-2.0, 40.5)
    ax1.set_title("Multi-Objective Design Space: Sprint vs All-Round Course Speed", fontsize=10.5, fontweight="bold")
    ax1.set_xlabel("20 kt Windward-Leeward Course Speed (knots)")
    ax1.set_ylabel("25 kt Peak Sprint Speed (knots)")
    _style_ax(ax1)
    ax1.legend(fontsize=7.6, loc="lower left", frameon=True)

    # Panel 2: Fitness convergence over generations
    gens = np.arange(len(evo.best_fitness_by_gen))
    ax2.plot(gens, evo.best_fitness_by_gen, marker="o", color="#e11d48", linewidth=2.4)
    ax2.fill_between(gens, min(evo.best_fitness_by_gen) - 0.5, evo.best_fitness_by_gen, color="#fecdd3", alpha=0.35)
    ax2.set_title("Evolutionary Naval Architect Convergence (Coupled Structure + VPP + Seaway)", fontsize=10.2, fontweight="bold")
    ax2.set_xlabel("Generation")
    ax2.set_ylabel("Composite Multi-Regime Fitness Score")
    _style_ax(ax2)

    fig.tight_layout()
    p = Path(out_path)
    p.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(p, dpi=180)
    plt.close(fig)
    return p


def plot_seaway_comparison(results: list[SeawayRunResult], out_path: str | Path) -> Path:
    """Time-domain seaway towing-tank comparison: wave surface vs hull flight height and speed traces."""
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(13.2, 6.8), dpi=180, sharex=True, facecolor="white")

    # Reference wave profile from the first run
    ref = results[0]
    ax1.fill_between(ref.t, -1.5, ref.wave_eta_m, color="#bae6fd", alpha=0.55, label=f"JONSWAP Sea (H_s={ref.hs_m:.2f} m, T_p={ref.tp_s:.1f} s)")
    ax1.plot(ref.t, ref.wave_eta_m, color="#0284c7", linewidth=1.2)

    for res in results:
        lw = 2.5 if "Vektor" in res.boat_name else 1.8
        ls = "--" if res.boat_name == "Sailrocket 2" else "-"
        ax1.plot(
            res.t, res.heave_m,
            label=f"{res.boat_name} (slams={res.slam_events}, airborne={100*res.airborne_fraction:.0f}%)",
            color=_color(res.boat_name), linewidth=lw, linestyle=ls,
        )
        ax2.plot(
            res.t, res.speed_kt,
            label=f"{res.boat_name} (mean {res.mean_speed_kt:.1f} kt, retention {100*res.speed_retention:.0f}%)",
            color=_color(res.boat_name), linewidth=lw, linestyle=ls,
        )

    ax1.set_title(f"Time-Domain Towing-Tank Seaway Trial — TWS {ref.tws_kt:.0f} kt, TWA {ref.twa_deg:.0f}°, ±12% Gusts", fontsize=11.5, fontweight="bold")
    ax1.set_ylabel("Hull Height z / Wave η (m)")
    ax1.set_ylim(-1.1, 2.1)
    _style_ax(ax1)
    ax1.legend(fontsize=8.3, loc="upper right", ncol=2, frameon=True)

    ax2.set_xlabel("Time (s)")
    ax2.set_ylabel("Instantaneous Boat Speed (knots)")
    _style_ax(ax2)
    ax2.legend(fontsize=8.3, loc="lower right", frameon=True)

    fig.tight_layout()
    p = Path(out_path)
    p.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(p, dpi=180)
    plt.close(fig)
    return p
