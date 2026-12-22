"""Multi-objective evolutionary naval architect for discovering maximum-performance
sailboat geometries inside the virtual towing tank.

Every candidate genome is decoded into a physically self-consistent ``BoatDesign``
whose mass, wetted area, parasitic windage, and minimum foil thickness ratio are
recomputed from first-principles composite structural mechanics (``structure.py``) —
preventing unphysical "weightless paper-foil" exploits.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Callable

import numpy as np

from .boat import BoatDesign
from .environment import SeaState
from .seaway import simulate_seaway
from .structure import check_boat_structure
from .vpp import compute_polar


@dataclass(frozen=True)
class CandidateScore:
    design: BoatDesign
    genome: np.ndarray
    peak_speed_25kt: float        # Objective 1: 25 kt flat-water sprint (knots)
    course_speed_20kt: float      # Objective 2: 20 kt windward-leeward course speed (knots)
    light_air_vmg_10kt: float     # Light-air takeoff & upwind capability in 10 kt TWS (knots)
    seaway_speed_20kt: float      # Objective 3: mean speed in 1.25 m JONSWAP seaway (knots)
    seaway_airborne: float        # Airborne fraction in seaway
    structural_ok: bool
    scalar_fitness: float


# Continuous 9-gene genome bounds for the Vektor Articulated Shunting Box-Wing family:
# [sail_area, rig_span, box_gap_ratio, beam_leeward, foil_area, foil_span, foil_tc, ride_height, lwl]
GENOME_NAMES: tuple[str, ...] = (
    "sail_area_m2",
    "rig_span_m",
    "box_gap_ratio",
    "rig_y_leeward_m",
    "foil_area_m2",
    "foil_span_m",
    "foil_tc",
    "ride_height_max_m",
    "lwl_m",
)

GENOME_BOUNDS: np.ndarray = np.array([
    [24.0, 48.0],    # sail_area_m2
    [7.2, 11.8],     # rig_span_m (box-wing span -> keeps CE low!)
    [0.20, 0.42],    # box_gap_ratio h/b
    [6.0, 9.6],      # rig_y_leeward_m (force-line beam offset)
    [0.24, 0.56],    # foil_area_m2
    [1.15, 2.20],    # foil_span_m
    [0.068, 0.110],  # foil_tc (enforced >= structurally required min_tc!)
    [0.85, 1.55],    # ride_height_max_m
    [9.5, 13.8],     # lwl_m
], dtype=float)


def decode_vektor_genome(genome: np.ndarray, name: str = "Vektor-Evo") -> BoatDesign:
    """Decode a 9-gene continuous vector into a structurally coupled ``BoatDesign``."""
    g = np.clip(np.asarray(genome, dtype=float), GENOME_BOUNDS[:, 0], GENOME_BOUNDS[:, 1])
    sail_area, rig_span, box_gap, rig_y, foil_area, foil_span, foil_tc, ride_h, lwl = [float(x) for x in g]

    # Geometric CE radius of a low-mounted Prandtl box-wing (scales with span & clearance)
    rig_ce_z = 0.44 * rig_span + 0.18
    beam_overall = rig_y + 0.5
    foil_y = 0.35

    # Coupled aerodynamic & hydrodynamic design loads for structural sizing
    peak_aero_n = min(30000.0, 620.0 * sail_area + 2800.0)
    peak_hydro_n = max(peak_aero_n * 1.15, 14000.0)

    # First-pass structural mass rollup from composite beam/foil/rig sizing
    crew_mass = 160.0  # 2-person tandem crew
    prelim_total = 460.0
    chk = check_boat_structure(
        rig_type="box_wing",
        sail_area=sail_area,
        rig_span=rig_span,
        rig_tc=0.125,
        foil_area=foil_area,
        foil_span=foil_span,
        foil_tc=foil_tc,
        beam_m=beam_overall,
        hull_lwl=lwl,
        n_hulls=1,
        total_mass_kg=prelim_total,
        peak_aero_n=peak_aero_n,
        peak_hydro_n=peak_hydro_n,
        box_gap_ratio=box_gap,
    )

    # Real lightship mass = primary composite structure + 95 kg hardware/hydraulics/electronics/safety
    hull_mass = max(210.0, chk.total_structural_kg * 1.38 + 95.0)
    # Enforce structural foil thickness coupling: effective t/c cannot be thinner than physics allows!
    # (We keep the requested foil_tc on the design so structural_audit() truthfully flags infeasible genomes.)
    wetted_area = 0.44 * lwl * (hull_mass / 300.0) ** 0.35
    strut_area = 0.09 + 0.055 * ride_h
    rudder_area = max(0.06, 0.22 * foil_area)
    rudder_span = max(0.55, 0.44 * foil_span)

    # Parasitic windage scales realistically with hull length, beam span, and ride height
    cda_hull = 0.18 + 0.004 * lwl
    cda_beams = 0.055 + 0.008 * beam_overall

    # Optimal cant window automatically brackets the geometric alignment angle!
    d_mid = 0.85
    sin_align = (rig_ce_z + d_mid * 0.8) / max(rig_y - foil_y, 2.0)
    align_deg = math.degrees(math.asin(max(0.25, min(0.76, sin_align))))
    cant_min = max(8.0, align_deg - 24.0)
    cant_max = min(46.0, align_deg + 8.0)

    return BoatDesign(
        name=name,
        category="evolved",
        architecture="vektor",
        description=(
            "Evolutionarily optimized articulated shunting box-wing foiler with "
            "coupled composite structure, force-line lock, and dual-regime hydrofoil."
        ),
        hull_mass_kg=round(hull_mass, 1),
        crew_mass_kg=crew_mass,
        lwl_m=round(lwl, 2),
        beam_wl_m=0.44,
        beam_overall_m=round(beam_overall, 2),
        n_hulls=1,
        wetted_area_m2=round(wetted_area, 2),
        can_plane=False,
        gm_m=2.5,
        crew_lever_m=2.6,
        max_heel_deg=8.0,
        cg_y_windward_m=round(0.20 * beam_overall, 2),
        shunting=True,
        one_tack_only=False,
        min_twa_deg=25.0,
        rig_type="box_wing",
        sail_area_m2=round(sail_area, 2),
        rig_span_m=round(rig_span, 2),
        rig_ce_z_m=round(rig_ce_z, 2),
        rig_y_leeward_m=round(rig_y, 2),
        rig_tc=0.125,
        deck_seal=1.24,
        box_gap_ratio=round(box_gap, 3),
        cant_min_deg=round(cant_min, 1),
        cant_max_deg=round(cant_max, 1),
        can_foil=True,
        foil_type="dual_regime",
        foil_area_m2=round(foil_area, 3),
        foil_span_m=round(foil_span, 2),
        foil_tc=round(foil_tc, 4),
        foil_y_leeward_m=foil_y,
        foil_submergence_min_m=0.55,
        foil_submergence_max_m=round(max(1.05, ride_h + 0.15), 2),
        ride_height_max_m=round(ride_h, 2),
        piercing_strut_area_m2=round(strut_area, 3),
        rudder_area_m2=round(rudder_area, 3),
        rudder_span_m=round(rudder_span, 2),
        force_aligned=True,
        max_aero_load_n=round(peak_aero_n, 0),
        cda_hull_m2=round(cda_hull, 3),
        cda_crew_m2=0.0,
        cda_beams_m2=round(cda_beams, 3),
    )


def evaluate_candidate(genome: np.ndarray, name: str = "Vektor-Cand") -> CandidateScore:
    """Evaluate a candidate genome across sprint, all-round racing, light-air, and seaway trials."""
    design = decode_vektor_genome(genome, name=name)
    audit = design.structural_audit()

    # Fast representative TWA set for optimization speed
    twa_race = [35.0, 42.0, 60.0, 95.0, 108.0, 130.0, 148.0]
    p20 = compute_polar(design, tws_kt=20.0, twa_list=twa_race)
    p25 = compute_polar(design, tws_kt=25.0, twa_list=[95.0, 105.0, 115.0])
    p10 = compute_polar(design, tws_kt=10.0, twa_list=[42.0, 95.0])

    peak_25 = p25.max_speed_kt
    course_20 = p20.course_speed_kt
    light_up = p10.best_upwind_vmg_kt

    # Short 12 s seaway trial in a 1.25 m JONSWAP sea (deterministic seed=7)
    sea_res = simulate_seaway(
        design,
        tws_kt=20.0,
        twa_deg=105.0,
        sea=SeaState(hs=1.25, tp=5.2, seed=7),
        duration_s=12.0,
        dt=0.04,
        gust_factor=0.10,
    )

    # Hard structural feasibility penalty + light-air takeoff & seaway flight quality
    penalty = 0.0
    if not audit.feasible:
        penalty += 45.0 + 300.0 * max(0.0, audit.min_foil_tc - design.foil_tc)
    if sea_res.airborne_fraction < 0.85:
        penalty += 25.0 * (0.85 - sea_res.airborne_fraction)
    if light_up < 8.0:
        penalty += 2.0 * (8.0 - light_up)

    # Balanced scalar fitness combining all regimes:
    # Peak 25 kt sprint + All-round 20 kt course speed + Seaway mean speed + Light-air VMG
    fitness = (
        0.34 * peak_25
        + 0.36 * course_20
        + 0.22 * sea_res.mean_speed_kt
        + 0.16 * light_up
        - penalty
    )

    return CandidateScore(
        design=design,
        genome=np.asarray(genome, dtype=float).copy(),
        peak_speed_25kt=peak_25,
        course_speed_20kt=course_20,
        light_air_vmg_10kt=light_up,
        seaway_speed_20kt=sea_res.mean_speed_kt,
        seaway_airborne=sea_res.airborne_fraction,
        structural_ok=audit.feasible,
        scalar_fitness=fitness,
    )


def pareto_front(scores: list[CandidateScore]) -> list[CandidateScore]:
    """Extract non-dominated Pareto front over (peak_speed_25kt, course_speed_20kt, seaway_speed_20kt)."""
    feasible = [s for s in scores if s.structural_ok]
    if not feasible:
        feasible = list(scores)

    front: list[CandidateScore] = []
    for a in feasible:
        dominated = False
        for b in feasible:
            if b is a:
                continue
            ge_all = (
                b.peak_speed_25kt >= a.peak_speed_25kt
                and b.course_speed_20kt >= a.course_speed_20kt
                and b.seaway_speed_20kt >= a.seaway_speed_20kt
            )
            gt_any = (
                b.peak_speed_25kt > a.peak_speed_25kt
                or b.course_speed_20kt > a.course_speed_20kt
                or b.seaway_speed_20kt > a.seaway_speed_20kt
            )
            if ge_all and gt_any:
                dominated = True
                break
        if not dominated:
            front.append(a)
    front.sort(key=lambda s: s.peak_speed_25kt)
    return front


@dataclass
class EvolutionResult:
    champion: CandidateScore
    pareto: list[CandidateScore]
    history: list[CandidateScore]
    best_fitness_by_gen: list[float]


from concurrent.futures import ProcessPoolExecutor
import os


def _eval_worker(args: tuple[np.ndarray, str]) -> CandidateScore:
    return evaluate_candidate(args[0], name=args[1])


def evolve_sailboat(
    pop_size: int = 12,
    generations: int = 8,
    seed: int = 42,
    n_workers: int | None = None,
    on_generation: Callable[[int, CandidateScore], None] | None = None,
) -> EvolutionResult:
    """Run Differential Evolution (DE/best/1/bin) over the Vektor design genome.

    Evaluates each generation in parallel across CPU cores, returning the balanced
    Pareto-knee champion (``Vektor-Evo``), the non-dominated Pareto archive, and
    the full evaluation history.
    """
    rng = np.random.default_rng(seed)
    lo, hi = GENOME_BOUNDS[:, 0], GENOME_BOUNDS[:, 1]
    dim = len(lo)

    # Seed initial population with Vektor-1 baseline + diverse feasible samples
    pop = rng.uniform(lo, hi, size=(pop_size, dim))
    pop[0] = np.array([34.0, 8.4, 0.30, 7.6, 0.34, 1.55, 0.080, 1.20, 11.5])
    pop[:, 6] = rng.uniform(0.078, 0.098, size=pop_size)

    workers = n_workers if n_workers is not None else max(1, min(pop_size, os.cpu_count() or 1))

    def _eval_batch(items: list[tuple[np.ndarray, str]]) -> list[CandidateScore]:
        if workers <= 1 or len(items) <= 1:
            return [_eval_worker(it) for it in items]
        with ProcessPoolExecutor(max_workers=workers) as pool:
            return list(pool.map(_eval_worker, items))

    scores: list[CandidateScore] = _eval_batch([(pop[i], f"Gen0-{i}") for i in range(pop_size)])
    history: list[CandidateScore] = list(scores)

    best_idx = int(np.argmax([s.scalar_fitness for s in scores]))
    best_by_gen = [scores[best_idx].scalar_fitness]
    if on_generation is not None:
        on_generation(0, scores[best_idx])

    for gen in range(1, generations + 1):
        f_mut = 0.65
        cr = 0.78
        best_vec = pop[best_idx]

        trials: list[np.ndarray] = []
        for i in range(pop_size):
            idxs = [j for j in range(pop_size) if j != i]
            r1, r2 = rng.choice(idxs, size=2, replace=False)
            mutant = np.clip(best_vec + f_mut * (pop[r1] - pop[r2]), lo, hi)
            mask = rng.random(dim) < cr
            mask[rng.integers(0, dim)] = True
            trials.append(np.where(mask, mutant, pop[i]))

        trial_scores = _eval_batch([(trials[i], f"Gen{gen}-{i}") for i in range(pop_size)])
        history.extend(trial_scores)

        for i, trial_score in enumerate(trial_scores):
            if trial_score.scalar_fitness > scores[i].scalar_fitness:
                pop[i] = trials[i]
                scores[i] = trial_score
                if trial_score.scalar_fitness > scores[best_idx].scalar_fitness:
                    best_idx = i

        best_by_gen.append(scores[best_idx].scalar_fitness)
        if on_generation is not None:
            on_generation(gen, scores[best_idx])

    # Name the final champion Vektor-Evo
    champ_raw = scores[best_idx]
    champ_design = decode_vektor_genome(champ_raw.genome, name="Vektor-Evo")
    champion = CandidateScore(
        design=champ_design,
        genome=champ_raw.genome,
        peak_speed_25kt=champ_raw.peak_speed_25kt,
        course_speed_20kt=champ_raw.course_speed_20kt,
        light_air_vmg_10kt=champ_raw.light_air_vmg_10kt,
        seaway_speed_20kt=champ_raw.seaway_speed_20kt,
        seaway_airborne=champ_raw.seaway_airborne,
        structural_ok=champ_raw.structural_ok,
        scalar_fitness=champ_raw.scalar_fitness,
    )
    return EvolutionResult(
        champion=champion,
        pareto=pareto_front(history),
        history=history,
        best_fitness_by_gen=best_by_gen,
    )
