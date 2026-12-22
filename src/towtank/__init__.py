"""towtank: first-principles virtual towing tank and evolutionary sailboat lab."""

from .boat import BoatDesign
from .designs import (
    all_benchmarks,
    all_novel_candidates,
    f50,
    get_design,
    ilca7,
    j105,
    kite_dart,
    prandtl_box_foiler,
    sailrocket2,
    vektor_1,
)
from .environment import SeaState, WindProfile
from .evolve import CandidateScore, EvolutionResult, decode_vektor_genome, evolve_sailboat
from .geometry import Mesh3D, build_boat_mesh
from .seaway import SeawayRunResult, simulate_seaway
from .vpp import PolarCurve, PolarPoint, StateEvaluation, compute_polar, solve_steady_speed, thrust_curve

__version__ = "0.1.0"

__all__ = [
    "__version__",
    "BoatDesign",
    "WindProfile",
    "SeaState",
    "StateEvaluation",
    "PolarPoint",
    "PolarCurve",
    "solve_steady_speed",
    "compute_polar",
    "thrust_curve",
    "SeawayRunResult",
    "simulate_seaway",
    "CandidateScore",
    "EvolutionResult",
    "decode_vektor_genome",
    "evolve_sailboat",
    "Mesh3D",
    "build_boat_mesh",
    "ilca7",
    "j105",
    "f50",
    "sailrocket2",
    "prandtl_box_foiler",
    "kite_dart",
    "vektor_1",
    "all_benchmarks",
    "all_novel_candidates",
    "get_design",
]
