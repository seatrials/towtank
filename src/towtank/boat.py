"""Unified composable sailboat specification supporting conventional, foiling,
box-wing, tethered-kite, and articulated force-aligned architectures.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

import yaml

from .structure import StructuralCheck, check_boat_structure


@dataclass
class BoatDesign:
    """Complete parametric engineering specification of a sailboat.

    All units are SI (metres, kilograms, square metres, degrees for user-facing angles).
    """

    name: str
    category: str                 # "benchmark", "novel", "evolved"
    architecture: str             # "monohull", "foiling_cat", "speed_proa", "box_foiler", "kite_dart", "vektor"
    description: str = ""

    # --- Mass & Hydrostatic Geometry ---
    hull_mass_kg: float = 120.0   # Lightship total (hull + rig + foils + ballast)
    crew_mass_kg: float = 80.0    # Total crew mass (kg)
    ballast_kg: float = 0.0       # Fixed keel ballast mass (kg, included in hull_mass_kg)
    lwl_m: float = 6.0            # Waterline length of primary hull (m)
    beam_wl_m: float = 0.65       # Waterline beam of a single hull (m)
    beam_overall_m: float = 2.0   # Overall beam / outrigger span (m)
    n_hulls: int = 1              # Waterborne hulls at rest (1 or 2)
    wetted_area_m2: float = 4.5   # Static wetted hull area at rest (m^2)
    can_plane: bool = False       # Flat aft planing hull (e.g., dinghy)
    gm_m: float = 0.8             # Transverse metacentric height GM for hydrostatic RM (m)
    crew_lever_m: float = 1.2     # Max crew hiking/trapeze/pod windward lever arm (m)
    max_heel_deg: float = 35.0    # Max practical sailing heel angle (deg)
    cg_y_windward_m: float = 0.0  # Windward offset of static CG relative to main foil (m, >= 0)
    shunting: bool = False        # True if double-ended shunting proa (symmetric on both tacks)
    one_tack_only: bool = False   # True if strictly asymmetric 1-tack speed craft (e.g., Sailrocket 2)
    min_twa_deg: float = 30.0     # Minimum practical TWA (deg) (e.g., Sailrocket ~80 deg)

    # --- Aerodynamic Rig ---
    rig_type: str = "wing_sail"   # "soft_sail", "wing_sail", "box_wing", "kite"
    sail_area_m2: float = 20.0    # Total aerodynamic area (m^2)
    rig_span_m: float = 9.0       # Wing/mast span (m)
    rig_ce_z_m: float = 4.8       # Center of effort height above waterline when upright (m)
    rig_y_leeward_m: float = 0.0  # Leeward mounting offset of wing base relative to main foil (m)
    rig_tc: float = 0.14          # Aerodynamic wing thickness ratio t/c
    deck_seal: float = 1.10       # Endplate / deck-sealing effective AR multiplier
    box_gap_ratio: float = 0.25   # Gap/span ratio h/b for "box_wing"
    cant_min_deg: float = 0.0     # Min windward cant angle (deg; >= 0 tilts top toward windward!)
    cant_max_deg: float = 0.0     # Max windward cant angle (deg; > 0 lifts aero force UPWARD)
    tether_length_m: float = 0.0  # Kite tether length (m) for rig_type == "kite"
    tether_attach_z_m: float = 0.4  # Kite tether attachment height above waterline (m)
    kite_elev_min_deg: float = 15.0
    kite_elev_max_deg: float = 45.0

    # --- Hydrodynamic Foils & Appendages ---
    can_foil: bool = True
    foil_type: str = "subcavitating"  # "subcavitating", "supercavitating", "dual_regime"
    foil_area_m2: float = 0.55        # Main lifting/lateral hydrofoil area (m^2)
    foil_span_m: float = 2.2          # Main hydrofoil span (m)
    foil_tc: float = 0.08             # Main foil thickness ratio t/c
    foil_y_leeward_m: float = 0.0     # Leeward offset of main lifting foil from boat centerline (m)
    foil_submergence_min_m: float = 0.45
    foil_submergence_max_m: float = 1.15
    ride_height_max_m: float = 0.85   # Maximum hull clearance above mean waterline when foiling (m)
    piercing_strut_area_m2: float = 0.25  # Surface-piercing strut wetted area (m^2)
    rudder_area_m2: float = 0.14      # Rudder / stabilizer foil area (m^2)
    rudder_span_m: float = 0.90       # Rudder foil span (m)
    force_aligned: bool = False       # True if aero lift line intersects inclined hold-down foil
    windward_foil_pull_n: float = 0.0 # Optional windward T-foil downward RM assist (N)
    max_aero_load_n: float = 18000.0  # Structural rig design load limit (N)

    # --- Parasitic Aerodynamic Windage ---
    cda_hull_m2: float = 0.28         # Hull/pod frontal drag area C_D * A (m^2)
    cda_crew_m2: float = 0.12         # Crew aerodynamic drag area (0 if enclosed cockpit)
    cda_beams_m2: float = 0.08        # Cross-beams / rigging / trampoline C_D * A (m^2)

    # --- Optional calibration / metadata ---
    notes: dict[str, Any] = field(default_factory=dict)

    @property
    def total_mass_kg(self) -> float:
        return self.hull_mass_kg + self.crew_mass_kg

    @property
    def aspect_ratio_aero(self) -> float:
        return (self.rig_span_m ** 2) / max(self.sail_area_m2, 0.5)

    @property
    def aspect_ratio_hydro(self) -> float:
        return (self.foil_span_m ** 2) / max(self.foil_area_m2, 0.05)

    def structural_audit(self, peak_aero_n: float | None = None, peak_hydro_n: float | None = None) -> StructuralCheck:
        """Run composite carbon-fiber structural sizing check on this design."""
        p_aero = peak_aero_n if peak_aero_n is not None else min(self.max_aero_load_n, self.total_mass_kg * 18.0)
        p_hydro = peak_hydro_n if peak_hydro_n is not None else max(p_aero * 1.15, self.total_mass_kg * 15.0)
        return check_boat_structure(
            rig_type=self.rig_type,
            sail_area=self.sail_area_m2,
            rig_span=self.rig_span_m,
            rig_tc=self.rig_tc,
            foil_area=self.foil_area_m2,
            foil_span=self.foil_span_m,
            foil_tc=self.foil_tc,
            beam_m=self.beam_overall_m,
            hull_lwl=self.lwl_m,
            n_hulls=self.n_hulls,
            total_mass_kg=self.total_mass_kg,
            peak_aero_n=p_aero,
            peak_hydro_n=p_hydro,
            box_gap_ratio=self.box_gap_ratio,
        )

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)

    def to_yaml(self, path: str | Path) -> Path:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        with p.open("w", encoding="utf-8") as fh:
            yaml.safe_dump(self.to_dict(), fh, sort_keys=False)
        return p

    @classmethod
    def from_yaml(cls, path: str | Path) -> "BoatDesign":
        with Path(path).open("r", encoding="utf-8") as fh:
            data = yaml.safe_load(fh)
        return cls(**data)
