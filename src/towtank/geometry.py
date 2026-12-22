"""Procedural 3D watertight CAD mesh generator and STL/OBJ exporter.

Generates clean triangulated 3D meshes directly from any ``BoatDesign`` using
pure NumPy (zero external CAD dependencies), suitable for 3D printing, Blender
rendering, OpenFOAM CFD meshing, or interactive WebGL preview.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import struct

import numpy as np

from .boat import BoatDesign
from .constants import DEG_TO_RAD


@dataclass
class Mesh3D:
    """Simple triangulated 3D mesh with vertex array (N, 3) and face indices (M, 3)."""

    vertices: np.ndarray
    faces: np.ndarray
    part_names: list[tuple[str, int, int]]  # (part_name, face_start, face_end)

    @property
    def n_triangles(self) -> int:
        return int(self.faces.shape[0])

    def bounds(self) -> tuple[np.ndarray, np.ndarray]:
        return self.vertices.min(axis=0), self.vertices.max(axis=0)

    def write_stl(self, path: str | Path) -> Path:
        """Write binary STL file with computed outward facet normals."""
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        v0 = self.vertices[self.faces[:, 0]]
        v1 = self.vertices[self.faces[:, 1]]
        v2 = self.vertices[self.faces[:, 2]]
        normals = np.cross(v1 - v0, v2 - v0)
        norms = np.linalg.norm(normals, axis=1, keepdims=True)
        normals = normals / np.maximum(norms, 1e-12)

        header = b"towtank procedural 3D sailboat mesh".ljust(80, b"\x00")
        n_tri = self.n_triangles
        with p.open("wb") as fh:
            fh.write(header)
            fh.write(struct.pack("<I", n_tri))
            for i in range(n_tri):
                fh.write(struct.pack(
                    "<12fH",
                    float(normals[i, 0]), float(normals[i, 1]), float(normals[i, 2]),
                    float(v0[i, 0]), float(v0[i, 1]), float(v0[i, 2]),
                    float(v1[i, 0]), float(v1[i, 1]), float(v1[i, 2]),
                    float(v2[i, 0]), float(v2[i, 1]), float(v2[i, 2]),
                    0,
                ))
        return p

    def write_obj(self, path: str | Path) -> Path:
        """Write Wavefront OBJ file grouped by boat component."""
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        with p.open("w", encoding="utf-8") as fh:
            fh.write("# towtank procedural 3D sailboat mesh\n")
            for v in self.vertices:
                fh.write(f"v {v[0]:.5f} {v[1]:.5f} {v[2]:.5f}\n")
            for name, f0, f1 in self.part_names:
                fh.write(f"g {name}\n")
                for tri in self.faces[f0:f1]:
                    fh.write(f"f {int(tri[0]) + 1} {int(tri[1]) + 1} {int(tri[2]) + 1}\n")
        return p


def _naca_00xx_ring(chord: float, tc: float, n_pts: int = 24) -> tuple[np.ndarray, np.ndarray]:
    """Closed 2D symmetric NACA-4 airfoil ring centered at quarter-chord."""
    beta = np.linspace(0.0, math.pi, n_pts // 2 + 1)
    xc = 0.5 * (1.0 - np.cos(beta))
    yt = 5.0 * tc * (
        0.2969 * np.sqrt(np.maximum(xc, 0.0))
        - 0.1260 * xc
        - 0.3516 * (xc ** 2)
        + 0.2843 * (xc ** 3)
        - 0.1036 * (xc ** 4)
    )
    # Upper TE -> LE, then lower LE -> TE (closed ring without duplicate endpoint)
    x_u = (0.25 - xc[::-1]) * chord
    y_u = yt[::-1] * chord
    x_l = (0.25 - xc[1:-1]) * chord
    y_l = -yt[1:-1] * chord
    return np.concatenate([x_u, x_l]), np.concatenate([y_u, y_l])


def _loft_closed_tube(rings: list[np.ndarray]) -> tuple[np.ndarray, np.ndarray]:
    """Loft a watertight triangulated surface through a sequence of (K, 3) rings with endcaps."""
    n_rings = len(rings)
    k = rings[0].shape[0]
    verts = np.vstack(rings)
    faces: list[list[int]] = []

    for r in range(n_rings - 1):
        base0 = r * k
        base1 = (r + 1) * k
        for j in range(k):
            jn = (j + 1) % k
            faces.append([base0 + j, base1 + j, base1 + jn])
            faces.append([base0 + j, base1 + jn, base0 + jn])

    # Cap start and end rings with centroid fan
    c0 = rings[0].mean(axis=0, keepdims=True)
    c1 = rings[-1].mean(axis=0, keepdims=True)
    idx0 = verts.shape[0]
    idx1 = idx0 + 1
    verts = np.vstack([verts, c0, c1])
    for j in range(k):
        jn = (j + 1) % k
        faces.append([idx0, jn, j])
        base_end = (n_rings - 1) * k
        faces.append([idx1, base_end + j, base_end + jn])

    return verts, np.asarray(faces, dtype=np.int32)


def _make_fuselage(
    lwl: float,
    beam: float,
    depth: float,
    y_offset: float = 0.0,
    z_offset: float = 0.25,
    symmetric_ends: bool = True,
    n_stations: int = 21,
    n_ring: int = 20,
) -> tuple[np.ndarray, np.ndarray]:
    """Loft a sleek wave-piercing fuselage/hull along the x-axis."""
    s_vals = np.linspace(-0.5, 0.5, n_stations)
    phi = np.linspace(0.0, 2.0 * math.pi, n_ring, endpoint=False)
    rings: list[np.ndarray] = []

    for s in s_vals:
        u = 2.0 * abs(s) if symmetric_ends else (2.0 * s if s > 0 else -1.6 * s)
        u = min(0.995, max(0.0, u))
        # Smooth Sears-Haack-inspired slenderness taper
        profile = max(0.03, (1.0 - u ** 2) ** 0.72)
        x = s * lwl
        half_b = 0.5 * beam * profile
        half_d = 0.5 * depth * profile
        # Slight aerodynamic cockpit crown near midship
        canopy = 0.22 * depth * math.exp(-((s / 0.22) ** 2))
        y = y_offset + half_b * np.cos(phi)
        z = z_offset + half_d * np.sin(phi) + canopy * np.maximum(0.0, np.sin(phi))
        rings.append(np.column_stack([np.full(n_ring, x), y, z]))
    return _loft_closed_tube(rings)


def _make_wing_panel(
    root_xyz: np.ndarray,
    tip_xyz: np.ndarray,
    chord_root: float,
    chord_tip: float,
    tc: float,
    n_span: int = 8,
) -> tuple[np.ndarray, np.ndarray]:
    """Loft a 3D airfoil lifting surface from root_xyz to tip_xyz (chord along +x)."""
    span_vec = tip_xyz - root_xyz
    span_len = max(float(np.linalg.norm(span_vec)), 1e-4)
    s_hat = span_vec / span_len
    x_hat = np.array([1.0, 0.0, 0.0])
    # Thickness normal perpendicular to chord (+x) and span
    n_hat = np.cross(x_hat, s_hat)
    n_norm = float(np.linalg.norm(n_hat))
    if n_norm < 1e-6:
        n_hat = np.array([0.0, 1.0, 0.0])
    else:
        n_hat /= n_norm

    rings: list[np.ndarray] = []
    for frac in np.linspace(0.0, 1.0, n_span):
        c = chord_root * (1.0 - frac) + chord_tip * frac
        ax, ay = _naca_00xx_ring(c, tc, n_pts=20)
        center = root_xyz + frac * span_vec
        pts = center[None, :] + ax[:, None] * x_hat[None, :] + ay[:, None] * n_hat[None, :]
        rings.append(pts)
    return _loft_closed_tube(rings)


def build_boat_mesh(boat: BoatDesign, cant_deg: float | None = None) -> Mesh3D:
    """Build a complete procedural 3D mesh for any ``BoatDesign``.

    Coordinate system: +x bow, +y leeward/starboard, +z upward (mean waterline z=0).
    """
    all_verts: list[np.ndarray] = []
    all_faces: list[np.ndarray] = []
    parts: list[tuple[str, int, int]] = []
    v_offset = 0
    f_offset = 0

    def _add(name: str, verts: np.ndarray, faces: np.ndarray) -> None:
        nonlocal v_offset, f_offset
        all_verts.append(verts)
        all_faces.append(faces + v_offset)
        parts.append((name, f_offset, f_offset + faces.shape[0]))
        v_offset += verts.shape[0]
        f_offset += faces.shape[0]

    z_hull = 0.25 if not boat.can_foil else 0.55
    hull_depth = max(0.45, 0.85 * boat.beam_wl_m)

    # 1. Hull(s) / Fuselage(s)
    if boat.n_hulls == 2:
        half_b = 0.5 * boat.beam_overall_m
        for idx, ys in enumerate((-half_b, +half_b)):
            v, f = _make_fuselage(boat.lwl_m, boat.beam_wl_m, hull_depth, y_offset=ys, z_offset=z_hull, symmetric_ends=False)
            _add(f"hull_{idx}", v, f)
        # Forward and aft airfoil cross-beams
        for idx, xb in enumerate((0.18 * boat.lwl_m, -0.22 * boat.lwl_m)):
            v, f = _make_wing_panel(
                np.array([xb, -half_b, z_hull + 0.15]),
                np.array([xb, +half_b, z_hull + 0.15]),
                chord_root=0.45, chord_tip=0.45, tc=0.22, n_span=5,
            )
            _add(f"crossbeam_{idx}", v, f)
    else:
        # Primary windward fuselage
        v, f = _make_fuselage(
            boat.lwl_m, boat.beam_wl_m, hull_depth,
            y_offset=0.0, z_offset=z_hull, symmetric_ends=boat.shunting,
        )
        _add("main_fuselage", v, f)

        # Leeward wing-pod & A-frame crossbeams for force-aligned proa / Vektor / Sailrocket
        if boat.rig_y_leeward_m > 1.2:
            pod_y = boat.rig_y_leeward_m
            v, f = _make_fuselage(
                boat.lwl_m * 0.42, boat.beam_wl_m * 0.62, hull_depth * 0.65,
                y_offset=pod_y, z_offset=z_hull * 0.85, symmetric_ends=boat.shunting,
            )
            _add("leeward_wing_pod", v, f)
            # Swept A-frame airfoil cross-beams from windward fuselage to leeward wing pod
            for idx, (x0, x1) in enumerate([(0.20 * boat.lwl_m, 0.06 * boat.lwl_m), (-0.20 * boat.lwl_m, -0.06 * boat.lwl_m)]):
                v, f = _make_wing_panel(
                    np.array([x0, 0.0, z_hull + 0.05]),
                    np.array([x1, pod_y, z_hull * 0.85]),
                    chord_root=0.38, chord_tip=0.28, tc=0.18, n_span=6,
                )
                _add(f"aframe_beam_{idx}", v, f)

    # 2. Aerodynamic Rig (wing_sail, box_wing, soft_sail, or kite)
    cant_use = cant_deg if cant_deg is not None else 0.5 * (boat.cant_min_deg + boat.cant_max_deg)
    cant_rad = cant_use * DEG_TO_RAD
    sy, sz = -math.sin(cant_rad), math.cos(cant_rad)
    rig_root = np.array([0.0, boat.rig_y_leeward_m, z_hull + 0.15])

    if boat.rig_type == "box_wing":
        # Two staggered wing planes joined by closed aerodynamic endplates!
        plane_area = 0.5 * boat.sail_area_m2
        c_mean = plane_area / max(boat.rig_span_m, 1.0)
        gap = boat.box_gap_ratio * boat.rig_span_m
        # Stagger forward/aft planes along x by +-0.55*gap, offset slightly in y/z normal
        n_perp = np.array([0.0, math.cos(cant_rad), math.sin(cant_rad)])
        p1_root = rig_root + np.array([+0.42 * gap, 0.0, 0.0]) - 0.35 * gap * n_perp
        p1_tip = p1_root + boat.rig_span_m * np.array([0.0, sy, sz])
        p2_root = rig_root + np.array([-0.42 * gap, 0.0, 0.0]) + 0.35 * gap * n_perp
        p2_tip = p2_root + boat.rig_span_m * np.array([0.0, sy, sz])

        v, f = _make_wing_panel(p1_root, p1_tip, c_mean * 1.12, c_mean * 0.85, boat.rig_tc)
        _add("box_wing_fwd", v, f)
        v, f = _make_wing_panel(p2_root, p2_tip, c_mean * 1.12, c_mean * 0.85, boat.rig_tc)
        _add("box_wing_aft", v, f)
        # Closed bottom and top aerodynamic endplates
        v, f = _make_wing_panel(p1_root, p2_root, c_mean * 1.05, c_mean * 1.05, 0.08, n_span=4)
        _add("box_endplate_root", v, f)
        v, f = _make_wing_panel(p1_tip, p2_tip, c_mean * 0.85, c_mean * 0.85, 0.08, n_span=4)
        _add("box_endplate_tip", v, f)
    elif boat.rig_type == "kite":
        # Draw tether strut & high arched kite wing (scaled down visually to 12 m altitude for mesh framing)
        k_alt = min(11.0, boat.tether_length_m * 0.35)
        k_center = np.array([0.0, boat.rig_y_leeward_m + 3.0, z_hull + k_alt])
        v, f = _make_wing_panel(
            np.array([0.0, boat.rig_y_leeward_m, z_hull]),
            k_center,
            chord_root=0.04, chord_tip=0.04, tc=0.5, n_span=4,
        )
        _add("kite_tether", v, f)
        c_mean = boat.sail_area_m2 / max(boat.rig_span_m, 1.0)
        v, f = _make_wing_panel(
            k_center + np.array([0.0, -0.45 * boat.rig_span_m, -0.8]),
            k_center + np.array([0.0, +0.45 * boat.rig_span_m, -0.8]),
            c_mean * 0.9, c_mean * 0.9, 0.14, n_span=6,
        )
        _add("kite_canopy", v, f)
    else:
        c_mean = boat.sail_area_m2 / max(boat.rig_span_m, 1.0)
        tip = rig_root + boat.rig_span_m * np.array([0.0, sy, sz])
        v, f = _make_wing_panel(rig_root, tip, c_mean * 1.25, c_mean * 0.65, boat.rig_tc)
        _add("main_wing", v, f)

    # 3. Main Hydrofoil + Strut + Rudder T-Foil(s)
    z_foil = -0.75
    y_foil = boat.foil_y_leeward_m
    c_foil = boat.foil_area_m2 / max(boat.foil_span_m, 0.25)

    # Piercing strut
    v, f = _make_wing_panel(
        np.array([0.0, y_foil, z_hull]),
        np.array([0.0, y_foil, z_foil]),
        chord_root=c_foil * 1.15, chord_tip=c_foil * 0.95, tc=0.09, n_span=4,
    )
    _add("main_strut", v, f)

    # Main submerged lifting/supercavitating foil
    if boat.force_aligned:
        # Inclined V / dihedral dual-regime main foil aligned with force line
        tilt = 32.0 * DEG_TO_RAD
        f_p0 = np.array([0.0, y_foil - 0.5 * boat.foil_span_m * math.cos(tilt), z_foil + 0.5 * boat.foil_span_m * math.sin(tilt)])
        f_p1 = np.array([0.0, y_foil + 0.5 * boat.foil_span_m * math.cos(tilt), z_foil - 0.5 * boat.foil_span_m * math.sin(tilt)])
    else:
        f_p0 = np.array([0.0, y_foil - 0.5 * boat.foil_span_m, z_foil])
        f_p1 = np.array([0.0, y_foil + 0.5 * boat.foil_span_m, z_foil])
    v, f = _make_wing_panel(f_p0, f_p1, c_foil * 1.1, c_foil * 0.75, boat.foil_tc, n_span=6)
    _add("main_hydrofoil", v, f)

    # Rudder / Canard T-foils (both ends for shunting craft!)
    rud_positions = [-0.44 * boat.lwl_m, +0.44 * boat.lwl_m] if boat.shunting else [-0.44 * boat.lwl_m]
    c_rud = boat.rudder_area_m2 / max(boat.rudder_span_m, 0.2)
    for idx, xr in enumerate(rud_positions):
        yr = 0.0 if boat.n_hulls == 1 else y_foil
        v, f = _make_wing_panel(
            np.array([xr, yr, z_hull]),
            np.array([xr, yr, z_foil * 0.85]),
            chord_root=c_rud * 1.05, chord_tip=c_rud * 0.9, tc=0.09, n_span=4,
        )
        _add(f"rudder_strut_{idx}", v, f)
        if boat.can_foil:
            v, f = _make_wing_panel(
                np.array([xr, yr - 0.5 * boat.rudder_span_m, z_foil * 0.85]),
                np.array([xr, yr + 0.5 * boat.rudder_span_m, z_foil * 0.85]),
                chord_root=c_rud * 0.95, chord_tip=c_rud * 0.75, tc=0.08, n_span=4,
            )
            _add(f"rudder_elevator_{idx}", v, f)

    return Mesh3D(
        vertices=np.vstack(all_verts),
        faces=np.vstack(all_faces),
        part_names=parts,
    )
