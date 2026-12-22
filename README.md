# towtank

A first-principles **virtual towing tank, 3D aero-hydro-structural VPP, and evolutionary naval-architecture lab** built to discover a new class of maximum-performance sailboat — without assuming conventional monohulls, upright masts, or fixed keels.

Part of the [seatrials](https://github.com/seatrials) ecosystem (with optional interoperability with [seastate](https://github.com/seatrials/seastate)).

---

## The Discovery: **Vektor-Evo**

Why do modern high-performance sailboats hit hard speed and versatility ceilings?

1. **The Heeling-Moment Wall:** Separating an upright sail ($z_a \approx +11\text{ m}$) from a submerged foil ($z_h \approx -1\text{ m}$) creates an enormous capsizing couple ($142\text{ kN}\cdot\text{m}$ on an F50 at 52 kt) that demands heavy beams, foils, and ballast.
2. **The Cavitation Wall (~52 kt):** Once the local cavitation number $\sigma = (p_{\text{atm}} + \rho_w g h - p_v)/(\tfrac{1}{2}\rho_w V^2)$ drops below $-C_{p,\min}$ on a subcavitating foil, sheet cavitation collapses lift and spikes drag.
3. **The Specialist Trap:** Vestas Sailrocket 2 solved both walls to reach 65.45 kt, *but* only on a single tack at ~110° TWA in dead-flat water. High-altitude kite-darters reach 60–70 kt in flat water, *but* lose ride-height stability under gusts in a choppy seaway.

From exact 3D roll-moment closure, the force line of a wing canted windward by $\theta$ at leeward beam offset $y_{\text{root}}$ passes straight through a hydrofoil at $(y_h, -d)$ when:

$$y_{\text{root}} - y_h = \frac{r_{\text{CE}} + d\cos\theta}{\sin\theta}$$

Uniting four architectural breakthroughs into a single double-ended craft — and letting a coupled structural/VPP/seaway evolutionary optimizer refine its 9-gene geometry — produced **Vektor-Evo**:

- **Staggered Prandtl Closed Box-Wing ($45.1\text{ m}^2$, $8.4\text{ m}$ span, $r_{\text{CE}} = 3.88\text{ m}$):** Splits sail area across two staggered planes joined by closed aerodynamic endplates, cutting induced drag via Prandtl's Best Wing System ($k_{\text{box}} \approx 0.69$) while slashing center-of-effort radius by ~35% so force-line closure fits on a compact $8.0\text{ m}$ articulated carbon A-beam.
- **Active Force-Line Lock ($\theta \in [15.8^\circ, 46^\circ]$):** Cuts net heeling moment from **142.2 kN·m** (F50) to **8.9 kN·m** (**93.7% reduction**), allowing a featherweight **507 kg** total sailing mass (incl. 2-person tandem crew in an enclosed wave-piercing fuselage).
- **Double-Ended Micronesian Shunting Symmetry:** Reverses bow/stern to change tacks (~4 s shunt), preserving the optimal windward-fuselage / leeward-wing geometry on **both tacks** upwind and downwind.
- **Dual-Regime Staged Hydrofoil ($0.245\text{ m}^2$, HM carbon $t/c = 0.0975$):** High-AR laminar subcavitating foil for early takeoff and upwind VMG, handing off seamlessly before inception to a base-ventilated parabolic-wedge supercavitating foil to punch straight through the 52 kt wall to **69.8 kt**.

![Vektor-Evo three-view general arrangement and 3D CAD mesh](docs/figures/vektor_three_view.png)

---

## Head-to-Head Tank Results

All boats are evaluated in the **same** 3D physics engine with real ITTC-1957 viscous drag, Delft/Michell wave resistance, Brockett cavitation inception, Tulin supercavitating theory, and coupled high-modulus carbon structural checks (`t/c`, stress, tip deflection, mass).

| Craft | Category | Mass (kg) | 20 kt Peak | 25 kt Peak | 20 kt Course VMG | 1.25 m Seaway Mean (20 kt) | Seaway Airborne | Both Tacks & Upwind | Struct OK |
|---|---:|---:|---:|---:|---:|---:|---:|:---:|:---:|
| **ILCA 7** | Benchmark | 139 | 12.6 kt | — | 5.2 kt *(14 kt)* | — | 0% | Yes | Yes |
| **J/105** | Benchmark | 3,970 | 9.0 kt | — | 5.0 kt *(14 kt)* | — | 0% | Yes | Yes |
| **F50** | Benchmark | 2,925 | 51.8 kt | 57.3 kt | 30.5 kt | **50.5 kt** *(98%)* | **99.8%** | Yes | Yes |
| **Sailrocket 2** | Benchmark | 275 | 36.8 kt | 57.1 kt *(62.4 @ 27 kt)* | 0.0 kt | 22.4 kt *(62%)* | 19.3% | No *(1-tack reach)* | Yes |
| **Prandtl-Box** | Novel | 700 | 45.9 kt | 52.3 kt | 30.7 kt | — | — | Yes | Yes |
| **Kite-Dart** | Novel | 265 | 60.3 kt | 69.5 kt | 33.8 kt | 17.7 kt *(29%)* | 14.4% | Yes | Yes |
| **Vektor-Evo** | **Evolved** | **507** | **53.7 kt** | **69.8 kt** | **33.9 kt** | **50.5 kt** *(94%)* | **96.7%** | **Yes *(shunts)*** | **Yes** |

### Velocity Prediction Polars (20 kt & 25 kt TWS)

![Velocity Prediction Polars comparing benchmarks and novel architectures](docs/figures/polar_comparison.png)

### Force-Line Closure vs. Conventional Upright Foiler

![Bow-view 3D force triangle comparing F50 and Vektor-Evo](docs/figures/force_triangle_3d.png)

### Breaking the Cavitation Wall & Towing-Tank Net Thrust

![Hydrofoil L/D across the cavitation wall and towing-tank net thrust curves](docs/figures/cavitation_envelope.png)

### Time-Domain Seaway Trial (JONSWAP $H_s = 1.25\text{ m}$, $T_p = 5.2\text{ s}$, ±12% Gusts)

Flat-water speed alone is not enough. In irregular waves with gusts, low-clearance speed-strip proas (`Sailrocket 2`) and elastic-tether kites (`Kite-Dart`) suffer repeated hull slams, whereas `Vektor-Evo`'s rigid flapped box-wing and active PID foil-flap controller maintain **96.7% airborne flight** at **50.5 kt mean speed**:

![Time-domain JONSWAP seaway comparison](docs/figures/seaway_time_domain.png)

### Multi-Objective Evolutionary Design Discovery

![Evolutionary Pareto frontier and generation convergence](docs/figures/pareto_evolution.png)

---

## Quickstart

Requires Python 3.10+.

```bash
git clone https://github.com/seatrials/towtank && cd towtank
python3 -m venv .venv && .venv/bin/pip install -e '.[dev]'
```

Run the virtual towing tank from the CLI:

```bash
# Verify benchmark calibration (ILCA 7, J/105, F50, Sailrocket 2)
towtank benchmarks

# Compute full VPP polar for any built-in design or YAML spec
towtank vpp designs/vektor_evo.yaml --tws 25

# Run a 3-DOF time-domain simulation in irregular JONSWAP waves
towtank seaway designs/vektor_evo.yaml --tws 20 --hs 1.25 --tp 5.2

# Evolve a new design with coupled composite structural sizing
towtank evolve --pop 12 --gens 8 --out designs/my_vektor.yaml

# Export a 3D watertight CAD mesh (.stl or .obj) for Blender, 3D printing, or OpenFOAM
towtank export-stl designs/vektor_evo.yaml --out exports/vektor_evo.stl

# Rebuild all figures, evolved YAML, and 3D STL/OBJ exports
towtank figures
```

Or use the Python API directly:

```python
from towtank import BoatDesign, SeaState, compute_polar, simulate_seaway, build_boat_mesh

boat = BoatDesign.from_yaml("designs/vektor_evo.yaml")
polar = compute_polar(boat, tws_kt=25.0)
print(f"{boat.name}: peak {polar.max_speed_kt:.1f} kt, course {polar.course_speed_kt:.1f} kt")

seaway = simulate_seaway(boat, tws_kt=20.0, twa_deg=105.0, sea=SeaState(hs=1.25, tp=5.2))
print(f"Seaway mean: {seaway.mean_speed_kt:.1f} kt ({100*seaway.airborne_fraction:.0f}% airborne)")

mesh = build_boat_mesh(boat)
mesh.write_stl("exports/vektor_evo.stl")
```

---

## Repository Structure

| Path | Description |
|---|---|
| `src/towtank/foils.py` | Aero/hydro lifting surfaces, Prandtl box-wing factor, Brockett cavitation, Tulin supercavitating & dual-regime foils |
| `src/towtank/hull.py` | ITTC-1957 friction, Delft/Michell wave resistance, planing transition, added wave drag, parasitic windage |
| `src/towtank/structure.py` | Coupled HM carbon-fiber spar, foil, beam, and tether structural sizing & deflection limits |
| `src/towtank/vpp.py` | Exact 3D vector 6-DOF steady-state Velocity Prediction Program with takeoff-hump reachability |
| `src/towtank/seaway.py` | 3-DOF time-domain simulator over JONSWAP waves with orbital velocities and PID ride-height control |
| `src/towtank/evolve.py` | Parallel multi-objective Differential Evolution naval architect and Pareto archive |
| `src/towtank/geometry.py` | Pure-NumPy procedural 3D CAD mesh generator with binary `.stl` and `.obj` export |
| `designs/*.yaml` | Human-readable specifications for all benchmark, novel, and evolved designs |
| `exports/vektor_evo.stl` | Ready-to-inspect 4,160-triangle 3D CAD mesh of **Vektor-Evo** |
| `docs/physics.md` | Full mathematical derivation of the fluid, cavitation, structural, and wave models |
| `tests/` | Unit, benchmark calibration, force-balance, seaway, evolution, and STL export tests |
