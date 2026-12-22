# Physics & Mathematical Formulation

`towtank` evaluates every sailboat — whether a 1970 Olympic dinghy, a SailGP F50, a world-record speed proa, or an evolutionarily discovered box-wing foiler — using the same coupled 3D aero-hydro-structural equations.

## 1. Coordinate System & Atmospheric Boundary Layer

In the boat-fixed frame (true wind coming from port at true wind angle $\gamma \in (0, \pi)$):
- $+x$: forward along the bow
- $+y$: leeward (starboard)
- $+z$: upward from mean sea level ($z = 0$)

True wind speed increases logarithmically with altitude $z$ over water (roughness length $z_0 = 2 \times 10^{-4}\text{ m}$):

$$V_T(z) = V_{T,10} \frac{\ln(z / z_0)}{\ln(10 / z_0)}$$

Apparent wind at the aerodynamic center of effort is $\vec{V}_A = \vec{V}_T(z_{\text{CE}}) - \vec{V}_B$.

## 2. Exact 3D Canted Aerodynamics & Force-Line Alignment

For a wing or box-wing mounted at leeward beam offset $y_{\text{root}}$ and canted **windward** by angle $\theta$ from vertical, the span unit vector is $\hat{s} = (0, -\sin\theta, \cos\theta)$. The inflow normal to the span is:

$$\vec{V}_{A,\perp} = \vec{V}_A - (\vec{V}_A \cdot \hat{s})\hat{s}$$

Lift acts along $\hat{l} = \text{normalize}(\vec{V}_{A,\perp} \times \hat{s})$, which has both a forward drive component, a leeward side component $F_{ay} > 0$, and an **upward vertical component** $F_{az} > 0$ whenever $\theta > 0$.

### The Geometric Force-Line Theorem

With the wing center-of-effort at radius $r_{\text{CE}}$ from the root, $(y_a, z_a) = (y_{\text{root}} - r_{\text{CE}}\sin\theta,\ r_{\text{CE}}\cos\theta)$, and the main hydrofoil at $(y_h, -d)$, the roll moment of the aerodynamic lift line about the hydrofoil vanishes identically when:

$$d_\perp = (y_{\text{root}} - y_h)\sin\theta - r_{\text{CE}} - d\cos\theta = 0 \implies y_{\text{root}} - y_h = \frac{r_{\text{CE}} + d\cos\theta}{\sin\theta}$$

This single geometric equation drives the **Vektor** synthesis:
1. A tall single wing ($r_{\text{CE}} \approx 6\text{ m}$) would require an impractical $>11\text{ m}$ cross-beam to align.
2. Splitting the sail area into a staggered **Prandtl closed box-wing** cuts $r_{\text{CE}}$ by ~35% while simultaneously reducing 3D induced drag by Prandtl's Best Wing System factor:
   $$k_{\text{box}}(h/b) = \frac{1 + 0.45(h/b)}{1.04 + 2.81(h/b)}$$
   allowing exact force-line closure on a compact ~7.5 m carbon cross-beam!

## 3. Hydrodynamics, Cavitation Wall & Dual-Regime Foils

Local cavitation number at boat speed $V_B$ and foil depth $h$:

$$\sigma = \frac{p_{\text{atm}} + \rho_w g h - p_v}{\tfrac{1}{2}\rho_w V_B^2}$$

- **Subcavitating laminar foils** follow Brockett's pressure-envelope inception criterion:
  $$-C_{p,\min}(C_L, t/c) = 1.75(t/c) + 0.55|C_L| + 0.22 C_L^2$$
  When $\sigma < -C_{p,\min}$ (~50–54 kt for thin carbon racing foils), sheet cavitation degrades lift and spikes cavity drag.
- **Base-ventilated / supercavitating parabolic-wedge foils** (Tulin linearized cavity theory) intentionally run a ventilated cavity over the suction face at $\sigma < 0.30$: wetted skin friction drops toward single-sided flow while cavity lift drag scales as $0.28(1 + 0.5\sigma)C_L^2/\pi$, sustaining viable $L/D$ past 70 kt at the cost of higher low-speed base drag.
- **Dual-regime staged foils** (`Vektor` architecture) combine a high-aspect subcavitating foil for early takeoff and upwind VMG with a smooth handoff to a base-ventilated supercavitating wedge before inception, paying a realistic 6% stowage/junction drag penalty.

## 4. Coupled Composite Structural Sizing

No geometry is evaluated without paying its real mass and thickness cost. For every hydrofoil of span $b$, area $S$, and peak hydrodynamic load $F_h$:
- Root bending moment $M_{\text{root}} = 0.42 \, F_h \, L_{\text{cant}}$ sizes minimum thickness $t/c$ against both HM carbon allowable bending stress ($\sigma_{\text{allow}} = 650\text{ MPa}$) and tip-deflection stiffness ($\delta / L_{\text{cant}} \le 7.5\%$, $E = 210\text{ GPa}$).
- Wing spars, endplates, cross-beams, and fuselage shells accumulate composite mass directly into `hull_mass_kg`.

## 5. Steady VPP & Time-Domain JONSWAP Seaway

- **Steady VPP (`vpp.py`)**: Maximizes net forward thrust $T_{\max}(V_B) = \max_{\text{trim}}(F_{ax} - D_{\text{hydro}})$ subject to roll-moment, load, and cavitation physics, then finds the **first** zero-crossing from positive to negative thrust via Brent's method — guaranteeing every foiling speed is physically reachable through the displacement takeoff hump.
- **Time-Domain Seaway (`seaway.py`)**: Synthesizes a 24-component deep-water JONSWAP wave spectrum (with orbital velocities $u_{\text{orb}}, w_{\text{orb}}$ attenuated by $e^{-kz}$) and integrates 3-DOF surge, heave, and pitch with an active rate-limited PID foil-flap ride-height controller, counting hull wave-slams and foil ventilation breaches.
