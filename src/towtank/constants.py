"""SI physical constants and unit conversions for the virtual towing tank."""

from __future__ import annotations

# Fluid properties (15 °C standard sea-level air and 35 PSU seawater)
RHO_AIR: float = 1.225          # kg/m^3
NU_AIR: float = 1.48e-5         # m^2/s kinematic viscosity of air
RHO_WATER: float = 1025.0       # kg/m^3 seawater density
NU_WATER: float = 1.19e-6       # m^2/s kinematic viscosity of seawater

# Atmospheric & cavitation properties
GRAVITY: float = 9.80665        # m/s^2
P_ATM: float = 101325.0         # Pa
P_VAPOR: float = 1705.0         # Pa seawater vapor pressure at 15 °C

# Unit conversions
KT_TO_MS: float = 0.5144444444444445
MS_TO_KT: float = 1.0 / KT_TO_MS
DEG_TO_RAD: float = 0.017453292519943295
RAD_TO_DEG: float = 1.0 / DEG_TO_RAD

# Structural composite material properties (high-modulus aerospace carbon/epoxy prepreg, M40J/T1100 class)
CARBON_RHO: float = 1600.0              # kg/m^3
CARBON_SIGMA_ALLOW: float = 650.0e6     # Pa allowable bending stress (with FoS ~ 2.2)
CARBON_MODULUS: float = 210.0e9         # Pa longitudinal Young's modulus (HM UD spar cap)
CARBON_SHEAR_MODULUS: float = 22.0e9    # Pa +/-45° skin shear modulus

# High-modulus Dyneema / SK99 tether properties (for kite architectures)
DYNEEMA_SIGMA_ALLOW: float = 1.2e9      # Pa working stress (with FoS ~ 2.5)
DYNEEMA_RHO: float = 975.0              # kg/m^3
