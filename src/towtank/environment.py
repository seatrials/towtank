"""Wind boundary-layer profile and JONSWAP spectral seaway model.

Supports standalone analytical operation and optional interoperability with
``seatrials/seastate`` when installed.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any

import numpy as np

from .constants import GRAVITY, KT_TO_MS


@dataclass(frozen=True)
class WindProfile:
    """Logarithmic atmospheric boundary layer over water.

    Parameters
    ----------
    tws_10m : float
        True wind speed at 10 m reference height (m/s).
    z0 : float
        Aerodynamic sea-surface roughness length (m). Default 2e-4 m corresponds
        to an open moderate sea (Charnock relation for ~15-20 kt).
    gust_factor : float
        Fractional gust amplitude for time-domain runs (0.0 for steady VPP).
    """

    tws_10m: float
    z0: float = 2.0e-4
    gust_factor: float = 0.0

    @classmethod
    def from_knots(cls, tws_kt: float, z0: float = 2.0e-4, gust_factor: float = 0.0) -> "WindProfile":
        return cls(tws_10m=tws_kt * KT_TO_MS, z0=z0, gust_factor=gust_factor)

    def speed_at(self, z: float, t: float = 0.0) -> float:
        """True wind speed (m/s) at height z (m) above mean sea level."""
        z_eff = max(float(z), 0.25)
        log_ratio = math.log(z_eff / self.z0) / math.log(10.0 / self.z0)
        base = self.tws_10m * max(log_ratio, 0.25)
        if self.gust_factor > 0.0:
            # Smooth multi-harmonic gust modulation
            gust = 1.0 + self.gust_factor * (
                0.6 * math.sin(0.37 * t) + 0.4 * math.sin(0.83 * t + 1.1)
            )
            return max(0.5, base * gust)
        return base


@dataclass
class SeaState:
    """Spectral JONSWAP sea state for wave clearance, added resistance, and time-domain runs.

    Parameters
    ----------
    hs : float
        Significant wave height H_s (m). 0.0 represents flat towing-tank water.
    tp : float
        Peak wave period T_p (s).
    gamma : float
        JONSWAP peak enhancement factor (3.3 for typical fetch-limited coastal sea).
    wave_heading_rel : float
        Wave propagation direction relative to boat heading (rad).
        pi = head seas (waves traveling aft relative to boat); 0 = following seas.
    n_components : int
        Number of discrete spectral components for time-domain synthesis.
    seed : int
        RNG seed for deterministic random wave phases.
    """

    hs: float = 0.0
    tp: float = 5.0
    gamma: float = 3.3
    wave_heading_rel: float = math.pi
    n_components: int = 24
    seed: int = 42

    def __post_init__(self) -> None:
        self._init_spectrum()

    def _init_spectrum(self) -> None:
        if self.hs <= 1e-6 or self.tp <= 1e-6:
            self.omegas = np.array([1.0], dtype=float)
            self.amplitudes = np.array([0.0], dtype=float)
            self.wavenumbers = np.array([1.0 / GRAVITY], dtype=float)
            self.phases = np.array([0.0], dtype=float)
            return

        omega_p = 2.0 * math.pi / self.tp
        omegas = np.linspace(0.55 * omega_p, 2.8 * omega_p, self.n_components)
        d_omega = omegas[1] - omegas[0]

        # Standard JONSWAP spectral shape S(omega)
        sigma = np.where(omegas <= omega_p, 0.07, 0.09)
        r = np.exp(-0.5 * ((omegas - omega_p) / (sigma * omega_p)) ** 2)
        s_raw = (omegas ** -5) * np.exp(-1.25 * (omega_p / omegas) ** 4) * (self.gamma ** r)

        # Normalize spectral energy m0 = (H_s / 4)^2
        m0_raw = float(np.sum(s_raw) * d_omega)
        m0_target = (self.hs / 4.0) ** 2
        s_omega = s_raw * (m0_target / max(m0_raw, 1e-18))

        rng = np.random.default_rng(self.seed)
        self.omegas = omegas
        self.amplitudes = np.sqrt(2.0 * s_omega * d_omega)
        self.wavenumbers = (omegas ** 2) / GRAVITY  # deep-water dispersion
        self.phases = rng.uniform(0.0, 2.0 * math.pi, size=self.n_components)

    @classmethod
    def flat(cls) -> "SeaState":
        return cls(hs=0.0, tp=5.0)

    @classmethod
    def from_wind_fetch(cls, tws_kt: float, fetch_km: float = 15.0, seed: int = 42) -> "SeaState":
        """Fetch-limited JONSWAP sea state from Hasselmann (1973) relations."""
        u10 = max(tws_kt * KT_TO_MS, 1.0)
        x_dimless = GRAVITY * (fetch_km * 1000.0) / (u10 ** 2)
        # Hasselmann fetch-limited empirical relations (capped at fully developed Pierson-Moskowitz)
        hs_fetch = 0.0016 * (u10 ** 2 / GRAVITY) * math.sqrt(x_dimless)
        hs_fully = 0.22 * (u10 ** 2 / GRAVITY)
        hs = min(hs_fetch, hs_fully)

        tp_fetch = 0.286 * (u10 / GRAVITY) * (x_dimless ** (1.0 / 3.0))
        tp_fully = 0.877 * (2.0 * math.pi * u10 / GRAVITY)
        tp = max(1.8, min(tp_fetch, tp_fully))
        return cls(hs=hs, tp=tp, seed=seed)

    @property
    def peak_wavelength(self) -> float:
        return GRAVITY * (self.tp ** 2) / (2.0 * math.pi)

    @property
    def rms_slope(self) -> float:
        if self.hs <= 1e-6:
            return 0.0
        return float(np.sqrt(0.5 * np.sum((self.wavenumbers * self.amplitudes) ** 2)))

    def sample(self, x: float, t: float, depth: float = 0.0) -> tuple[float, float, float, float]:
        """Sample surface elevation, slope, and wave orbital velocities at (x, t).

        Parameters
        ----------
        x : float
            Longitudinal coordinate along boat track (m).
        t : float
            Time (s).
        depth : float
            Submergence depth below mean surface (m, >= 0) for orbital attenuation.

        Returns
        -------
        eta : float
            Free-surface elevation (m, positive up).
        slope : float
            Surface slope d(eta)/dx (rad).
        u_orb : float
            Longitudinal orbital velocity along +x (m/s).
        w_orb : float
            Vertical orbital velocity along +z (m/s, positive up).
        """
        if self.hs <= 1e-6:
            return 0.0, 0.0, 0.0, 0.0

        dir_sign = math.cos(self.wave_heading_rel)
        # Wave phase: k * dir_sign * x - omega * t + phi
        theta = self.wavenumbers * dir_sign * x - self.omegas * t + self.phases
        cos_t = np.cos(theta)
        sin_t = np.sin(theta)

        eta = float(np.sum(self.amplitudes * cos_t))
        slope = float(np.sum(-self.amplitudes * self.wavenumbers * dir_sign * sin_t))

        atten = np.exp(-self.wavenumbers * max(depth, 0.0))
        u_orb = float(np.sum(self.amplitudes * self.omegas * atten * dir_sign * cos_t))
        w_orb = float(np.sum(self.amplitudes * self.omegas * atten * sin_t))
        return eta, slope, u_orb, w_orb


def from_seastate_day(day: Any, x: float = 0.0, y: float = 0.0) -> tuple[WindProfile, SeaState]:
    """Optional bridge adapter from a ``seatrials.seastate.Day`` instance."""
    u, v = day.wind_at(x, y)
    tws = math.hypot(u, v)
    cond = getattr(day, "conditions", None)
    hs = float(getattr(cond, "wave_height", 0.0)) if cond is not None else 0.0
    tp = float(getattr(cond, "wave_period", 5.0)) if cond is not None else 5.0
    return WindProfile(tws_10m=max(tws, 0.5)), SeaState(hs=hs, tp=max(tp, 2.0))
