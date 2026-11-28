"""Standard tables: synchronous belt profiles, roller chain, V-belt sections,
DIN 6885 keys, DIN 471 grooves, couplings and collars.

Every row says where it comes from. ``Estimated`` marks a value that is not
in the cited standard / datasheet (typical vendor value, or derived from the
other dimensions); such values are listed per table below.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, Tuple

from .errors import UnknownSizeError

__all__ = [
    "CHAINS",
    "CLAMP_COLLARS",
    "COUPLING_SERIES",
    "DIN471_GROOVES",
    "DIN6885",
    "JAW_COUPLINGS",
    "SYNC_PROFILES",
    "VBELT_SECTIONS",
    "ChainSize",
    "SyncProfile",
    "VBeltSection",
    "chain",
    "din6885_for",
    "lookup",
    "sync_profile",
    "vbelt_section",
]


def lookup(table: Dict, key, what: str):
    """``table[key]`` or :class:`UnknownSizeError` listing the choices."""
    try:
        return table[key]
    except (KeyError, TypeError):
        raise UnknownSizeError(what, key, table) from None


# --------------------------------------------------------------------------- #
# Synchronous (timing) belts
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class SyncProfile:
    """One synchronous belt profile.

    Belt tooth (``tooth_*``, in the belt's frame, depth measured from the
    land): base width ``tooth_width``, height ``tooth_height``, flank
    half-angle ``tooth_angle`` (deg, from the tooth axis), tip radius
    ``tooth_tip_r``, root radius ``tooth_root_r``; ``belt_height`` is the
    overall height (back to tooth tip); ``pld`` the pitch line differential
    (pitch line to land = pulley pitch radius - outside radius).

    Pulley groove (``groove_*``, depth measured from the outside diameter):
    width at the OD ``groove_width``, depth ``groove_depth``, flank half-angle
    ``groove_angle``, bottom radius ``groove_bottom_r``, top (tip) radius
    ``groove_top_r``. A curvilinear profile is a groove whose bottom radius
    is half its width (a round-bottomed groove).
    """

    name: str
    family: str
    pitch: float
    pld: float
    belt_height: float
    tooth_height: float
    tooth_width: float
    tooth_angle: float
    tooth_tip_r: float
    tooth_root_r: float
    groove_width: float
    groove_depth: float
    groove_angle: float
    groove_bottom_r: float
    groove_top_r: float
    widths: Tuple[float, ...]
    min_teeth: int
    standard: str
    estimated: Tuple[str, ...] = field(default_factory=tuple)

    @property
    def flange_height(self) -> float:
        """Radial flange height above the OD. Estimated: belt height + 0.5 mm
        (catalogue flanges clear the belt back by about that much)."""
        return self.belt_height + 0.5

    @property
    def flange_thickness(self) -> float:
        """Estimated: 0.25 x pitch + 0.5, clamped to 1.0 .. 2.5 mm."""
        return min(2.5, max(1.0, 0.25 * self.pitch + 0.5))


def _iso5294(bw: float, hg: float, phi: float) -> float:
    """Groove width at the OD from ISO 5294 Table 2 (bottom width ``bw``,
    depth ``hg``, flank angle ``phi``)."""
    import math

    return bw + 2 * hg * math.tan(math.radians(phi))


SYNC_PROFILES: Dict[str, SyncProfile] = {
    # ---- Trapezoidal, inch pitch: ISO 5296 belts / ISO 5294 pulleys ------- #
    # Belt: ISO 5296-1 tooth table (2beta, s, ht, hs, rr, ra). Pulley:
    # ISO 5294:1989 Table 2 straight-sided grooves (bw, hg, phi, rb max,
    # rt, 2a) -- the groove width at the OD is derived from bw, hg, phi.
    "MXL": SyncProfile(
        "MXL",
        "trapezoidal",
        2.032,
        0.254,
        1.14,
        0.51,
        1.14,
        20.0,
        0.13,
        0.13,
        _iso5294(0.84, 0.69, 20.0),
        0.69,
        20.0,
        0.25,
        0.13,
        (3.2, 4.8, 6.4),
        10,
        "ISO 5296 / ISO 5294 MXL (0.080 in)",
    ),
    "XL": SyncProfile(
        "XL",
        "trapezoidal",
        5.08,
        0.254,
        2.3,
        1.27,
        2.57,
        25.0,
        0.38,
        0.38,
        _iso5294(1.32, 1.65, 25.0),
        1.65,
        25.0,
        0.41,
        0.64,
        (6.4, 7.9, 9.5),
        10,
        "ISO 5296 / ISO 5294 XL (0.200 in)",
    ),
    "L": SyncProfile(
        "L",
        "trapezoidal",
        9.525,
        0.381,
        3.6,
        1.91,
        4.65,
        20.0,
        0.51,
        0.51,
        _iso5294(3.05, 2.67, 20.0),
        2.67,
        20.0,
        1.19,
        1.17,
        (12.7, 19.1, 25.4),
        10,
        "ISO 5296 / ISO 5294 L (0.375 in)",
    ),
    # ---- Trapezoidal, metric: DIN 7721 T-profile ------------------------ #
    # Belt: DIN 7721-1 (s, ht, hs, 2beta 40 deg). Pulley outside diameter
    # from datasheets: T5 2a = 0.85 (RS PRO T5 pilot-bore pulleys,
    # 20T OD 31.00 / PD 31.83), T10 2a = 1.86 (Optibelt T10 20T, PD 63.66,
    # OD 61.8). Estimated: T2.5 2a = 0.6; groove width / depth / 50 deg
    # angle from DIN 7721-2 as commonly tabulated (not verified against
    # the standard text); all tooth and groove radii.
    "T2.5": SyncProfile(
        "T2.5",
        "trapezoidal",
        2.5,
        0.3,
        1.3,
        0.7,
        1.5,
        20.0,
        0.2,
        0.2,
        1.75,
        0.75,
        25.0,
        0.2,
        0.2,
        (4.0, 6.0, 10.0),
        10,
        "DIN 7721 T2.5",
        ("pld", "groove_*", "tooth radii"),
    ),
    "T5": SyncProfile(
        "T5",
        "trapezoidal",
        5.0,
        0.425,
        2.2,
        1.2,
        2.65,
        20.0,
        0.4,
        0.4,
        2.96,
        1.25,
        25.0,
        0.4,
        0.4,
        (6.0, 10.0, 16.0, 25.0),
        10,
        "DIN 7721 T5",
        ("groove_*", "tooth radii"),
    ),
    "T10": SyncProfile(
        "T10",
        "trapezoidal",
        10.0,
        0.93,
        4.5,
        2.5,
        5.3,
        20.0,
        0.6,
        0.6,
        6.02,
        2.6,
        25.0,
        0.6,
        0.8,
        (16.0, 25.0, 32.0, 50.0),
        12,
        "DIN 7721 T10",
        ("groove_*", "tooth radii", "min_teeth"),
    ),
    # ---- Curvilinear: HTD (ISO 13050 profile H) ------------------------- #
    # Belt pitch / PLD / height / tooth height: Gates HTD (5M tooth base
    # width 3.05, height 2.06, belt 3.8, PLD 0.5715 per MISUMI HTD 5M
    # datasheet). Estimated: 3M / 8M tooth widths scaled from 5M; groove
    # width / depth (belt tooth + clearance), root radii.
    "HTD3M": SyncProfile(
        "HTD3M",
        "curvilinear",
        3.0,
        0.381,
        2.4,
        1.17,
        1.83,
        0.0,
        0.915,
        0.25,
        2.27,
        1.29,
        0.0,
        1.135,
        0.3,
        (6.0, 9.0, 15.0),
        10,
        "ISO 13050 H3M (Gates HTD 3M)",
        ("tooth_width", "groove_*", "root radii"),
    ),
    "HTD5M": SyncProfile(
        "HTD5M",
        "curvilinear",
        5.0,
        0.5715,
        3.8,
        2.06,
        3.05,
        0.0,
        1.525,
        0.43,
        3.78,
        2.2,
        0.0,
        1.89,
        0.5,
        (9.0, 15.0, 25.0),
        12,
        "ISO 13050 H5M (Gates HTD 5M)",
        ("groove_*", "root radii"),
    ),
    "HTD8M": SyncProfile(
        "HTD8M",
        "curvilinear",
        8.0,
        0.686,
        5.6,
        3.38,
        4.88,
        0.0,
        2.44,
        0.64,
        6.1,
        3.6,
        0.0,
        3.05,
        0.8,
        (20.0, 30.0, 50.0, 85.0),
        22,
        "ISO 13050 H8M (Gates HTD 8M)",
        ("tooth_width", "groove_*", "root radii"),
    ),
    # ---- Curvilinear: GT2 (Gates PowerGrip GT2) ------------------------- #
    # Pitch, PLD, belt height, tooth height: Gates PowerGrip GT2 2MGT / 3MGT
    # / 5MGT; 2 mm tooth tip radius 0.555 (Gates 2MGT). Estimated: tooth
    # base widths (0.6 x pitch), 3 / 5 mm tip radii scaled from 2 mm, groove
    # widths / depths (tooth + clearance), flank angle 10 deg.
    "GT2-2M": SyncProfile(
        "GT2-2M",
        "curvilinear",
        2.0,
        0.254,
        1.38,
        0.75,
        1.2,
        10.0,
        0.555,
        0.15,
        1.5,
        0.76,
        10.0,
        0.555,
        0.15,
        (6.0, 9.0, 12.0),
        12,
        "Gates PowerGrip GT2 2MGT",
        ("tooth_width", "groove_*", "root radius"),
    ),
    "GT2-3M": SyncProfile(
        "GT2-3M",
        "curvilinear",
        3.0,
        0.381,
        2.41,
        1.14,
        1.8,
        10.0,
        0.83,
        0.25,
        2.31,
        1.17,
        10.0,
        0.83,
        0.25,
        (6.0, 9.0, 15.0),
        16,
        "Gates PowerGrip GT2 3MGT",
        ("tooth_width", "tip radius", "groove_*", "root radius", "min_teeth"),
    ),
    "GT2-5M": SyncProfile(
        "GT2-5M",
        "curvilinear",
        5.0,
        0.5715,
        3.81,
        1.91,
        3.0,
        10.0,
        1.39,
        0.4,
        3.95,
        1.97,
        10.0,
        1.39,
        0.4,
        (9.0, 15.0, 25.0),
        18,
        "Gates PowerGrip GT2 5MGT",
        ("tooth_width", "tip radius", "groove_*", "root radius", "min_teeth"),
    ),
}

SYNC_ALIASES = {
    "GT2": "GT2-2M",
    "GT2-2": "GT2-2M",
    "3M": "HTD3M",
    "5M": "HTD5M",
    "8M": "HTD8M",
}


def sync_profile(name: str) -> SyncProfile:
    """The :class:`SyncProfile` called ``name`` (aliases: GT2, 3M, 5M, 8M)."""
    return lookup(SYNC_PROFILES, SYNC_ALIASES.get(name, name), "belt profile")


# --------------------------------------------------------------------------- #
# Roller chain: ANSI B29.1 (#25..#60) and ISO 606 B series (06B..10B)
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class ChainSize:
    """ISO 606 Table 1 / ANSI B29.1 dimensions (mm): pitch ``p``, roller
    diameter ``d1`` (bushing diameter for the rollerless #25 / #35), inner
    width ``b1``, pin diameter ``d2``, inner plate depth ``h2``, plate
    thickness ``t`` (Estimated for the B series: ISO 606 gives only the
    widths over plates; t = (b2 - b1) / 2)."""

    name: str
    p: float
    d1: float
    b1: float
    d2: float
    h2: float
    t: float
    standard: str
    rollerless: bool = False

    @property
    def tooth_width(self) -> float:
        """ISO 606 sprocket tooth width bf1: 0.93 b1 (p <= 12.7) else 0.95 b1."""
        return (0.93 if self.p <= 12.7 + 1e-9 else 0.95) * self.b1

    @property
    def roller_seat_r(self) -> float:
        """ISO 606 roller seating radius, mean of ri min (0.505 d1) and
        ri max (0.505 d1 + 0.069 d1^(1/3))."""
        return 0.505 * self.d1 + 0.5 * 0.069 * self.d1 ** (1.0 / 3.0)

    @property
    def width(self) -> float:
        """Width over the outer plates (two plate thicknesses each side)."""
        return self.b1 + 4 * self.t


CHAINS: Dict[str, ChainSize] = {
    # ANSI B29.1 (= ISO 606 A series 04C..12A)
    "25": ChainSize(
        "25", 6.35, 3.30, 3.18, 2.31, 6.02, 0.76, "ANSI B29.1 #25 / ISO 04C", True
    ),
    "35": ChainSize(
        "35", 9.525, 5.08, 4.77, 3.58, 9.05, 1.27, "ANSI B29.1 #35 / ISO 06C", True
    ),
    "40": ChainSize(
        "40", 12.7, 7.92, 7.85, 3.96, 12.07, 1.52, "ANSI B29.1 #40 / ISO 08A"
    ),
    "50": ChainSize(
        "50", 15.875, 10.16, 9.40, 5.08, 15.09, 2.03, "ANSI B29.1 #50 / ISO 10A"
    ),
    "60": ChainSize(
        "60", 19.05, 11.91, 12.57, 5.94, 18.08, 2.42, "ANSI B29.1 #60 / ISO 12A"
    ),
    # ISO 606 B series (European)
    "06B": ChainSize("06B", 9.525, 6.35, 5.72, 3.28, 8.26, 1.3, "ISO 606 06B"),
    "08B": ChainSize("08B", 12.7, 8.51, 7.75, 4.45, 11.81, 1.6, "ISO 606 08B"),
    "10B": ChainSize("10B", 15.875, 10.16, 9.65, 5.08, 14.73, 1.7, "ISO 606 10B"),
}


def chain(name: str) -> ChainSize:
    return lookup(CHAINS, str(name).lstrip("#"), "chain number")


# --------------------------------------------------------------------------- #
# V-belts: ISO 4184 classical (A, B, C) and DIN 7753 / ISO 4184 narrow
# (SPZ, SPA); sheave grooves ISO 4183 / DIN 2211 / DIN 2217
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class VBeltSection:
    """Belt top width ``top``, height ``height`` (ISO 4184 / DIN 7753);
    sheave groove: datum width ``wd``, height above datum ``b`` (min),
    depth below datum ``h`` (min), groove pitch ``e``, edge distance ``f``,
    groove angle 34 deg up to ``d_34`` datum diameter, 38 deg above
    (ISO 4183 / DIN 2211)."""

    name: str
    top: float
    height: float
    wd: float
    b: float
    h: float
    e: float
    f: float
    d_34: float
    d_min: float
    standard: str


VBELT_SECTIONS: Dict[str, VBeltSection] = {
    "SPZ": VBeltSection(
        "SPZ",
        9.7,
        8.0,
        8.5,
        2.0,
        9.0,
        12.0,
        8.0,
        80.0,
        63.0,
        "DIN 7753-1 / ISO 4184 SPZ",
    ),
    "SPA": VBeltSection(
        "SPA",
        12.7,
        10.0,
        11.0,
        2.75,
        11.0,
        15.0,
        10.0,
        118.0,
        90.0,
        "DIN 7753-1 / ISO 4184 SPA",
    ),
    "A": VBeltSection(
        "A",
        13.0,
        8.0,
        11.0,
        2.75,
        8.7,
        15.0,
        10.0,
        118.0,
        75.0,
        "ISO 4184 A (DIN 2215 13)",
    ),
    "B": VBeltSection(
        "B",
        17.0,
        11.0,
        14.0,
        3.5,
        10.8,
        19.0,
        12.5,
        190.0,
        125.0,
        "ISO 4184 B (DIN 2215 17)",
    ),
    "C": VBeltSection(
        "C",
        22.0,
        14.0,
        19.0,
        4.8,
        14.3,
        25.5,
        17.0,
        315.0,
        200.0,
        "ISO 4184 C (DIN 2215 22)",
    ),
}


def vbelt_section(name: str) -> VBeltSection:
    return lookup(VBELT_SECTIONS, name, "V-belt section")


# --------------------------------------------------------------------------- #
# Keys and grooves
# --------------------------------------------------------------------------- #

# DIN 6885-1 parallel keys: shaft range (over, up to] -> b, h, t1 (shaft
# keyseat depth), t2 (hub keyway depth over the bore).
DIN6885: Tuple[Tuple[float, float, float, float, float, float], ...] = (
    (6, 8, 2, 2, 1.2, 1.0),
    (8, 10, 3, 3, 1.8, 1.4),
    (10, 12, 4, 4, 2.5, 1.8),
    (12, 17, 5, 5, 3.0, 2.3),
    (17, 22, 6, 6, 3.5, 2.8),
    (22, 30, 8, 7, 4.0, 3.3),
    (30, 38, 10, 8, 5.0, 3.3),
    (38, 44, 12, 8, 5.0, 3.3),
    (44, 50, 14, 9, 5.5, 3.8),
    (50, 58, 16, 10, 6.0, 4.3),
)


def din6885_for(d: float) -> Dict[str, float]:
    """DIN 6885-1 key for a shaft of diameter ``d`` (6 < d <= 58):
    ``{"b", "h", "t1", "t2"}``."""
    from .errors import BoreError

    for lo, hi, b, h, t1, t2 in DIN6885:
        if lo < d <= hi:
            return {"b": float(b), "h": float(h), "t1": t1, "t2": t2}
    raise BoreError(
        f"DIN 6885-1 keys cover shafts over 6 up to 58 mm; {d:g} mm is outside "
        "(use a set screw / clamp hub, or a shaft in range)"
    )


# DIN 471 shaft grooves: d1 -> d2 (groove diameter), m (groove width, H13),
# s (ring thickness). n (edge distance) min = 1.5 x groove depth.
DIN471_GROOVES: Dict[str, Dict[str, float]] = {
    "4": {"d2": 3.8, "m": 0.5, "s": 0.4},
    "5": {"d2": 4.8, "m": 0.7, "s": 0.6},
    "6": {"d2": 5.7, "m": 0.8, "s": 0.7},
    "8": {"d2": 7.6, "m": 0.9, "s": 0.8},
    "10": {"d2": 9.6, "m": 1.1, "s": 1.0},
    "12": {"d2": 11.5, "m": 1.1, "s": 1.0},
    "15": {"d2": 14.3, "m": 1.1, "s": 1.0},
    "16": {"d2": 15.2, "m": 1.1, "s": 1.0},
    "20": {"d2": 19.0, "m": 1.3, "s": 1.2},
    "25": {"d2": 23.9, "m": 1.3, "s": 1.2},
    "30": {"d2": 28.6, "m": 1.6, "s": 1.5},
}


# --------------------------------------------------------------------------- #
# Couplings and collars
# --------------------------------------------------------------------------- #

# Lovejoy L-type jaw couplings: OD, overall length, max bore (catalogue,
# lovejoy-inc.com L-type). Estimated: hub length split, jaw height / spider
# thickness, min bore, torque, misalignment (typical for the series).
JAW_COUPLINGS: Dict[str, Dict[str, float]] = {
    "L050": {
        "D": 27.4,
        "L": 43.7,
        "bore_max": 16.0,
        "bore_min": 4.0,
        "spider_t": 7.0,
        "torque": 3.0,
    },
    "L070": {
        "D": 34.5,
        "L": 50.8,
        "bore_max": 19.0,
        "bore_min": 6.0,
        "spider_t": 9.0,
        "torque": 4.9,
    },
    "L075": {
        "D": 44.5,
        "L": 53.8,
        "bore_max": 22.0,
        "bore_min": 6.0,
        "spider_t": 10.0,
        "torque": 10.2,
    },
    "L090": {
        "D": 53.8,
        "L": 53.8,
        "bore_max": 24.0,
        "bore_min": 8.0,
        "spider_t": 11.0,
        "torque": 16.3,
    },
    "L095": {
        "D": 53.8,
        "L": 63.5,
        "bore_max": 28.0,
        "bore_min": 8.0,
        "spider_t": 11.0,
        "torque": 24.9,
    },
    "L100": {
        "D": 64.5,
        "L": 88.9,
        "bore_max": 35.0,
        "bore_min": 10.0,
        "spider_t": 14.0,
        "torque": 47.6,
    },
}

# Servo-class couplings by outside diameter (Estimated: typical Ruland /
# MISUMI catalogue rows; torque Nm, misalignment angular deg / parallel mm
# / axial mm).
COUPLING_SERIES: Dict[str, Dict[str, Dict[str, float]]] = {
    "rigid": {
        "16": {"D": 16.0, "L": 24.0, "bore_max": 6.35, "screw": 3, "torque": 2.0},
        "20": {"D": 20.0, "L": 30.0, "bore_max": 8.0, "screw": 3, "torque": 4.0},
        "25": {"D": 25.0, "L": 38.0, "bore_max": 12.0, "screw": 4, "torque": 8.0},
        "32": {"D": 32.0, "L": 48.0, "bore_max": 16.0, "screw": 4, "torque": 18.0},
    },
    "bellows": {
        "16": {
            "D": 16.0,
            "L": 26.0,
            "bore_max": 6.35,
            "screw": 2.5,
            "torque": 0.6,
            "conv": 5,
        },
        "20": {
            "D": 20.0,
            "L": 32.0,
            "bore_max": 8.0,
            "screw": 3,
            "torque": 1.2,
            "conv": 6,
        },
        "25": {
            "D": 25.0,
            "L": 38.0,
            "bore_max": 12.0,
            "screw": 4,
            "torque": 2.5,
            "conv": 6,
        },
        "32": {
            "D": 32.0,
            "L": 44.0,
            "bore_max": 15.0,
            "screw": 4,
            "torque": 5.0,
            "conv": 7,
        },
    },
    "oldham": {
        "16": {"D": 16.0, "L": 22.0, "bore_max": 6.35, "screw": 3, "torque": 1.0},
        "20": {"D": 20.0, "L": 26.0, "bore_max": 8.0, "screw": 3, "torque": 2.0},
        "25": {"D": 25.0, "L": 32.0, "bore_max": 12.0, "screw": 4, "torque": 4.0},
        "32": {"D": 32.0, "L": 42.0, "bore_max": 16.0, "screw": 4, "torque": 8.0},
    },
    "disc": {
        "19": {"D": 19.0, "L": 23.0, "bore_max": 6.35, "screw": 2.5, "torque": 1.0},
        "25": {"D": 25.0, "L": 27.0, "bore_max": 10.0, "screw": 3, "torque": 2.0},
        "33": {"D": 33.0, "L": 32.0, "bore_max": 14.0, "screw": 4, "torque": 5.0},
        "41": {"D": 41.0, "L": 38.0, "bore_max": 19.0, "screw": 5, "torque": 10.0},
    },
}

# Allowed misalignment (angular deg, parallel mm, axial mm). Estimated:
# typical catalogue values per coupling family (Ruland, Lovejoy).
MISALIGNMENT: Dict[str, Dict[str, float]] = {
    "rigid": {"angular_deg": 0.0, "parallel_mm": 0.0, "axial_mm": 0.0},
    "jaw": {"angular_deg": 1.0, "parallel_mm": 0.38, "axial_mm": 0.5},
    "bellows": {"angular_deg": 1.5, "parallel_mm": 0.15, "axial_mm": 0.3},
    "oldham": {"angular_deg": 0.5, "parallel_mm": 0.2, "axial_mm": 0.2},
    "disc": {"angular_deg": 1.0, "parallel_mm": 0.05, "axial_mm": 0.15},
}

# Clamp-style shaft collars, bore -> OD, width, clamp screw (ISO 4762).
# Estimated: typical Ruland MCL / MSPC metric rows (not a standard).
CLAMP_COLLARS: Dict[str, Dict[str, float]] = {
    "5": {"D": 16.0, "w": 7.0, "screw": 2},
    "6": {"D": 16.0, "w": 7.0, "screw": 2},
    "8": {"D": 18.0, "w": 9.0, "screw": 2},
    "10": {"D": 24.0, "w": 9.0, "screw": 3},
    "12": {"D": 28.0, "w": 11.0, "screw": 4},
    "15": {"D": 34.0, "w": 11.0, "screw": 4},
    "16": {"D": 34.0, "w": 12.0, "screw": 4},
    "20": {"D": 40.0, "w": 13.0, "screw": 5},
    "25": {"D": 45.0, "w": 14.0, "screw": 5},
    "30": {"D": 54.0, "w": 15.0, "screw": 6},
}

# ISO 4762 socket head: head diameter dk, head height k (for counterbores).
SOCKET_HEADS: Dict[int, Tuple[float, float]] = {
    2: (3.8, 2.0),
    2.5: (4.5, 2.5),
    3: (5.5, 3.0),
    4: (7.0, 4.0),
    5: (8.5, 5.0),
    6: (10.0, 6.0),
    8: (13.0, 8.0),
}

# ISO 261 coarse pitch for the cosmetic threads (major d, pitch).
COARSE_PITCH: Dict[float, float] = {
    2: 0.4,
    2.5: 0.45,
    3: 0.5,
    4: 0.7,
    5: 0.8,
    6: 1.0,
    8: 1.25,
}


def tap_drill(d: float) -> float:
    """ISO tap drill (= nominal minor diameter, d - P)."""
    return d - COARSE_PITCH.get(float(d), 0.15 * d)


def thread_minor(d: float) -> float:
    """ISO 68-1 basic minor diameter of an internal thread, D1 = D - 1.0825 P."""
    return d - 1.0825 * COARSE_PITCH.get(float(d), 0.15 * d)
