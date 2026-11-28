"""Drive calculators: kernel-free formulas for belts, chains and V-belts.

All lengths in mm, angles in degrees unless named ``_rad``.

Sources:

* Open belt pitch length (exact, two pulleys): ``L = 2 C cos(phi) + pi (r1 +
  r2) + 2 phi (r2 - r1)``, ``phi = asin((r2 - r1) / C)`` (any belt-drive
  text, e.g. Shigley's Mechanical Engineering Design, ch. 17).
* Synchronous pitch diameter ``d = z p / pi`` (ISO 5294, ISO 13050).
* Teeth in mesh on the small pulley ``z1 x theta / 360`` with the wrap
  ``theta = 180 - 2 asin((d2 - d1) / 2C)`` (Gates design manuals).
* Roller chain length in pitches ``Lp = 2C/p + (z1 + z2)/2 + (p/C)((z2 -
  z1)/(2 pi))^2`` and its inverse (ISO 10823 / ANSI B29.1 appendix);
  sprocket pitch diameter ``d = p / sin(180/z)`` (ISO 606).
* V-belt datum length ``Ld = 2C + pi (D + d)/2 + (D - d)^2 / (4C)`` and its
  inverse (ISO 155 / DIN 7753-2 drive design).
"""

from __future__ import annotations

import math
from typing import Dict, Optional

from ._geom import Wheel, WrapPath, solve_monotone
from .errors import BeltLengthError, CenterDistanceError
from .tables import chain as chain_size
from .tables import sync_profile, vbelt_section

__all__ = [
    "belt_length",
    "center_distance_for_belt",
    "chain_center_distance",
    "chain_length_pitches",
    "drive_report",
    "sprocket_pitch_diameter",
    "sprocket_tip_diameter",
    "sync_pitch_diameter",
    "sync_outside_diameter",
    "teeth_in_mesh",
    "vbelt_center_distance",
    "vbelt_datum_length",
    "wrap_angle",
]


# -- synchronous ------------------------------------------------------------ #


def sync_pitch_diameter(profile: str, teeth: int) -> float:
    """Pitch diameter ``z p / pi`` of a synchronous pulley."""
    return int(teeth) * sync_profile(profile).pitch / math.pi


def sync_outside_diameter(profile: str, teeth: int) -> float:
    """Outside diameter = pitch diameter - 2 x PLD."""
    return sync_pitch_diameter(profile, teeth) - 2 * sync_profile(profile).pld


def belt_length(d1: float, d2: float, center_distance: float) -> float:
    """Exact pitch length of an open belt on two pitch diameters."""
    r1, r2 = sorted((d1 / 2, d2 / 2))
    c = float(center_distance)
    if c <= r2 - r1 or c <= 0:
        raise CenterDistanceError(
            f"centre distance {c:g} mm is too short for diameters {d1:g} / {d2:g}"
        )
    phi = math.asin((r2 - r1) / c)
    return 2 * c * math.cos(phi) + math.pi * (r1 + r2) + 2 * phi * (r2 - r1)


def center_distance_for_belt(length: float, d1: float, d2: float) -> float:
    """Centre distance (exact, bisection) for an open belt of pitch
    ``length`` on pitch diameters ``d1`` / ``d2``. Raises
    :class:`BeltLengthError` when the belt is too short to wrap both."""
    lo = abs(d2 - d1) / 2 + 1e-6
    hi = length / 2
    if belt_length(d1, d2, hi) < length or belt_length(d1, d2, lo) > length:
        raise BeltLengthError(
            f"a {length:g} mm belt cannot wrap {d1:.2f} / {d2:.2f} mm pulleys "
            f"(minimum length {belt_length(d1, d2, lo):.1f} mm): use a longer belt"
        )
    return solve_monotone(
        lambda c: belt_length(d1, d2, c) - length, lo, hi, "centre distance"
    )


def wrap_angle(d_small: float, d_large: float, center_distance: float) -> float:
    """Wrap angle (deg) on the small wheel of an open drive."""
    x = (d_large - d_small) / (2 * center_distance)
    if abs(x) >= 1:
        raise CenterDistanceError("centre distance smaller than the radius difference")
    return 180.0 - 2 * math.degrees(math.asin(x))


def teeth_in_mesh(teeth_small: int, wrap_deg: float) -> int:
    """Whole teeth engaged on a pulley of ``teeth_small`` teeth wrapped by
    ``wrap_deg`` degrees (Gates: rating falls off below 6)."""
    return int(math.floor(teeth_small * wrap_deg / 360.0 + 1e-9))


# -- roller chain ------------------------------------------------------------ #


def sprocket_pitch_diameter(pitch: float, teeth: int) -> float:
    """ISO 606: ``d = p / sin(180 deg / z)``."""
    return pitch / math.sin(math.pi / int(teeth))


def sprocket_tip_diameter(pitch: float, teeth: int, roller_d: float) -> float:
    """ISO 606 tip diameter, mean of da max = d + 1.25 p - d1 and da min =
    d + p (1 - 1.6 / z) - d1."""
    d = sprocket_pitch_diameter(pitch, teeth)
    da_max = d + 1.25 * pitch - roller_d
    da_min = d + pitch * (1 - 1.6 / int(teeth)) - roller_d
    return (da_max + da_min) / 2


def chain_length_pitches(
    z1: int, z2: int, center_distance: float, pitch: float
) -> float:
    """Chain length in pitches (not rounded) for a centre distance."""
    c = float(center_distance)
    k = (int(z2) - int(z1)) / (2 * math.pi)
    return 2 * c / pitch + (int(z1) + int(z2)) / 2 + pitch / c * k * k


def chain_center_distance(links: float, z1: int, z2: int, pitch: float) -> float:
    """Centre distance for a chain of ``links`` pitches (ISO 10823 inverse)."""
    a = links - (int(z1) + int(z2)) / 2
    k = (int(z2) - int(z1)) / (2 * math.pi)
    disc = a * a - 8 * k * k
    if a <= 0 or disc < 0:
        raise BeltLengthError(
            f"a chain of {links:g} pitches cannot wrap {z1}T and {z2}T sprockets"
        )
    return pitch / 4 * (a + math.sqrt(disc))


# -- V-belts ----------------------------------------------------------------- #


def vbelt_datum_length(d: float, D: float, center_distance: float) -> float:
    """Datum length of an open V-belt drive (ISO 155 approximation)."""
    c = float(center_distance)
    return 2 * c + math.pi * (D + d) / 2 + (D - d) ** 2 / (4 * c)


def vbelt_center_distance(datum_length: float, d: float, D: float) -> float:
    """Centre distance for a datum length (inverse of :func:`vbelt_datum_length`)."""
    b = datum_length / 4 - math.pi * (D + d) / 8
    disc = b * b - (D - d) ** 2 / 8
    if b <= 0 or disc < 0:
        raise BeltLengthError(
            f"a {datum_length:g} mm V-belt cannot wrap {d:g} / {D:g} mm sheaves"
        )
    return b + math.sqrt(disc)


# -- reports ----------------------------------------------------------------- #


def drive_report(
    z_driver: float,
    z_driven: float,
    *,
    speed_rpm: float = 1000.0,
    torque_nm: float = 1.0,
    efficiency: float = 0.98,
    pitch_d_driver: Optional[float] = None,
) -> Dict[str, float]:
    """Speed / torque through a two-wheel drive: ``ratio`` = driven /
    driver size (teeth or diameter), output speed and torque, power, and
    belt / chain speed when the driver pitch diameter is known."""
    ratio = float(z_driven) / float(z_driver)
    out = {
        "ratio": ratio,
        "input_rpm": float(speed_rpm),
        "output_rpm": float(speed_rpm) / ratio,
        "input_torque_nm": float(torque_nm),
        "output_torque_nm": float(torque_nm) * ratio * efficiency,
        "efficiency": efficiency,
        "power_w": float(torque_nm) * float(speed_rpm) * 2 * math.pi / 60.0,
    }
    if pitch_d_driver:
        out["linear_speed_m_s"] = math.pi * pitch_d_driver / 1000.0 * speed_rpm / 60.0
        out["effective_pull_n"] = 2000.0 * torque_nm / pitch_d_driver
    return out


def sync_path(profile: str, wheels) -> WrapPath:
    """A :class:`WrapPath` from ``(x, y, teeth_or_none, side, r_if_smooth)``."""
    prof = sync_profile(profile)
    ws = []
    for i, (x, y, teeth, side, r) in enumerate(wheels):
        rr = teeth * prof.pitch / (2 * math.pi) if teeth else r
        ws.append(Wheel(x, y, rr, side, teeth, name=f"w{i}"))
    return WrapPath(ws)


def chain_info(name: str) -> Dict[str, float]:
    c = chain_size(name)
    return {"pitch": c.p, "roller_d": c.d1, "inner_width": c.b1, "pin_d": c.d2}


def vbelt_groove_angle(section: str, datum_d: float) -> float:
    """ISO 4183 groove angle: 34 deg up to the section's limit, else 38."""
    return 34.0 if datum_d <= vbelt_section(section).d_34 else 38.0
