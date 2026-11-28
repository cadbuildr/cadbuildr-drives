"""Hub features shared by pulleys, sprockets, sheaves, couplings, collars:
bores with chamfers, DIN 6885 hub keyways, radial set screws (cosmetic ISO
threads: tap-drill hole + ``ScrewHole(thread=True)`` with the major / minor
diameters recorded), and the common BOM contract."""

from __future__ import annotations

import math
from typing import Any, Dict, Iterable, List, Optional

from cadbuildr.foundation import anchor_plane, make_anchor
from cadbuildr.foundation.interfaces import ScrewHole

from ._geom import add_lathe, extrude_polys, nominal_volume
from .errors import BoreError
from .tables import COARSE_PITCH, din6885_for, tap_drill, thread_minor

__all__ = [
    "BORE_TYPES",
    "DENSITY",
    "BomMixin",
    "cut_bore",
    "radial_set_screws",
    "set_screw_size",
]

BORE_TYPES = ("set_screw", "keyed", "keyed+set_screw", "pilot")

# kg / mm^3
DENSITY: Dict[str, float] = {
    "steel": 7.85e-6,
    "aluminium": 2.70e-6,
    "cast iron": 7.20e-6,
    "brass": 8.50e-6,
    "polyurethane": 1.20e-6,  # Estimated: TPU / PU belts and spiders
    "rubber": 1.25e-6,  # Estimated: neoprene belts with glass cords
    "stainless": 7.90e-6,
    "acetal": 1.41e-6,
}

STEEL = "#9ea4ab"
ALUMINIUM = "#c7ccd1"
BLACK = "#2b2d30"
BELT = "#1c1d1f"
SPIDER = "#d9a400"


def set_screw_size(bore: float) -> int:
    """Set-screw thread for a hub bore. Estimated: typical vendor practice
    (M3 up to 6.35, M4 to 10, M5 to 16, M6 to 25, M8 above)."""
    for lim, size in ((6.35, 3), (10, 4), (16, 5), (25, 6)):
        if bore <= lim + 1e-9:
            return size
    return 8


def check_bore_type(bore_type: str, owner: str) -> None:
    if bore_type not in BORE_TYPES:
        raise BoreError(
            f"{owner}: unknown bore_type {bore_type!r} (choose from {', '.join(BORE_TYPES)})"
        )


def cut_bore(
    part: Any,
    bore: float,
    z0: float,
    z1: float,
    *,
    keyed: bool,
    outer_r: float,
    owner: str,
    chamfer: Optional[float] = None,
) -> Dict[str, float]:
    """Bore ``bore`` from ``z0`` to ``z1`` with 45-degree edge chamfers and,
    when ``keyed``, a DIN 6885-1 hub keyway on +X (width b, depth t2 over
    the bore). ``outer_r`` is the smallest material radius round the bore
    (raises :class:`BoreError` when the wall would be < 1 mm). Returns the
    key data (empty when not keyed)."""
    r = bore / 2.0
    key: Dict[str, float] = {}
    top = r + (din6885_for(bore)["t2"] if keyed else 0.0)
    if top > outer_r - 1.0:
        raise BoreError(
            f"{owner}: bore {bore:g} mm{' + keyway' if keyed else ''} leaves less than "
            f"1 mm of wall (material radius {outer_r:.2f} mm): pick a smaller bore"
        )
    extrude_polys(part, [], z0, z1, cut=True, circles=[(0.0, 0.0, r)])
    c = chamfer if chamfer is not None else min(0.5, 0.08 * bore + 0.1)
    for za, sgn in ((z0, 1.0), (z1, -1.0)):
        # chamfer ring: triangle (r, za) - (r + c, za) - (r, za + sgn c)
        add_lathe(part, [(r, za), (r + c, za), (r, za + sgn * c)], cut=True)
    if keyed:
        key = din6885_for(bore)
        b, t2 = key["b"], key["t2"]
        x0 = math.sqrt(r * r - (b / 2) ** 2)
        extrude_polys(
            part,
            [[(x0, -b / 2), (r + t2, -b / 2), (r + t2, b / 2), (x0, b / 2)]],
            z0,
            z1,
            cut=True,
        )
        # the keyway rectangle starts on the bore chord: the circular segment
        # beyond the chord was already removed by the bore.
        seg = r * r * math.acos(x0 / r) - x0 * math.sqrt(r * r - x0 * x0)
        part.volume_correction = getattr(part, "volume_correction", 0.0) + seg * (
            z1 - z0
        )
        # the chamfer rings also overlap the keyway mouth (b x c x c / 2 each)
        part.volume_correction += b * c * c
        key = dict(key, bore=bore)
    return key


def radial_set_screws(
    part: Any,
    *,
    bore: float,
    hub_r: float,
    z: float,
    angles_deg: Iterable[float],
    size: Optional[int] = None,
    prefix: str = "set_screw",
) -> List[str]:
    """Radial tapped holes through a hub at height ``z``: tap-drill holes from
    the hub surface to the bore, an anchor ``<prefix>_<i>`` (+Z out of the
    hub) and a ``ScrewHole(size, depth, thread=True)`` on each. Cosmetic
    thread: the modelled hole is the ISO tap drill; major / minor diameters
    are recorded in ``part.threads``."""
    d = size or set_screw_size(bore)
    names = []
    depth = hub_r - bore / 2.0
    if depth < 1.5 * d * 0.5:
        raise BoreError(
            f"{type(part).__name__}: hub wall {depth:.2f} mm too thin for M{d} set screws"
        )
    threads = getattr(part, "threads", None)
    if threads is None:
        threads = []
        part.threads = threads
    for i, a in enumerate(angles_deg):
        ar = math.radians(a)
        dx, dy = math.cos(ar), math.sin(ar)
        name = f"{prefix}_{i}"
        seat = part.add_anchor(
            make_anchor(
                name,
                (dx * hub_r, dy * hub_r, z),
                z_axis=(dx, dy, 0.0),
                x_axis=(0.0, 0.0, 1.0),
            )
        )
        extrude_polys(
            part,
            [],
            0.0,
            -(depth + 0.2),
            cut=True,
            plane=anchor_plane(seat),
            circles=[(0.0, 0.0, tap_drill(d) / 2)],
        )
        part.add_interface(
            ScrewHole(size=f"M{d}", depth=round(depth, 3), thread=True), name
        )
        threads.append(
            {
                "anchor": name,
                "size": f"M{d}",
                "pitch": COARSE_PITCH.get(float(d)),
                "major_d": float(d),
                "minor_d": round(thread_minor(d), 3),
                "modelled": "tap drill (cosmetic thread)",
            }
        )
        names.append(name)
    return names


class BomMixin:
    """Common BOM contract: ``__bom__()`` -> procurement, designation,
    standard, material, volume and mass (nominal volume x density)."""

    _bom_material = "steel"
    _bom_procurement = "buy"

    def bom_designation(self) -> str:  # overridden per part
        return type(self).__name__

    def __bom__(self) -> Dict[str, Any]:
        vol = nominal_volume(self)
        mat = getattr(self, "material", self._bom_material)
        return {
            "procurement": self._bom_procurement,
            "designation": self.bom_designation(),
            "standard": getattr(self, "standard", None),
            "material": mat,
            "volume_mm3": round(vol, 3),
            "mass_kg": round(vol * DENSITY.get(mat, DENSITY["steel"]), 6),
            "mass_source": "estimate",
            "extra": dict(getattr(self, "bom_extra", {}) or {}),
        }
