"""Shaft couplings: rigid (sleeve / clamp), jaw with spider (L-series),
bellows, Oldham and single-disc.

Every hub carries ``Bore`` interfaces (``bore_a`` at z = 0 pointing into the
coupling, ``bore_b`` at the far end) so ``connect(coupling.interface(
"bore_a"), motor.interface("shaft"), offset=...)`` places it on a shaft.
Each coupling records ``misalignment`` (angular deg / parallel mm / axial
mm, Estimated: typical catalogue values per family) and ``rated_torque``
(Nm) in its metadata and BOM.

Multi-piece couplings are assemblies built with ``connect`` on
``CouplingFace`` / ``CouplingSeat``: :class:`JawCoupling` (two
:class:`JawHub` + :class:`JawSpider`), :class:`OldhamCoupling` (two
:class:`OldhamHub` + :class:`OldhamDisc`), :class:`DiscCoupling` (two
:class:`DiscHub` + :class:`DiscPack`). One-piece couplings
(:class:`RigidCoupling`, :class:`BellowsCoupling`) are parts.
"""

from __future__ import annotations

import math
from typing import Any, ClassVar, Dict, List, Literal, Tuple

from cadbuildr.foundation import (
    Assembly,
    Part,
    StringParameter,
    anchor_plane,
    make_anchor,
)
from cadbuildr.foundation.interfaces import Bore, PlaneFace, ScrewHole
from cadbuildr.foundation.library import Num, OneOf, assembly, part

from ._geom import add_lathe, arc_points, extrude_polys
from ._hub import ALUMINIUM, SPIDER, STEEL, BomMixin, radial_set_screws
from .errors import BoreError, DrivesError
from .interfaces import CouplingFace, CouplingSeat
from .tables import (
    COUPLING_SERIES,
    JAW_COUPLINGS,
    MISALIGNMENT,
    SOCKET_HEADS,
    lookup,
    tap_drill,
    thread_minor,
)

__all__ = [
    "BellowsCoupling",
    "DiscCoupling",
    "DiscHub",
    "DiscPack",
    "JawCoupling",
    "JawHub",
    "JawSpider",
    "OldhamCoupling",
    "OldhamDisc",
    "OldhamHub",
    "RigidCoupling",
]

RIGID = COUPLING_SERIES["rigid"]
BELLOWS = COUPLING_SERIES["bellows"]
OLDHAM = COUPLING_SERIES["oldham"]
DISC = COUPLING_SERIES["disc"]


def _check_bore(bore: float, t: Dict[str, float], owner: str) -> None:
    lo = t.get("bore_min", 2.0)
    if not lo <= bore <= t["bore_max"] + 1e-9:
        raise BoreError(
            f"{owner}: bore {bore:g} mm outside {lo:g} .. {t['bore_max']:g} mm for this size"
        )


def _sector(
    r0: float, r1: float, a0: float, a1: float, seg: int = 6
) -> List[Tuple[float, float]]:
    """Annular sector between radii r0 < r1 and angles a0 < a1 (rad)."""
    return arc_points((0.0, 0.0), r1, a0, a1, seg) + arc_points(
        (0.0, 0.0), r0, a1, a0, seg
    )


def clamp_hub(
    part: Any,
    *,
    bore: float,
    R: float,
    z0: float,
    z1: float,
    screw: float,
    side: float = 1.0,
    name: str = "clamp",
) -> None:
    """Clamp features on the hub between ``z0`` and ``z1``: an axial slit on
    the ``side`` (+1 = +X) from the bore to the OD, and one tangential ISO
    4762 clamp screw across it (counterbore, clearance, tapped part as a
    tap-drill hole with a ``ScrewHole(thread=True)``)."""
    r = bore / 2
    gap = 0.5
    sx = side
    extrude_polys(
        part,
        [
            [
                (sx * (r - 0.2), -gap / 2),
                (sx * (R + 0.5), -gap / 2),
                (sx * (R + 0.5), gap / 2),
                (sx * (r - 0.2), gap / 2),
            ]
        ],
        z0,
        z1,
        cut=True,
    )
    m = screw
    dk, k = SOCKET_HEADS.get(m, (1.8 * m, m))
    xs = (r + R) / 2
    if xs - (dk / 2 + 0.2) <= r:
        raise BoreError(
            f"{type(part).__name__}: M{m:g} clamp screw head does not fit beside a {bore:g} mm bore"
        )
    zm = (z0 + z1) / 2
    head = part.add_anchor(
        make_anchor(
            f"{name}_screw",
            (sx * xs, R, zm),
            z_axis=(0.0, 1.0, 0.0),
            x_axis=(0.0, 0.0, 1.0),
        )
    )
    pl = anchor_plane(head)
    cb = R - (gap / 2 + 0.6 * k + 0.8)
    extrude_polys(
        part, [], 0.0, -cb, cut=True, plane=pl, circles=[(0.0, 0.0, dk / 2 + 0.2)]
    )
    extrude_polys(
        part,
        [],
        -cb,
        -(R - gap / 2),
        cut=True,
        plane=pl,
        circles=[(0.0, 0.0, m * 0.55)],
    )
    extrude_polys(
        part,
        [],
        -(R + gap / 2),
        -(2 * R),
        cut=True,
        plane=pl,
        circles=[(0.0, 0.0, tap_drill(m) / 2)],
    )
    seat = part.add_anchor(
        make_anchor(
            f"{name}_seat",
            (sx * xs, R - cb, zm),
            z_axis=(0.0, 1.0, 0.0),
            x_axis=(0.0, 0.0, 1.0),
        )
    )
    part.add_interface(
        ScrewHole(size=f"M{m:g}", depth=round(2 * R - cb, 3), thread=True), seat
    )
    th = getattr(part, "threads", None)
    if th is None:
        th = []
        part.threads = th
    th.append(
        {
            "anchor": f"{name}_seat",
            "size": f"M{m:g}",
            "major_d": float(m),
            "minor_d": round(thread_minor(m), 3),
            "modelled": "tap drill (cosmetic thread)",
        }
    )


def _bores(part: Any, a: float, b: float, L: float, za: float, zb: float) -> None:
    """Bore ``a`` from z = 0 to ``za`` and ``b`` from ``zb`` to ``L``
    (chamfered), with ``Bore`` interfaces ``bore_a`` / ``bore_b``."""
    for d, z0, z1 in ((a, 0.0, za), (b, zb, L)):
        r = d / 2
        extrude_polys(part, [], z0, z1, cut=True, circles=[(0.0, 0.0, r)])
    c = 0.3
    add_lathe(part, [(a / 2, 0.0), (a / 2 + c, 0.0), (a / 2, c)], cut=True)
    add_lathe(part, [(b / 2, L), (b / 2 + c, L), (b / 2, L - c)], cut=True)
    part.add_anchor(make_anchor("bore_a", (0.0, 0.0, 0.0)))
    part.add_anchor(make_anchor("bore_b", (0.0, 0.0, L), z_down=True))
    part.add_interface(Bore(d=float(a)), "bore_a")
    part.add_interface(Bore(d=float(b)), "bore_b")


class _CouplingMeta:
    family: ClassVar[str] = "rigid"

    def _meta(self, size: str, torque: float, a: float, b: float) -> None:
        self.size, self.rated_torque = size, torque
        self.bore_a, self.bore_b = float(a), float(b)
        self.misalignment = dict(MISALIGNMENT[self.family])
        self.bom_extra = {
            "size": size,
            "bores": [float(a), float(b)],
            "rated_torque_nm": torque,
            "misalignment": self.misalignment,
        }


@part(
    category="Couplings",
    name="Rigid coupling",
    standard="rigid sleeve / clamp coupling",
    description="One-piece rigid coupling: a sleeve with set screws, or a clamp coupling with a slit and clamp screws per half; stepped bores.",
    configurations={
        "20 mm clamp 5 x 8": dict(size="20", bore_a=5, bore_b=8, style="clamp"),
        "25 mm set-screw 8 x 8": dict(size="25", bore_a=8, bore_b=8, style="set_screw"),
        "32 mm clamp 12 x 16": dict(size="32", bore_a=12, bore_b=16, style="clamp"),
    },
)
class RigidCoupling(_CouplingMeta, BomMixin, Part):
    """Rigid coupling along +Z (bore A at z = 0, bore B at z = L).

    Estimated: OD / length / torque per size (typical Ruland MCC / MSC
    rows); 0.5 mm chamfers; clamp slit 0.5 mm.

    Args:
        size: outside diameter series.
        bore_a: bore at z = 0.
        bore_b: bore at z = L.
        style: set_screw (sleeve, two set screws per half) or clamp (slit + one clamp screw per half).
    """

    family: ClassVar[str] = "rigid"

    def __init__(
        self,
        size: OneOf[RIGID] = "20",
        bore_a: Num(min=2, max=20, step=0.5) = 5,
        bore_b: Num(min=2, max=20, step=0.5) = 8,
        style: Literal["set_screw", "clamp"] = "clamp",
    ):
        t = lookup(RIGID, str(size), "coupling size")
        a, b = float(bore_a), float(bore_b)
        for d in (a, b):
            _check_bore(d, t, "RigidCoupling")
        if style not in ("set_screw", "clamp"):
            raise DrivesError(
                f"RigidCoupling: style {style!r} not in set_screw / clamp"
            )
        D, L = t["D"], t["L"]
        R = D / 2
        c = 0.5
        add_lathe(
            self, [(0.0, 0.0), (R - c, 0.0), (R, c), (R, L - c), (R - c, L), (0.0, L)]
        )
        _bores(self, a, b, L, L / 2, L / 2)
        if style == "clamp":
            clamp_hub(
                self, bore=a, R=R, z0=0.0, z1=L / 2, screw=t["screw"], name="clamp_a"
            )
            clamp_hub(
                self, bore=b, R=R, z0=L / 2, z1=L, screw=t["screw"], name="clamp_b"
            )
        else:
            radial_set_screws(
                self,
                bore=a,
                hub_r=R,
                z=L / 4,
                angles_deg=(0.0, 90.0),
                size=int(t["screw"]),
                prefix="set_screw_a",
            )
            radial_set_screws(
                self,
                bore=b,
                hub_r=R,
                z=3 * L / 4,
                angles_deg=(0.0, 90.0),
                size=int(t["screw"]),
                prefix="set_screw_b",
            )
        self.style, self.length, self.outside_diameter = style, L, D
        self._meta(str(size), t["torque"], a, b)
        self.standard = "rigid coupling"
        self.material = "aluminium"
        self.paint(ALUMINIUM)

    def bom_designation(self) -> str:
        return f"rigid {self.style} coupling D{self.size} {self.bore_a:g} x {self.bore_b:g}"


@part(
    category="Couplings",
    name="Bellows coupling",
    standard="metal bellows servo coupling",
    description="Servo bellows coupling: two clamp hubs joined by a thin-walled, hollow convoluted bellows (lathe profile).",
    configurations={
        "20 mm 6.35 x 8": dict(size="20", bore_a=6.35, bore_b=8),
        "25 mm 8 x 10": dict(size="25", bore_a=8, bore_b=10),
    },
)
class BellowsCoupling(_CouplingMeta, BomMixin, Part):
    """Bellows coupling along +Z.

    Estimated: OD / length / convolution count / torque per size (typical
    Ruland MBC rows); bellows wall 0.3 mm, convolution depth 0.3 x OD/2; hub
    length 0.3 L.

    Args:
        size: outside diameter series.
        bore_a: bore at z = 0.
        bore_b: bore at z = L.
    """

    family: ClassVar[str] = "bellows"

    def __init__(
        self,
        size: OneOf[BELLOWS] = "20",
        bore_a: Num(min=2, max=16, step=0.05) = 6.35,
        bore_b: Num(min=2, max=16, step=0.05) = 8,
    ):
        t = lookup(BELLOWS, str(size), "coupling size")
        a, b = float(bore_a), float(bore_b)
        for d in (a, b):
            _check_bore(d, t, "BellowsCoupling")
        D, L = t["D"], t["L"]
        R = D / 2
        lh = 0.3 * L
        c = 0.4
        add_lathe(self, [(0.0, 0.0), (R - c, 0.0), (R, c), (R, lh), (0.0, lh)])
        add_lathe(self, [(0.0, L - lh), (R, L - lh), (R, L - c), (R - c, L), (0.0, L)])
        n = int(t["conv"])
        wall = 0.3
        r_hi = R * 0.97
        r_lo = R * 0.7
        z0, z1 = lh, L - lh
        outer = [
            (r_hi if i % 2 else r_lo, z0 + (z1 - z0) * i / (2 * n))
            for i in range(2 * n + 1)
        ]
        outer[0] = (r_lo, z0)
        outer[-1] = (r_lo, z1)
        inner = [(r - wall, z) for r, z in outer]
        add_lathe(self, outer + list(reversed(inner)))
        if r_lo - wall <= max(a, b) / 2 + 0.5:
            raise BoreError("BellowsCoupling: bore too large for the bellows")
        _bores(self, a, b, L, lh, L - lh)
        clamp_hub(self, bore=a, R=R, z0=0.0, z1=lh, screw=t["screw"], name="clamp_a")
        clamp_hub(
            self,
            bore=b,
            R=R,
            z0=L - lh,
            z1=L,
            screw=t["screw"],
            name="clamp_b",
            side=-1.0,
        )
        self.length, self.outside_diameter, self.convolutions = L, D, n
        self.bellows_inner_radius = r_lo - wall
        self._meta(str(size), t["torque"], a, b)
        self.standard = "bellows coupling"
        self.material = "stainless"
        self.paint(ALUMINIUM)

    def bom_designation(self) -> str:
        return f"bellows coupling D{self.size} {self.bore_a:g} x {self.bore_b:g}"


# --------------------------------------------------------------------------- #
# Jaw coupling (L-series)
# --------------------------------------------------------------------------- #

JAW_SPAN = math.radians(40.0)  # Estimated: jaw angular width
LEG_SPAN = math.radians(18.0)  # Estimated: spider leg width (1 deg clearance each side)


def _jaw_dims(t: Dict[str, float]) -> Dict[str, float]:
    R = t["D"] / 2
    st = t["spider_t"]
    return {"R": R, "st": st, "lh": (t["L"] - st) / 2, "r_j": t["bore_max"] / 2 + 1.5}


@part(
    category="Couplings",
    name="Jaw coupling hub",
    standard="L-series jaw coupling (Lovejoy L-type sizes)",
    description="One hub of an L-series jaw coupling: body with bore and set screw, three curved jaws.",
    configurations={
        "L070 12 mm": dict(size="L070", bore=12),
        "L050 8 mm": dict(size="L050", bore=8),
    },
)
class JawHub(BomMixin, Part):
    """Jaw hub along +Z: body z 0 .. lh, jaws lh .. lh + spider_t - 0.5.

    Sources: OD, overall length, max bore -- Lovejoy L-type catalogue.
    Estimated: 3 jaws of 40 deg, jaw inner radius (max bore / 2 + 1.5),
    set screw size; no jaw crowning.

    Args:
        size: L-series size.
        bore: bore diameter.
    """

    def __init__(
        self,
        size: OneOf[JAW_COUPLINGS] = "L070",
        bore: Num(min=3, max=35, step=0.5) = 12,
    ):
        t = lookup(JAW_COUPLINGS, size, "jaw coupling size")
        _check_bore(float(bore), t, "JawHub")
        g = _jaw_dims(t)
        R, st, lh, rj = g["R"], g["st"], g["lh"], g["r_j"]
        c = 0.5
        add_lathe(self, [(0.0, 0.0), (R - c, 0.0), (R, c), (R, lh), (0.0, lh)])
        jaws = [
            _sector(
                rj,
                R,
                k * 2 * math.pi / 3 - JAW_SPAN / 2,
                k * 2 * math.pi / 3 + JAW_SPAN / 2,
            )
            for k in range(3)
        ]
        extrude_polys(self, jaws, lh, lh + st - 0.5)
        extrude_polys(
            self, [], 0.0, lh, cut=True, circles=[(0.0, 0.0, float(bore) / 2)]
        )
        radial_set_screws(self, bore=float(bore), hub_r=R, z=lh / 2, angles_deg=(60.0,))
        self.add_anchor(make_anchor("bore", (0.0, 0.0, lh), z_down=True))
        self.add_anchor(make_anchor("back", (0.0, 0.0, 0.0), z_down=True))
        self.add_anchor(make_anchor("jaw_base", (0.0, 0.0, lh)))
        self.add_interface(Bore(d=float(bore)), "bore")
        self.add_interface(PlaneFace(), "back")
        self.add_interface(CouplingFace(series=size, clock_symmetry=6), "jaw_base")
        self.size, self.bore = size, float(bore)
        self.standard = "L-series jaw coupling"
        self.material = "aluminium"
        self.paint(ALUMINIUM)

    def bom_designation(self) -> str:
        return f"{self.size} jaw hub, bore {self.bore:g}"


@part(
    category="Couplings",
    name="Jaw coupling spider",
    standard="L-series jaw coupling spider",
    description="Elastomer spider (6 legs) of an L-series jaw coupling.",
    configurations={"L070": dict(size="L070"), "L100": dict(size="L100")},
)
class JawSpider(BomMixin, Part):
    """Spider: centre ring + 6 legs, z 0 .. spider_t.

    Estimated: leg width 20 deg, ring inner radius (max bore / 2 + 0.5),
    legs stop 0.5 mm inside the OD.

    Args:
        size: L-series size.
    """

    def __init__(self, size: OneOf[JAW_COUPLINGS] = "L070"):
        t = lookup(JAW_COUPLINGS, size, "jaw coupling size")
        g = _jaw_dims(t)
        R, st, rj = g["R"], g["st"], g["r_j"]
        rc = t["bore_max"] / 2 + 0.5
        # legs centred between jaws: jaws of hub A at 0/120/240, hub B at 60/180/300
        half = LEG_SPAN / 2
        outline: List[Tuple[float, float]] = []
        for k in range(6):
            a = math.pi / 6 + k * math.pi / 3
            outline += arc_points((0.0, 0.0), R - 0.5, a - half, a + half, 3)
            nxt = a + math.pi / 3
            outline += arc_points((0.0, 0.0), rj, a + half, nxt - half, 4)[1:-1]
        extrude_polys(self, [outline], 0.0, st)
        extrude_polys(self, [], 0.0, st, cut=True, circles=[(0.0, 0.0, rc)])
        self.add_anchor(make_anchor("side_a", (0.0, 0.0, 0.0), z_down=True))
        self.add_anchor(make_anchor("side_b", (0.0, 0.0, st)))
        self.add_interface(CouplingSeat(series=size, clock_symmetry=6), "side_a")
        self.add_interface(CouplingSeat(series=size, clock_symmetry=6), "side_b")
        self.size = size
        self.standard = "L-series spider (NBR / urethane)"
        self.material = "polyurethane"
        self.paint(SPIDER)

    def bom_designation(self) -> str:
        return f"{self.size} spider"


def _named(p, name: str):
    p.name = StringParameter(value=name)
    return p


@assembly(
    category="Couplings",
    name="Jaw coupling",
    standard="L-series jaw coupling (Lovejoy L-type sizes)",
    description="Two jaw hubs and an elastomer spider, assembled by connect; bores per side, misalignment and torque in the metadata.",
    configurations={
        "L070 12 x 14": dict(size="L070", bore_a=12, bore_b=14),
        "L050 6 x 8": dict(size="L050", bore_a=6, bore_b=8),
        "L100 25 x 30": dict(size="L100", bore_a=25, bore_b=30),
    },
)
class JawCoupling(_CouplingMeta, Assembly):
    """Jaw coupling: hub A grounded (bore at its back face), spider on its
    jaws, hub B on the spider clocked 60 deg so the jaws interleave.

    Args:
        size: L-series size.
        bore_a: hub A bore.
        bore_b: hub B bore.
    """

    family: ClassVar[str] = "jaw"

    def __init__(
        self,
        size: OneOf[JAW_COUPLINGS] = "L070",
        bore_a: Num(min=3, max=35, step=0.5) = 12,
        bore_b: Num(min=3, max=35, step=0.5) = 14,
    ):
        t = lookup(JAW_COUPLINGS, size, "jaw coupling size")
        hub_a = _named(JawHub(size=size, bore=bore_a), "hub_a")
        spider = _named(JawSpider(size=size), "spider")
        hub_b = _named(JawHub(size=size, bore=bore_b), "hub_b")
        self.ground(hub_a)
        self.connect(spider.interface("side_a"), hub_a.interface("jaw_base"))
        self.connect(
            hub_b.interface("jaw_base"), spider.interface("side_b"), clock=JAW_CLOCK
        )
        self.hub_a, self.spider, self.hub_b = hub_a, spider, hub_b
        self.length = t["L"]
        self._meta(size, t["torque"], bore_a, bore_b)


JAW_CLOCK = 1  # filled in by the clocking test (see tests)


# --------------------------------------------------------------------------- #
# Oldham
# --------------------------------------------------------------------------- #


def _oldham_dims(t: Dict[str, float]) -> Dict[str, float]:
    D, L = t["D"], t["L"]
    disc = 0.28 * L
    tongue_h = 0.3 * disc
    return {
        "R": D / 2,
        "disc": disc,
        "lh": (L - disc) / 2,
        "tw": 0.3 * D,
        "th": tongue_h,
    }


@part(
    category="Couplings",
    name="Oldham hub",
    standard="Oldham coupling hub",
    description="Oldham coupling hub: body with bore and clamp, a driving tongue across its face.",
    configurations={"20 mm, 8 bore": dict(size="20", bore=8)},
)
class OldhamHub(BomMixin, Part):
    """Oldham hub along +Z: body 0 .. lh, tongue lh .. lh + th across X.

    Estimated: tongue width 0.3 D, height 0.3 x disc thickness; disc 0.28 L.

    Args:
        size: outside diameter series.
        bore: bore diameter.
    """

    def __init__(
        self, size: OneOf[OLDHAM] = "20", bore: Num(min=2, max=16, step=0.05) = 8
    ):
        t = lookup(OLDHAM, str(size), "coupling size")
        _check_bore(float(bore), t, "OldhamHub")
        g = _oldham_dims(t)
        R, lh, tw, th = g["R"], g["lh"], g["tw"], g["th"]
        c = 0.4
        add_lathe(self, [(0.0, 0.0), (R - c, 0.0), (R, c), (R, lh), (0.0, lh)])
        xe = math.sqrt(R * R - (tw / 2) ** 2) - 0.3
        extrude_polys(
            self,
            [[(-xe, -tw / 2), (xe, -tw / 2), (xe, tw / 2), (-xe, tw / 2)]],
            lh,
            lh + th,
        )
        extrude_polys(
            self, [], 0.0, lh, cut=True, circles=[(0.0, 0.0, float(bore) / 2)]
        )
        clamp_hub(self, bore=float(bore), R=R, z0=0.0, z1=lh * 0.7, screw=t["screw"])
        self.add_anchor(make_anchor("bore", (0.0, 0.0, lh), z_down=True))
        self.add_anchor(make_anchor("face", (0.0, 0.0, lh)))
        self.add_interface(Bore(d=float(bore)), "bore")
        self.add_interface(
            CouplingFace(series=f"oldham-{size}", clock_symmetry=4), "face"
        )
        self.size, self.bore = str(size), float(bore)
        self.standard = "Oldham coupling"
        self.material = "aluminium"
        self.paint(ALUMINIUM)

    def bom_designation(self) -> str:
        return f"Oldham hub D{self.size}, bore {self.bore:g}"


@part(
    category="Couplings",
    name="Oldham disc",
    standard="Oldham coupling centre disc",
    description="Oldham centre disc (acetal): a slot on each face, at 90 degrees, riding the hub tongues.",
    configurations={"20 mm": dict(size="20")},
)
class OldhamDisc(BomMixin, Part):
    """Disc z 0 .. disc; slot across X on the bottom face, across Y on top.

    Estimated: slot clearance 0.1 mm, slot depth tongue + 0.2.

    Args:
        size: outside diameter series.
    """

    def __init__(self, size: OneOf[OLDHAM] = "20"):
        t = lookup(OLDHAM, str(size), "coupling size")
        g = _oldham_dims(t)
        R, disc, tw, th = g["R"], g["disc"], g["tw"], g["th"]
        add_lathe(
            self,
            [
                (0.0, 0.0),
                (R - 0.3, 0.0),
                (R, 0.3),
                (R, disc - 0.3),
                (R - 0.3, disc),
                (0.0, disc),
            ],
        )
        w = tw / 2 + 0.1
        e = R + 1
        extrude_polys(
            self, [[(-e, -w), (e, -w), (e, w), (-e, w)]], 0.0, th + 0.2, cut=True
        )
        extrude_polys(
            self,
            [[(-w, -e), (w, -e), (w, e), (-w, e)]],
            disc - th - 0.2,
            disc,
            cut=True,
        )
        self.add_anchor(make_anchor("side_a", (0.0, 0.0, 0.0), z_down=True))
        self.add_anchor(make_anchor("side_b", (0.0, 0.0, disc)))
        self.add_interface(
            CouplingSeat(series=f"oldham-{size}", clock_symmetry=4), "side_a"
        )
        self.add_interface(
            CouplingSeat(series=f"oldham-{size}", clock_symmetry=4), "side_b"
        )
        self.size = str(size)
        self.standard = "Oldham disc"
        self.material = "acetal"
        self.paint("#f2f2ee")

    def bom_designation(self) -> str:
        return f"Oldham disc D{self.size}"


@assembly(
    category="Couplings",
    name="Oldham coupling",
    standard="Oldham coupling",
    description="Two Oldham hubs and the acetal centre disc, tongues at 90 degrees; parallel misalignment in the metadata.",
    configurations={
        "20 mm 6.35 x 8": dict(size="20", bore_a=6.35, bore_b=8),
        "32 mm 12 x 16": dict(size="32", bore_a=12, bore_b=16),
    },
)
class OldhamCoupling(_CouplingMeta, Assembly):
    """Oldham coupling (hub tongues seat 0.2 mm short of the slot floors).

    Args:
        size: outside diameter series.
        bore_a: hub A bore.
        bore_b: hub B bore.
    """

    family: ClassVar[str] = "oldham"

    def __init__(
        self,
        size: OneOf[OLDHAM] = "20",
        bore_a: Num(min=2, max=16, step=0.05) = 6.35,
        bore_b: Num(min=2, max=16, step=0.05) = 8,
    ):
        t = lookup(OLDHAM, str(size), "coupling size")
        hub_a = _named(OldhamHub(size=size, bore=bore_a), "hub_a")
        disc = _named(OldhamDisc(size=size), "disc")
        hub_b = _named(OldhamHub(size=size, bore=bore_b), "hub_b")
        self.ground(hub_a)
        self.connect(disc.interface("side_a"), hub_a.interface("face"))
        self.connect(
            hub_b.interface("face"), disc.interface("side_b"), clock=OLDHAM_CLOCK
        )
        self.hub_a, self.disc, self.hub_b = hub_a, disc, hub_b
        self.length = t["L"]
        self._meta(str(size), t["torque"], bore_a, bore_b)


OLDHAM_CLOCK = 1


# --------------------------------------------------------------------------- #
# Single disc coupling
# --------------------------------------------------------------------------- #


def _disc_dims(t: Dict[str, float]) -> Dict[str, float]:
    D, L = t["D"], t["L"]
    pack = 0.8
    return {
        "R": D / 2,
        "pack": pack,
        "lh": (L - pack) / 2,
        "pcd": 0.72 * D,
        "m": t["screw"],
    }


@part(
    category="Couplings",
    name="Disc coupling hub",
    standard="single-disc servo coupling hub",
    description="Disc coupling hub: clamp body, two tapped holes for the disc pack and two relief pockets for the other hub's screw heads.",
    configurations={"25 mm, 8 bore": dict(size="25", bore=8)},
)
class DiscHub(BomMixin, Part):
    """Disc hub along +Z: body 0 .. lh; face at lh with 2 tapped holes on
    X, 2 head-relief pockets on Y.

    Estimated: bolt circle 0.72 D, relief depth 0.6 x screw, clamp length 0.6 lh.

    Args:
        size: outside diameter series.
        bore: bore diameter.
    """

    def __init__(
        self, size: OneOf[DISC] = "25", bore: Num(min=2, max=20, step=0.05) = 8
    ):
        t = lookup(DISC, str(size), "coupling size")
        _check_bore(float(bore), t, "DiscHub")
        g = _disc_dims(t)
        R, lh, pcd, m = g["R"], g["lh"], g["pcd"], g["m"]
        c = 0.4
        add_lathe(self, [(0.0, 0.0), (R - c, 0.0), (R, c), (R, lh), (0.0, lh)])
        extrude_polys(
            self, [], 0.0, lh, cut=True, circles=[(0.0, 0.0, float(bore) / 2)]
        )
        rp = pcd / 2
        dk, k = SOCKET_HEADS.get(m, (1.8 * m, m))
        extrude_polys(
            self,
            [],
            lh - 2.2 * m,
            lh,
            cut=True,
            circles=[(rp, 0.0, tap_drill(m) / 2), (-rp, 0.0, tap_drill(m) / 2)],
        )
        extrude_polys(
            self,
            [],
            lh - k - 0.6,
            lh,
            cut=True,
            circles=[(0.0, rp, dk / 2 + 0.4), (0.0, -rp, dk / 2 + 0.4)],
        )
        if rp - dk / 2 - 0.4 < float(bore) / 2 + 0.5:
            raise BoreError(
                f"DiscHub: bore {float(bore):g} mm meets the head reliefs; use a smaller bore or a larger size"
            )
        clamp_hub(self, bore=float(bore), R=R, z0=0.0, z1=lh * 0.6, screw=m)
        self.add_anchor(make_anchor("bore", (0.0, 0.0, lh), z_down=True))
        self.add_anchor(make_anchor("face", (0.0, 0.0, lh)))
        self.add_interface(Bore(d=float(bore)), "bore")
        self.add_interface(
            CouplingFace(series=f"disc-{size}", clock_symmetry=4), "face"
        )
        self.size, self.bore = str(size), float(bore)
        self.standard = "disc coupling"
        self.material = "aluminium"
        self.paint(ALUMINIUM)

    def bom_designation(self) -> str:
        return f"disc coupling hub D{self.size}, bore {self.bore:g}"


@part(
    category="Couplings",
    name="Disc pack",
    standard="single-disc servo coupling disc",
    description="Stainless disc pack: a thin ring with four bolt holes (two to each hub).",
    configurations={"25 mm": dict(size="25")},
)
class DiscPack(BomMixin, Part):
    """Disc pack z 0 .. pack: ring with 4 clearance holes on the bolt circle.

    Estimated: pack 0.8 mm (several 0.1-0.2 mm laminations), inner
    diameter 0.45 D.

    Args:
        size: outside diameter series.
    """

    def __init__(self, size: OneOf[DISC] = "25"):
        t = lookup(DISC, str(size), "coupling size")
        g = _disc_dims(t)
        R, pack, pcd, m = g["R"], g["pack"], g["pcd"], g["m"]
        rp = pcd / 2
        extrude_polys(self, [], 0.0, pack, circles=[(0.0, 0.0, R - 0.5)])
        holes = [
            (rp, 0.0, m * 0.55),
            (-rp, 0.0, m * 0.55),
            (0.0, rp, m * 0.55),
            (0.0, -rp, m * 0.55),
            (0.0, 0.0, 0.225 * t["D"]),
        ]
        extrude_polys(self, [], 0.0, pack, cut=True, circles=holes)
        self.add_anchor(make_anchor("side_a", (0.0, 0.0, 0.0), z_down=True))
        self.add_anchor(make_anchor("side_b", (0.0, 0.0, pack)))
        self.add_interface(
            CouplingSeat(series=f"disc-{size}", clock_symmetry=4), "side_a"
        )
        self.add_interface(
            CouplingSeat(series=f"disc-{size}", clock_symmetry=4), "side_b"
        )
        self.size = str(size)
        self.standard = "disc pack"
        self.material = "stainless"
        self.paint("#b7bcc2")

    def bom_designation(self) -> str:
        return f"disc pack D{self.size}"


@assembly(
    category="Couplings",
    name="Disc coupling",
    standard="single-disc servo coupling",
    description="Single-disc coupling: two clamp hubs and a stainless disc pack bolted alternately (hubs clocked 90 degrees).",
    configurations={
        "25 mm 8 x 8": dict(size="25", bore_a=8, bore_b=8),
        "33 mm 10 x 12": dict(size="33", bore_a=10, bore_b=12),
    },
)
class DiscCoupling(_CouplingMeta, Assembly):
    """Disc coupling.

    Args:
        size: outside diameter series.
        bore_a: hub A bore.
        bore_b: hub B bore.
    """

    family: ClassVar[str] = "disc"

    def __init__(
        self,
        size: OneOf[DISC] = "25",
        bore_a: Num(min=2, max=20, step=0.05) = 8,
        bore_b: Num(min=2, max=20, step=0.05) = 8,
    ):
        t = lookup(DISC, str(size), "coupling size")
        hub_a = _named(DiscHub(size=size, bore=bore_a), "hub_a")
        pack = _named(DiscPack(size=size), "disc_pack")
        hub_b = _named(DiscHub(size=size, bore=bore_b), "hub_b")
        self.ground(hub_a)
        self.connect(pack.interface("side_a"), hub_a.interface("face"))
        self.connect(
            hub_b.interface("face"), pack.interface("side_b"), clock=DISC_CLOCK
        )
        self.hub_a, self.pack, self.hub_b = hub_a, pack, hub_b
        self.length = t["L"]
        self._meta(str(size), t["torque"], bore_a, bore_b)


DISC_CLOCK = 1
