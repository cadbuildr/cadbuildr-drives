"""Shafts, keys and collars.

* :class:`KeyedShaft` -- lathe-turned shaft with 45-degree end chamfers,
  DIN 6885-1 form A (round-ended) keyseats and DIN 471 retaining-ring
  grooves at given positions. ``Shaft`` interface on ``axis`` (hubs slide /
  clock on it), ``ShaftEnd`` on both ends, ``Keyseat`` on each keyseat
  floor, ``PlaneFace`` on each groove's flank (where the ring bears).
* :class:`ParallelKey` -- DIN 6885-1 form A key with edge chamfers.
* :class:`ClampCollar` -- clamp collar, one-piece (slit, one tangential
  ISO 4762 screw) or two-piece (two halves, two screws), with chamfers.
  Set-screw collars are stdlib's ``ShaftCollar(kind="set-screw")``.
"""

from __future__ import annotations

import math
from typing import List, Literal, Sequence, Tuple

from cadbuildr.foundation import Part, anchor_plane, make_anchor
from cadbuildr.foundation.interfaces import Bore, PlaneFace, ScrewHole, Shaft, ShaftEnd
from cadbuildr.foundation.library import Num, OneOf, part

from ._geom import add_lathe, arc_points, extrude_polys
from ._hub import BLACK, STEEL, BomMixin
from .errors import BoreError, DrivesError
from .interfaces import KeyFace, Keyseat
from .tables import (
    CLAMP_COLLARS,
    DIN471_GROOVES,
    SOCKET_HEADS,
    din6885_for,
    lookup,
    tap_drill,
    thread_minor,
)

__all__ = ["KeyedShaft", "ParallelKey", "ClampCollar", "slot_outline"]


def slot_outline(
    length: float, width: float, seg: int = 16
) -> List[Tuple[float, float]]:
    """Round-ended slot centred on the origin, long along x."""
    r = width / 2
    a = length / 2 - r
    if a < 0:
        raise DrivesError(f"slot length {length:g} shorter than its width {width:g}")
    pts = arc_points((a, 0.0), r, -math.pi / 2, math.pi / 2, seg)
    pts += arc_points((-a, 0.0), r, math.pi / 2, 3 * math.pi / 2, seg)
    return pts


def _parse_positions(spec: str, what: str) -> List[float]:
    if not spec or not str(spec).strip():
        return []
    try:
        return [float(x) for x in str(spec).replace(";", ",").split(",") if x.strip()]
    except ValueError:
        raise DrivesError(
            f"{what}: expected comma-separated numbers, got {spec!r}"
        ) from None


@part(
    category="Shafts & collars",
    name="Keyed shaft",
    standard="DIN 6885-1 keyseats, DIN 471 ring grooves",
    description="Turned shaft with end chamfers, DIN 6885 form A keyseats and DIN 471 retaining-ring grooves at the positions you give; Shaft / ShaftEnd / Keyseat interfaces.",
    configurations={
        "20 x 120, two keyseats, two grooves": dict(
            diameter=20, length=120, keyseats="20,100", grooves="40,80"
        ),
        "12 x 80, one keyseat": dict(diameter=12, length=80, keyseats="15", grooves=""),
        "10 x 60 plain with grooves": dict(
            diameter=10, length=60, keyseats="", grooves="10,50"
        ),
    },
)
class KeyedShaft(BomMixin, Part):
    """Keyed shaft along +Z from z = 0.

    Sources: DIN 6885-1 (key b x h and shaft keyseat depth t1 by diameter),
    DIN 471 groove diameter d2 and width m.
    Estimated: end chamfer 0.1 d (at most 1.5 mm); keyseat length default
    1.5 d (rounded to the DIN 6885 length series is left to the caller).

    Args:
        diameter: shaft diameter.
        length: shaft length.
        keyseats: keyseat centre positions along the shaft (mm, comma separated).
        keyseat_length: keyseat length (0 = 1.5 x diameter).
        grooves: DIN 471 ring-groove positions (groove centre, comma separated).
        chamfer: end chamfer (0 = automatic).
    """

    def __init__(
        self,
        diameter: Num(min=6, max=58, step=0.5) = 20,
        length: Num(min=10, max=2000, step=1) = 120,
        keyseats: str = "20,100",
        keyseat_length: Num(min=0, max=500, step=1) = 0,
        grooves: str = "40,80",
        chamfer: Num(min=0, max=5, step=0.1) = 0,
    ):
        d, L = float(diameter), float(length)
        r = d / 2
        c = float(chamfer) or min(1.5, 0.1 * d)
        ks = _parse_positions(keyseats, "KeyedShaft keyseats")
        gs = _parse_positions(grooves, "KeyedShaft grooves")
        groove = None
        if gs:
            key = str(int(d)) if float(int(d)) == d else str(d)
            groove = lookup(DIN471_GROOVES, key, "DIN 471 groove size (shaft diameter)")
        # lathe profile: (0,0) -> chamfer -> grooves -> chamfer -> (0, L)
        prof = [(0.0, 0.0), (r - c, 0.0), (r, c)]
        for z in sorted(gs):
            m = groove["m"]
            if not (c + m < z < L - c - m):
                raise DrivesError(
                    f"KeyedShaft: groove at {z:g} mm is off the shaft / on a chamfer"
                )
            r2 = groove["d2"] / 2
            prof += [(r, z - m / 2), (r2, z - m / 2), (r2, z + m / 2), (r, z + m / 2)]
        prof += [(r, L - c), (r - c, L), (0.0, L)]
        add_lathe(self, prof)
        self.add_anchor(make_anchor("end_a", (0.0, 0.0, 0.0), z_down=True))
        self.add_anchor(make_anchor("end_b", (0.0, 0.0, L)))
        self.add_anchor(make_anchor("axis", (0.0, 0.0, 0.0)))
        self.add_interface(Shaft(d=d), "axis")
        self.add_interface(ShaftEnd(d=d), "end_a")
        self.add_interface(ShaftEnd(d=d), "end_b")
        self.keyseats = []
        if ks:
            k = din6885_for(d)
            lk = float(keyseat_length) or round(1.5 * d)
            lk = max(lk, k["b"] * 1.5)
            for i, zc in enumerate(ks):
                if zc - lk / 2 < 0 or zc + lk / 2 > L:
                    raise DrivesError(
                        f"KeyedShaft: keyseat at {zc:g} (length {lk:g}) runs off the shaft"
                    )
                floor = r - k["t1"]
                seat = self.add_anchor(
                    make_anchor(
                        f"keyseat_{i}",
                        (floor, 0.0, zc),
                        z_axis=(1.0, 0.0, 0.0),
                        x_axis=(0.0, 0.0, 1.0),
                    )
                )
                extrude_polys(
                    self,
                    [slot_outline(lk, k["b"])],
                    0.0,
                    k["t1"] + 0.5,
                    cut=True,
                    plane=anchor_plane(seat),
                )
                self.add_interface(Keyseat(b=k["b"], length=lk), f"keyseat_{i}")
                self.keyseats.append({"z": zc, "length": lk, **k})
        if groove:
            for i, z in enumerate(sorted(gs)):
                m = groove["m"]
                for side, zz, down in (("a", z - m / 2, False), ("b", z + m / 2, True)):
                    self.add_anchor(
                        make_anchor(f"groove_{i}_{side}", (0.0, 0.0, zz), z_down=down)
                    )
                    self.add_interface(
                        PlaneFace(name="ring_groove"), f"groove_{i}_{side}"
                    )
        # the keyseat cut also covers air above the shaft: correction
        corr = 0.0
        for k in self.keyseats:
            corr += self._keyseat_air(r, k["t1"], k["b"], k["length"])
        self.volume_correction = corr
        self.diameter, self.length, self.chamfer = d, L, c
        self.grooves = [{"z": z, **groove} for z in sorted(gs)] if groove else []
        self.standard = "DIN 6885-1 / DIN 471"
        self.material = "steel"
        self.paint(STEEL)

    @staticmethod
    def _keyseat_air(r: float, t1: float, b: float, lk: float, n: int = 400) -> float:
        """Volume of the keyseat cut prism (floor at r - t1, height t1 + 0.5)
        lying outside the shaft cylinder (numeric, across the width)."""
        floor, top = r - t1, r + 0.5
        # cross-section in (y, x): x in [floor, top], |y| <= b/2, outside x^2 + y^2 <= r^2
        area_full = 0.0
        hw = b / 2
        for i in range(n):
            y = -hw + (i + 0.5) * b / n
            xc = math.sqrt(max(0.0, r * r - y * y))
            inside = max(0.0, min(top, xc) - floor)
            area_full += ((top - floor) - inside) * b / n
        # slot plan area / (length x width) ratio for the rounded ends
        plan = (lk - b) * b + math.pi * hw * hw
        return area_full * plan / b

    def bom_designation(self) -> str:
        return f"shaft {self.diameter:g} x {self.length:g}"


@part(
    category="Shafts & collars",
    name="Parallel key",
    standard="DIN 6885-1 form A",
    description="Round-ended parallel key sized for a shaft diameter (b x h from DIN 6885), with edge chamfers; KeyFace mates into a KeyedShaft keyseat.",
    configurations={
        "for 20 mm shaft, 30 long": dict(shaft_diameter=20, length=30),
        "for 12 mm shaft, 18 long": dict(shaft_diameter=12, length=18),
    },
)
class ParallelKey(BomMixin, Part):
    """DIN 6885-1 form A parallel key along +X, underside on z = 0.

    Sources: DIN 6885-1 b x h by shaft diameter. Estimated: edge chamfer
    s = 0.25 mm (DIN 6885 s min 0.16 .. 0.4 by size), as a top-edge bevel.

    Args:
        shaft_diameter: shaft the key is for (selects b x h).
        length: key length.
    """

    def __init__(
        self,
        shaft_diameter: Num(min=6.5, max=58, step=0.5) = 20,
        length: Num(min=6, max=400, step=1) = 30,
    ):
        k = din6885_for(float(shaft_diameter))
        b, h, L = k["b"], k["h"], float(length)
        s = 0.25
        extrude_polys(self, [slot_outline(L, b)], 0.0, h - s)
        extrude_polys(self, [slot_outline(L - 2 * s, b - 2 * s)], h - s, h)
        self.add_anchor(
            make_anchor(
                "bottom",
                (0.0, 0.0, 0.0),
                z_axis=(0.0, 0.0, -1.0),
                x_axis=(1.0, 0.0, 0.0),
            )
        )
        self.add_anchor(make_anchor("top", (0.0, 0.0, h)))
        self.add_interface(KeyFace(b=b, length=L), "bottom")
        self.b, self.h, self.length = b, h, L
        self.standard = "DIN 6885-1 A"
        self.material = "steel"
        self.paint(BLACK)

    def bom_designation(self) -> str:
        return f"DIN 6885 A {self.b:g} x {self.h:g} x {self.length:g}"


@part(
    category="Shafts & collars",
    name="Clamp shaft collar",
    standard="clamp collar (ISO 4762 screws)",
    description="One-piece (slit, one clamp screw) or two-piece (two halves, two screws) clamp collar with chamfers and counterbored ISO 4762 screw seats.",
    configurations={
        "10 mm one-piece": dict(bore="10", pieces="one-piece"),
        "20 mm two-piece": dict(bore="20", pieces="two-piece"),
        "8 mm one-piece": dict(bore="8", pieces="one-piece"),
    },
)
class ClampCollar(BomMixin, Part):
    """Clamp collar along +Z from z = 0. A two-piece collar is modelled as
    its two halves in one part (0.5 mm split gap on the YZ plane).

    Sources: ISO 4762 head dimensions for the counterbores; tap drill /
    minor diameter ISO 261 / ISO 68-1 (cosmetic threads).
    Estimated: OD / width / screw size per bore (typical Ruland MCL / MSPC
    rows), slit width 0.5 mm, 0.4 mm edge chamfers.

    Args:
        bore: shaft diameter.
        pieces: one-piece or two-piece.
    """

    def __init__(
        self,
        bore: OneOf[CLAMP_COLLARS] = "10",
        pieces: Literal["one-piece", "two-piece"] = "one-piece",
    ):
        t = lookup(CLAMP_COLLARS, str(bore), "collar bore")
        if pieces not in ("one-piece", "two-piece"):
            raise DrivesError(
                f"ClampCollar: pieces {pieces!r} not in one-piece / two-piece"
            )
        d, D, w, m = float(bore), t["D"], t["w"], int(t["screw"])
        R, r = D / 2, d / 2
        c = 0.4
        add_lathe(
            self, [(r, 0.0), (R - c, 0.0), (R, c), (R, w - c), (R - c, w), (r, w)]
        )
        dk, k = SOCKET_HEADS[m]
        # screw axis tangential (along Y) at x = xs, mid width
        xs = (r + R) / 2
        if xs - (dk / 2 + 0.2) <= r:
            raise BoreError(
                f"ClampCollar: M{m} counterbore breaks into the {d:g} mm bore"
            )
        gap = 0.5
        screws = [1.0] if pieces == "one-piece" else [1.0, -1.0]
        # slit / split: plane gap along the screw side(s), through the wall
        for sx in screws:
            extrude_polys(
                self,
                [
                    [
                        (sx * (r - 0.2), -gap / 2),
                        (sx * (R + 0.5), -gap / 2),
                        (sx * (R + 0.5), gap / 2),
                        (sx * (r - 0.2), gap / 2),
                    ]
                ],
                0.0,
                w,
                cut=True,
            )
        self.threads = []
        for i, sx in enumerate(screws):
            # clearance + counterbore on +Y side, tapped hole on -Y side
            head = self.add_anchor(
                make_anchor(
                    f"screw_{i}",
                    (sx * xs, R, w / 2),
                    z_axis=(0.0, 1.0, 0.0),
                    x_axis=(0.0, 0.0, 1.0),
                )
            )
            pl = anchor_plane(head)
            cb = R - (
                gap / 2 + 0.6 * k + 1.0
            )  # counterbore depth from the OD tangent plane
            extrude_polys(
                self,
                [],
                0.0,
                -cb,
                cut=True,
                plane=pl,
                circles=[(0.0, 0.0, dk / 2 + 0.2)],
            )
            extrude_polys(
                self,
                [],
                -cb,
                -(R - gap / 2),
                cut=True,
                plane=pl,
                circles=[(0.0, 0.0, m * 0.55)],
            )
            extrude_polys(
                self,
                [],
                -(R + gap / 2),
                -(2 * R),
                cut=True,
                plane=pl,
                circles=[(0.0, 0.0, tap_drill(m) / 2)],
            )
            seat = self.add_anchor(
                make_anchor(
                    f"screw_seat_{i}",
                    (sx * xs, R - cb, w / 2),
                    z_axis=(0.0, 1.0, 0.0),
                    x_axis=(0.0, 0.0, 1.0),
                )
            )
            self.add_interface(
                ScrewHole(size=f"M{m}", depth=round(2 * R - cb, 3)), seat
            )
            self.threads.append(
                {
                    "size": f"M{m}",
                    "major_d": float(m),
                    "minor_d": round(thread_minor(m), 3),
                    "modelled": "tap drill (cosmetic thread)",
                }
            )
        self.add_anchor(make_anchor("bottom", (0.0, 0.0, 0.0), z_down=True))
        self.add_anchor(make_anchor("top", (0.0, 0.0, w)))
        self.add_anchor(make_anchor("axis", (0.0, 0.0, 0.0)))
        self.add_interface(Bore(d=d), "axis")
        self.add_interface(PlaneFace(), "bottom")
        self.add_interface(PlaneFace(), "top")
        self.bore, self.outside_diameter, self.width, self.pieces = d, D, w, pieces
        self.screw = f"M{m}"
        self.standard = "clamp collar"
        self.material = "steel"
        self.paint(BLACK)

    def bom_designation(self) -> str:
        return f"{self.pieces} clamp collar {self.bore:g} mm ({self.screw})"
