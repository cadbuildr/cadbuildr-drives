"""Roller chain drives: ISO 606 / ANSI B29.1 sprockets and chains.

* :class:`Sprocket` -- ISO 606 tooth form: roller seating arc (radius ri,
  seating angle alpha) and tooth flank arcs (radius re) tangent to it, tip
  diameter da, tooth width bf1, side chamfers; hub type A (plate) or B
  (hub one side), bore with set screw and / or DIN 6885 keyway.
* :class:`RollerChain` -- a closed chain of real links on two sprockets at
  the centre distance that closes the chain exactly (rollers at chord =
  pitch round the sprockets); :class:`ChainLoop` on any sprocket path.
  Inner links (inner plates + rollers) and outer links (outer plates + pin
  heads) alternate; an odd pitch count needs an offset (cranked) link and
  is flagged by a ``__checks__`` warning.
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Literal, Optional, Sequence, Tuple

from cadbuildr.foundation import Part, make_anchor
from cadbuildr.foundation.checks import issue
from cadbuildr.foundation.interfaces import Bore, PlaneFace
from cadbuildr.foundation.library import Num, OneOf, part

from ._geom import (
    Wheel,
    WrapPath,
    add_lathe,
    arc_points,
    extrude_polys,
    polygon_area,
    solve_monotone,
)
from ._hub import (
    BLACK,
    STEEL,
    BomMixin,
    check_bore_type,
    cut_bore,
    radial_set_screws,
    set_screw_size,
)
from .calc import (
    chain_center_distance,
    chain_length_pitches,
    sprocket_pitch_diameter,
    sprocket_tip_diameter,
    teeth_in_mesh,
)
from .errors import BeltLengthError, CenterDistanceError, DrivesError
from .interfaces import BeltDatum, PitchPlane
from .tables import CHAINS, ChainSize, chain

__all__ = ["ChainLoop", "RollerChain", "Sprocket", "sprocket_gap_outline"]

BoreType = Literal["set_screw", "keyed", "keyed+set_screw", "pilot"]


def _iso606_form(c: ChainSize, z: int) -> Dict[str, float]:
    """ISO 606 tooth form, mean of the min / max limits."""
    d1 = c.d1
    ri = c.roller_seat_r
    alpha = math.radians(((120 - 90 / z) + (140 - 90 / z)) / 2)
    re = (0.008 * d1 * (z * z + 180) + 0.12 * d1 * (z + 2)) / 2
    return {
        "d": sprocket_pitch_diameter(c.p, z),
        "da": sprocket_tip_diameter(c.p, z, d1),
        "df": sprocket_pitch_diameter(c.p, z) - d1,
        "ri": ri,
        "re": re,
        "alpha": alpha,
    }


def sprocket_gap_outline(
    c: ChainSize, z: int, theta: float, cap: float = 0.6, seg: int = 6
) -> List[Tuple[float, float]]:
    """Closed cutting outline of the tooth gap whose roller seat is centred
    on angle ``theta``: flank arc, seating arc, flank arc, closed ``cap`` mm
    outside the tip circle."""
    f = _iso606_form(c, z)
    R = f["d"] / 2
    ra = f["da"] / 2
    ri, re, alpha = f["ri"], f["re"], f["alpha"]
    P = (R * math.cos(theta), R * math.sin(theta))
    inward = theta + math.pi
    pts: List[Tuple[float, float]] = []
    flanks = []
    for sgn in (-1, 1):
        ue = inward + sgn * alpha / 2
        u = (math.cos(ue), math.sin(ue))
        E = (P[0] + ri * u[0], P[1] + ri * u[1])
        C = (P[0] + (ri + re) * u[0], P[1] + (ri + re) * u[1])
        phi0 = math.atan2(E[1] - C[1], E[0] - C[0])
        # intersect |C + re e(phi)| = ra; pick the solution reached first
        # turning away from the seat (towards the tip)
        cm = math.hypot(*C)
        psi = math.atan2(C[1], C[0])
        k = (ra * ra - cm * cm - re * re) / (2 * re * cm)
        k = max(-1.0, min(1.0, k))
        cands = [psi + math.acos(k), psi - math.acos(k)]
        best = None
        for dirn in (1, -1):
            for cand in cands:
                d = ((cand - phi0) * dirn) % (2 * math.pi)
                if d < math.pi and (best is None or d < best[0]):
                    # check moving that way increases the radius
                    test = phi0 + dirn * 1e-3
                    if math.hypot(
                        C[0] + re * math.cos(test), C[1] + re * math.sin(test)
                    ) > math.hypot(*E):
                        best = (d, dirn)
        if best is None:
            raise DrivesError("sprocket flank does not reach the tip circle")
        d, dirn = best
        flank = arc_points(C, re, phi0, phi0 + dirn * d, seg)  # E -> tip
        flanks.append((E, flank, ue))
    (E1, fl1, u1), (E2, fl2, u2) = flanks
    # outline: tip(flank1) -> E1 -> seat arc -> E2 -> tip(flank2) -> cap
    pts += list(reversed(fl1))
    pts += arc_points(P, ri, u1, u2, seg * 2)[1:-1]
    pts += fl2
    t_a = math.atan2(pts[-1][1], pts[-1][0])
    t_b = math.atan2(pts[0][1], pts[0][0])
    ro = ra + cap
    pts.append((ro * math.cos(t_a), ro * math.sin(t_a)))
    pts.append((ro * math.cos(t_b), ro * math.sin(t_b)))
    clean = []
    for q in pts:
        if not clean or math.dist(clean[-1], q) > 1e-7:
            clean.append(q)
    return clean


@part(
    category="Roller chain",
    name="Sprocket",
    standard="ISO 606 / ANSI B29.1 tooth form",
    description="Roller chain sprocket with the ISO 606 tooth form (seating and flank arcs), side chamfers, plate (type A) or hub (type B), bore with set screw or DIN 6885 keyway.",
    configurations={
        "#25 15T plate 6 mm": dict(
            chain_number="25", teeth=15, hub_type="A", bore=6, bore_type="pilot"
        ),
        "#40 15T hub 15 mm keyed": dict(
            chain_number="40", teeth=15, bore=15, bore_type="keyed+set_screw"
        ),
        "#40 30T hub 20 mm keyed": dict(
            chain_number="40", teeth=30, bore=20, bore_type="keyed+set_screw"
        ),
        "#50 18T hub 25 mm": dict(
            chain_number="50", teeth=18, bore=25, bore_type="keyed"
        ),
        "08B 17T hub 16 mm": dict(
            chain_number="08B", teeth=17, bore=16, bore_type="keyed+set_screw"
        ),
        "06B 12T hub 10 mm": dict(chain_number="06B", teeth=12, bore=10),
    },
)
class Sprocket(BomMixin, Part):
    """Simplex roller chain sprocket.

    Sources: ISO 606:2015 sprocket tooth form -- pitch diameter p / sin(180/z),
    tip diameter (mean of da min / max), roller seating radius ri and angle
    alpha, flank radius re (mean of min / max), tooth width bf1 = 0.93 / 0.95
    b1; DIN 6885-1 keyway.
    Estimated: side chamfer as a straight bevel 0.13 p radial x 0.25 bf1 axial (ISO 606
    gives the radius rx = p, ba = 0.1 .. 0.15 p); hub diameter (ANSI B29.1
    max hub p (cot(180/z) - 1) - 0.76, at least bore + 3 screw) and length.

    Args:
        chain_number: ANSI (#25..#60) or ISO 606 B (06B..10B) chain.
        teeth: number of teeth.
        hub_type: A (plate, no hub) or B (hub on one side).
        hub_length: hub length beyond the plate (type B).
        bore: bore diameter.
        bore_type: set_screw, keyed, keyed+set_screw or pilot.
    """

    def __init__(
        self,
        chain_number: OneOf[CHAINS] = "40",
        teeth: Num(min=8, max=120, step=1, integer=True, unit=None) = 15,
        hub_type: Literal["A", "B"] = "B",
        hub_length: Num(min=3, max=80, step=0.5) = 15,
        bore: Num(min=3, max=100, step=0.5) = 15,
        bore_type: BoreType = "keyed+set_screw",
    ):
        c = chain(chain_number)
        check_bore_type(bore_type, "Sprocket")
        z = int(teeth)
        if z < 8:
            raise DrivesError("Sprocket: ISO 606 tooth form needs at least 8 teeth")
        if hub_type not in ("A", "B"):
            raise DrivesError(f"Sprocket: hub_type {hub_type!r} not in A / B")
        f = _iso606_form(c, z)
        bf = c.tooth_width
        ra = f["da"] / 2
        extrude_polys(self, [], 0.0, bf, circles=[(0.0, 0.0, ra)])
        gaps = [sprocket_gap_outline(c, z, 2 * math.pi * i / z) for i in range(z)]
        extrude_polys(self, gaps, 0.0, bf, cut=True)
        # side chamfers on both faces (ring cuts near the tip)
        ba = 0.13 * c.p
        bz = 0.25 * bf
        for zf, zc in ((0.0, bz), (bf, bf - bz)):
            add_lathe(self, [(ra - ba, zf), (ra + 1.0, zf), (ra + 1.0, zc)], cut=True)
        # volume correction: the gap cuts and chamfer rings also cover air outside ra
        from .sync import area_inside_circle

        out_gap = abs(polygon_area(gaps[0])) - area_inside_circle(gaps[0], ra)
        self.volume_correction = (
            getattr(self, "volume_correction", 0.0) + z * out_gap * bf
        )
        self.volume_correction += 2 * self._ring_outside(ra, ba, bz)
        top = bf
        ss = set_screw_size(float(bore))
        r_h = 0.0
        if hub_type == "B":
            hd_max = c.p * (1 / math.tan(math.pi / z) - 1) - 0.76
            hd = min(hd_max, max(1.6 * float(bore) + 8.0, float(bore) + 3.0 * ss))
            r_h = hd / 2
            hc = min(0.8, 0.08 * float(hub_length))
            add_lathe(
                self,
                [
                    (0.0, bf),
                    (r_h, bf),
                    (r_h, bf + hub_length - hc),
                    (r_h - hc, bf + hub_length),
                    (0.0, bf + hub_length),
                ],
            )
            top = bf + float(hub_length)
        r_root = f["df"] / 2
        keyed = bore_type.startswith("keyed")
        wall = min(r_root, r_h) if r_h else r_root
        self.key = cut_bore(
            self, float(bore), 0.0, top, keyed=keyed, outer_r=wall, owner="Sprocket"
        )
        if bore_type in ("set_screw", "keyed+set_screw"):
            if hub_type != "B":
                raise DrivesError(
                    "Sprocket: set screws need a hub (hub_type='B'); use bore_type 'pilot' or 'keyed'"
                )
            radial_set_screws(
                self,
                bore=float(bore),
                hub_r=r_h,
                z=bf + float(hub_length) / 2,
                angles_deg=(0.0, 90.0),
                size=ss,
            )
        self.add_anchor(make_anchor("bottom", (0.0, 0.0, 0.0), z_down=True))
        self.add_anchor(make_anchor("top", (0.0, 0.0, top)))
        self.add_anchor(make_anchor("axis", (0.0, 0.0, 0.0)))
        self.add_anchor(make_anchor("pitch_plane", (0.0, 0.0, bf / 2)))
        self.add_interface(Bore(d=float(bore)), "axis")
        self.add_interface(PlaneFace(), "bottom")
        self.add_interface(PlaneFace(), "top")
        self.add_interface(PitchPlane(system="chain", profile=c.name), "pitch_plane")
        self.chain_number, self.teeth, self.bore = c.name, z, float(bore)
        self.pitch = c.p
        self.pitch_diameter, self.tip_diameter, self.root_diameter = (
            f["d"],
            f["da"],
            f["df"],
        )
        self.tooth_width, self.height, self.hub_diameter = bf, top, 2 * r_h
        self.form = f
        self.standard = c.standard
        self.material = "steel"
        self.bom_extra = {
            "teeth": z,
            "chain": c.name,
            "bore": float(bore),
            "hub_type": hub_type,
        }
        self.paint(STEEL)

    @staticmethod
    def _ring_outside(ra: float, ba: float, bz: float) -> float:
        """Volume of one chamfer-cut triangle ring that lies outside ra
        (Pappus on the clipped triangle)."""
        # triangle vertices (r, z): (ra - ba, 0), (ra + 1, 0), (ra + 1, bz)
        # part with r > ra: trapezoid between r = ra and r = ra + 1
        h_at = lambda r: bz * (r - (ra - ba)) / (ba + 1.0)  # noqa: E731
        n = 40
        v = 0.0
        for i in range(n):
            r0 = ra + i / n
            r1 = ra + (i + 1) / n
            rm = (r0 + r1) / 2
            v += 2 * math.pi * rm * h_at(rm) * (r1 - r0)
        return v

    def bom_designation(self) -> str:
        return f"#{self.chain_number} {self.teeth}T sprocket, bore {self.bore:g}"

    def __checks__(self):
        out = []
        if self.teeth < 9:
            out.append(
                issue(
                    "warning",
                    "drives.min_teeth",
                    f"{self.teeth}-tooth sprocket: strong chordal action (ISO 606 drives use >= 9, preferably >= 17)",
                    fix="use more teeth",
                )
            )
        return out


class ChainLoop(BomMixin, Part):
    """Closed roller chain on a sprocket path (built by assemblies; the
    library item is :class:`RollerChain`). Rollers sit on the pitch path at
    chord = pitch (``WrapPath.chord_walk``); link ``k`` joins rollers k and
    k + 1: inner links on even k, outer links on odd k. Lies on z = 0 (the
    sprocket mid-plane), origin at the first sprocket centre (``datum``).

    Modelling: the chain is solid where the assembled chain is solid -- pins
    and bushings inside the plates / rollers are merged into them; plates
    are waisted (Estimated: waist 0.86 h); pin heads stand 0.3 d2 proud of
    the outer plates (Estimated)."""

    def __init__(
        self,
        chain_number: str,
        wheels: Sequence[Wheel],
        links: int,
        close_tol: Optional[float] = None,
        s_start: float = 0.0,
    ):
        c = chain(chain_number)
        path = WrapPath(wheels)
        n = int(links)
        s_list = path.chord_walk(c.p, n, s_start)
        gap = (s_list[-1] - s_start) - path.length
        close_tol = c.p * 0.02 if close_tol is None else close_tol
        if abs(gap) > close_tol:
            raise BeltLengthError(
                f"#{c.name} chain of {n} pitches does not close on this path (off by {gap:.3f} mm): "
                f"move a sprocket or use {round(n - gap / c.p)} pitches"
            )
        pts = [path.at(s)[0] for s in s_list[:-1]]
        h2, t, b1 = c.h2, c.t, c.b1
        inner, outer = [], []
        for k in range(n):
            a, b = pts[k], pts[(k + 1) % n]
            if n % 2 == 1 and k == n - 1:
                # offset (cranked) link: inner-width end at roller n-1,
                # outer-width end at roller 0
                inner.append(self._half_plate(b, a, h2))
                outer.append(self._half_plate(a, b, h2))
                continue
            (inner if k % 2 == 0 else outer).append(self._plate(a, b, h2))
        zi0, zi1 = b1 / 2, b1 / 2 + t
        zo0, zo1 = b1 / 2 + t, b1 / 2 + 2 * t
        extrude_polys(self, inner, zi0, zi1)
        extrude_polys(self, inner, -zi1, -zi0)
        extrude_polys(self, outer, zo0, zo1)
        extrude_polys(self, outer, -zo1, -zo0)
        r1, r2 = c.d1 / 2, c.d2 / 2
        extrude_polys(self, [], -b1 / 2, b1 / 2, circles=[(x, y, r1) for x, y in pts])
        head = 0.3 * c.d2
        extrude_polys(self, [], zo1, zo1 + head, circles=[(x, y, r2) for x, y in pts])
        extrude_polys(self, [], -zo1 - head, -zo1, circles=[(x, y, r2) for x, y in pts])
        datum = self.add_anchor(make_anchor("datum", (0.0, 0.0, 0.0)))
        self.add_interface(BeltDatum(system="chain", profile=c.name), datum)
        self.path, self.chain_number, self.links = path, c.name, n
        self.pitch, self.roller_centres = c.p, pts
        self.length = n * c.p
        self.closure_gap = gap
        self.offset_link = n % 2 == 1
        self.standard = c.standard
        self.material = "steel"
        self.paint(BLACK)

    @staticmethod
    def _plate(a, b, h, seg: int = 8):
        """Waisted link plate round centres ``a`` and ``b``."""
        ang = math.atan2(b[1] - a[1], b[0] - a[0])
        r = h / 2
        L = math.dist(a, b)
        ux, uy = math.cos(ang), math.sin(ang)
        vx, vy = -uy, ux
        w = 0.86 * r
        open_a = math.radians(70)  # end arc half-opening towards the waist
        pts = []
        # end arc at b: from -90+... around the far side
        pts += arc_points(b, r, ang - math.pi + open_a, ang + math.pi - open_a, seg)
        mid = (a[0] + ux * L / 2, a[1] + uy * L / 2)
        pts.append((mid[0] + vx * w, mid[1] + vy * w))
        pts += arc_points(a, r, ang + open_a, ang + 2 * math.pi - open_a, seg)
        pts.append((mid[0] - vx * w, mid[1] - vy * w))
        return pts

    @staticmethod
    def _half_plate(a, b, h, seg: int = 8):
        """The half of a plate round ``b`` (closed through the waist)."""
        ang = math.atan2(b[1] - a[1], b[0] - a[0])
        r = h / 2
        L = math.dist(a, b)
        ux, uy = math.cos(ang), math.sin(ang)
        vx, vy = -uy, ux
        w = 0.86 * r
        open_a = math.radians(70)
        mid = (a[0] + ux * L / 2, a[1] + uy * L / 2)
        pts = arc_points(b, r, ang - math.pi + open_a, ang + math.pi - open_a, seg)
        pts.append((mid[0] + vx * w, mid[1] + vy * w))
        pts.append((mid[0] - vx * w, mid[1] - vy * w))
        return pts

    def bom_designation(self) -> str:
        return f"#{self.chain_number} roller chain, {self.links} pitches"

    def mesh(self) -> List[Dict[str, Any]]:
        out = []
        for j, w in enumerate(self.path.wheels):
            wrap = math.degrees(self.path.wrap_angle(j))
            out.append(
                {
                    "wheel": w.name or j,
                    "wrap_deg": wrap,
                    "teeth_in_mesh": teeth_in_mesh(w.teeth, wrap) if w.teeth else None,
                }
            )
        return out

    def __checks__(self):
        out = []
        if self.offset_link:
            out.append(
                issue(
                    "warning",
                    "drives.odd_pitches",
                    f"#{self.chain_number} chain of {self.links} pitches (odd): needs an offset (cranked) link, "
                    "which weakens the chain (about 70 % capacity)",
                    fix=f"use {self.links + 1} or {self.links - 1} pitches and adjust the centre distance",
                    delta={"links": self.links},
                )
            )
        for m in self.mesh():
            if m["wrap_deg"] < 120 and m["teeth_in_mesh"] is not None:
                out.append(
                    issue(
                        "warning",
                        "drives.wrap",
                        f"chain wrap {m['wrap_deg']:.0f} deg on {m['wheel']} (< 120 deg)",
                        fix="increase the centre distance or reduce the ratio",
                    )
                )
        return out


def chain_drive_geometry(
    chain_number: str, z1: int, z2: int, links: int
) -> Tuple[float, float]:
    """Centre distance at which a chain of ``links`` pitches closes exactly on
    two sprockets (rollers on the pitch circles, chord = pitch), and the
    ISO 10823 formula value for comparison."""
    c = chain(chain_number)
    r1 = sprocket_pitch_diameter(c.p, z1) / 2
    r2 = sprocket_pitch_diameter(c.p, z2) / 2
    c0 = chain_center_distance(links, z1, z2, c.p)

    def wheels(cd):
        return [
            Wheel(0.0, 0.0, r1, 1, z1, "sprocket_1"),
            Wheel(cd, 0.0, r2, 1, z2, "sprocket_2"),
        ]

    def s0_for(path):
        # start on a tooth (roller seat) of sprocket 1: angle k x 360/z1
        th_in = path.arcs[0][0]
        g = 2 * math.pi / z1
        return (math.ceil(th_in / g - 1e-9) * g - th_in) * r1

    def gap(cd):
        p = WrapPath(wheels(cd))
        s0 = s0_for(p)
        s = p.chord_walk(c.p, links, s0)
        return (s[-1] - s0) - p.length

    lo = max(c0 - 2 * c.p, r1 + r2 + c.p)
    hi = c0 + 2 * c.p
    cd = solve_monotone(gap, lo, hi, "chain centre distance", iters=60)
    return cd, c0


@part(
    category="Roller chain",
    name="Roller chain (closed loop)",
    standard="ISO 606 / ANSI B29.1",
    description="Closed roller chain of real links (inner / outer plates, rollers, pin heads) on two sprockets at the centre distance where it closes exactly; odd pitch counts are flagged.",
    configurations={
        "#40 60 pitches on 15T + 30T": dict(
            chain_number="40", teeth_1=15, teeth_2=30, links=60
        ),
        "#25 80 pitches on 12T + 24T": dict(
            chain_number="25", teeth_1=12, teeth_2=24, links=80
        ),
        "08B 70 pitches on 17T + 17T": dict(
            chain_number="08B", teeth_1=17, teeth_2=17, links=70
        ),
        "#40 61 pitches (offset link)": dict(
            chain_number="40", teeth_1=15, teeth_2=30, links=61
        ),
    },
)
class RollerChain(ChainLoop):
    """Roller chain on two sprockets (sprocket 1 on the origin, 2 on +X).

    Sources: ISO 606 Table 1 chain dimensions; length in pitches ISO 10823;
    the centre distance is solved so the chain closes exactly.

    Args:
        chain_number: ANSI (#25..#60) or ISO 606 B (06B..10B) chain.
        teeth_1: teeth of sprocket 1.
        teeth_2: teeth of sprocket 2.
        links: chain length in pitches (even preferred).
    """

    def __init__(
        self,
        chain_number: OneOf[CHAINS] = "40",
        teeth_1: Num(min=8, max=120, step=1, integer=True, unit=None) = 15,
        teeth_2: Num(min=8, max=120, step=1, integer=True, unit=None) = 30,
        links: Num(min=10, max=400, step=1, integer=True, unit=None) = 60,
    ):
        c = chain(chain_number)
        z1, z2, n = int(teeth_1), int(teeth_2), int(links)
        r1 = sprocket_pitch_diameter(c.p, z1) / 2
        r2 = sprocket_pitch_diameter(c.p, z2) / 2
        try:
            cd, c0 = chain_drive_geometry(c.name, z1, z2, n)
        except BeltLengthError as exc:
            raise BeltLengthError(
                f"#{c.name} chain of {n} pitches cannot wrap {z1}T and {z2}T sprockets: use more pitches"
            ) from exc
        tip = (
            sprocket_tip_diameter(c.p, z1, c.d1) + sprocket_tip_diameter(c.p, z2, c.d1)
        ) / 2
        if cd < tip / 2 + c.p:
            raise CenterDistanceError(
                f"the sprockets would touch at {cd:.1f} mm: use more pitches"
            )
        wheels = [
            Wheel(0.0, 0.0, r1, 1, z1, "sprocket_1"),
            Wheel(cd, 0.0, r2, 1, z2, "sprocket_2"),
        ]
        path = WrapPath(wheels)
        g = 2 * math.pi / z1
        s0 = (math.ceil(path.arcs[0][0] / g - 1e-9) * g - path.arcs[0][0]) * r1
        super().__init__(c.name, wheels, n, s_start=s0)
        self.center_distance, self.center_distance_formula = cd, c0
        self.teeth = (z1, z2)

    def sprocket2_phase(self) -> float:
        """Angle (rad) to turn sprocket 2 (roller seat 0 on +X) so a roller
        sits in a seat."""
        z2 = self.teeth[1]
        w = self.path.wheels[1]
        best = None
        for x, y in self.roller_centres:
            dd = math.hypot(x - w.x, y - w.y)
            if abs(dd - w.r) < 1e-3:
                best = math.atan2(y - w.y, x - w.x)
                break
        g = 2 * math.pi / z2
        return (best if best is not None else 0.0) % g
