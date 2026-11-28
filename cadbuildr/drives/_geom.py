"""Plane geometry for drives: filleted tooth sections, wrap paths around
wheels, polygon / lathe helpers that keep the DAG small, and a nominal
volume of a built part (BOM mass, tests).

Performance note: ``Polygon.from_points`` is quadratic in the number of
points on one sketch (foundation de-duplicates sketch elements by value),
so long outlines (belts, toothed rims) are drawn as many small closed
cells, each on its own sketch, extruded together by ONE ``Extrusion``.
"""

from __future__ import annotations

import math
from typing import Iterable, List, Optional, Sequence, Tuple

from cadbuildr.foundation import (
    Axis,
    Circle,
    Extrusion,
    FloatParameter,
    Lathe,
    Line,
    Point,
    Polygon,
    Sketch,
)

from .errors import BeltLengthError, CenterDistanceError

Pt = Tuple[float, float]

__all__ = [
    "WrapPath",
    "Wheel",
    "add_lathe",
    "arc_points",
    "chamfered_profile",
    "circle",
    "extrude_polys",
    "fillet_polyline",
    "nominal_volume",
    "polygon_area",
    "rounded_section",
]


# --------------------------------------------------------------------------- #
# 2D helpers
# --------------------------------------------------------------------------- #


def polygon_area(pts: Sequence[Pt]) -> float:
    """Signed shoelace area (positive counter-clockwise)."""
    a = 0.0
    n = len(pts)
    for i in range(n):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % n]
        a += x0 * y1 - x1 * y0
    return a / 2.0


def arc_points(c: Pt, r: float, a0: float, a1: float, n: int) -> List[Pt]:
    """``n + 1`` points on the arc of centre ``c`` from angle ``a0`` to ``a1``."""
    return [
        (
            c[0] + r * math.cos(a0 + (a1 - a0) * i / n),
            c[1] + r * math.sin(a0 + (a1 - a0) * i / n),
        )
        for i in range(n + 1)
    ]


def fillet_polyline(
    pts: Sequence[Pt], radii: Sequence[float], seg: int = 4
) -> List[Pt]:
    """Open polyline with each interior vertex ``i`` rounded by ``radii[i]``
    (0 = sharp; the first / last entries are ignored). The tangent length is
    clamped to half of each adjacent edge, so a radius equal to half a
    groove width makes a round bottom."""
    out: List[Pt] = [tuple(pts[0])]
    n = len(pts)
    # tangent lengths per vertex, then clamp so neighbours never overlap
    tl = [0.0] * n
    for i in range(1, n - 1):
        r = radii[i]
        if r <= 0:
            continue
        ax, ay = pts[i - 1][0] - pts[i][0], pts[i - 1][1] - pts[i][1]
        bx, by = pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]
        la, lb = math.hypot(ax, ay), math.hypot(bx, by)
        cosang = max(-1.0, min(1.0, (ax * bx + ay * by) / (la * lb)))
        ang = math.acos(cosang)  # interior angle at the vertex
        if ang > math.pi - 1e-6:
            continue
        tl[i] = r / math.tan(ang / 2)
    for i in range(1, n - 1):
        la = math.dist(pts[i - 1], pts[i])
        lb = math.dist(pts[i + 1], pts[i])
        lim_a = la if i - 1 == 0 else la / 2
        lim_b = lb if i + 1 == n - 1 else lb / 2
        tl[i] = min(tl[i], lim_a, lim_b)
    for i in range(1, n - 1):
        p = pts[i]
        if tl[i] <= 1e-9:
            out.append(tuple(p))
            continue
        ax, ay = pts[i - 1][0] - p[0], pts[i - 1][1] - p[1]
        bx, by = pts[i + 1][0] - p[0], pts[i + 1][1] - p[1]
        la, lb = math.hypot(ax, ay), math.hypot(bx, by)
        ua, ub = (ax / la, ay / la), (bx / lb, by / lb)
        t1 = (p[0] + ua[0] * tl[i], p[1] + ua[1] * tl[i])
        t2 = (p[0] + ub[0] * tl[i], p[1] + ub[1] * tl[i])
        ang = math.acos(max(-1.0, min(1.0, ua[0] * ub[0] + ua[1] * ub[1])))
        r = tl[i] * math.tan(ang / 2)  # effective radius after clamping
        bis = (ua[0] + ub[0], ua[1] + ub[1])
        bl = math.hypot(*bis)
        dc = r / math.sin(ang / 2)
        c = (p[0] + bis[0] / bl * dc, p[1] + bis[1] / bl * dc)
        a0 = math.atan2(t1[1] - c[1], t1[0] - c[0])
        a1 = math.atan2(t2[1] - c[1], t2[0] - c[0])
        da = (a1 - a0 + math.pi) % (2 * math.pi) - math.pi
        out += arc_points(c, r, a0, a0 + da, seg)
    out.append(tuple(pts[-1]))
    # drop consecutive duplicates
    clean: List[Pt] = []
    for q in out:
        if not clean or math.dist(clean[-1], q) > 1e-7:
            clean.append(q)
    return clean


def rounded_section(
    top_half_width: float,
    depth: float,
    half_angle_deg: float,
    bottom_r: float,
    top_r: float,
    *,
    margin: float = 0.0,
    seg: int = 4,
) -> List[Pt]:
    """A groove / tooth section as ``(u, d)`` points: ``u`` across, ``d``
    depth from the reference line (OD for a groove, land for a tooth).
    Straight flanks at ``half_angle_deg`` from the axis, width
    ``2 * top_half_width`` at d = 0, filleted with ``bottom_r`` at the
    bottom corners and ``top_r`` where the flanks meet the reference line
    (which runs on ``margin`` beyond each side)."""
    a = float(top_half_width)
    b = a - depth * math.tan(math.radians(half_angle_deg))
    if b < -1e-9:
        raise ValueError("flank angle too large for the section depth")
    e = max(margin, top_r * 1.5 + 1e-3)
    pts = [(-a - e, 0.0), (-a, 0.0), (-b, depth), (b, depth), (a, 0.0), (a + e, 0.0)]
    radii = [0.0, top_r, bottom_r, bottom_r, top_r, 0.0]
    if b <= 1e-9:  # pointed bottom: single vertex
        pts = [(-a - e, 0.0), (-a, 0.0), (0.0, depth), (a, 0.0), (a + e, 0.0)]
        radii = [0.0, top_r, bottom_r, top_r, 0.0]
    return fillet_polyline(pts, radii, seg)


def chamfered_profile(points: Sequence[Pt]) -> List[Pt]:
    """Identity hook (profiles are already chamfered by their builders)."""
    return list(points)


# --------------------------------------------------------------------------- #
# Wrap path around wheels (belts and chains)
# --------------------------------------------------------------------------- #


class Wheel:
    """A circle the path wraps: centre, path radius (pitch radius for a
    toothed wheel, OD/2 + belt back for a back-side idler), ``side`` +1 when
    the path turns counter-clockwise round it (the wheel inside the loop,
    on the toothed side), -1 for a back-side idler."""

    def __init__(
        self,
        x: float,
        y: float,
        r: float,
        side: int = 1,
        teeth: Optional[int] = None,
        name: str = "",
        driving: bool = True,
    ) -> None:
        if r <= 0:
            raise CenterDistanceError(f"wheel {name or ''} radius must be > 0")
        self.x, self.y, self.r, self.side = float(x), float(y), float(r), int(side)
        self.teeth, self.name = teeth, name
        self.driving = bool(driving)  # transmits torque (teeth-in-mesh check)

    @property
    def rho(self) -> float:
        return self.side * self.r


def _left(t: Pt) -> Pt:
    return (-t[1], t[0])


class WrapPath:
    """Closed path tangent to ``wheels`` in order (counter-clockwise for a
    loop whose wheels have side +1). The toothed side of the belt is on the
    LEFT of travel. Arc length ``s`` starts where the path arrives on
    ``wheels[0]``."""

    def __init__(self, wheels: Sequence[Wheel]) -> None:
        if len(wheels) < 2:
            raise CenterDistanceError("a belt / chain path needs at least two wheels")
        # the path frame: wheel 0 at the origin (a belt / chain part's datum)
        x0, y0 = wheels[0].x, wheels[0].y
        self.origin = (x0, y0)
        self.wheels = [
            Wheel(w.x - x0, w.y - y0, w.r, w.side, w.teeth, w.name, w.driving)
            for w in wheels
        ]
        n = len(self.wheels)
        self.tangents = []  # (depart point on i, arrive point on j, t, length)
        for i in range(n):
            a, b = self.wheels[i], self.wheels[(i + 1) % n]
            dx, dy = b.x - a.x, b.y - a.y
            D2 = dx * dx + dy * dy
            delta = b.rho - a.rho
            if D2 - delta * delta <= 1e-9:
                raise CenterDistanceError(
                    f"wheels {a.name or i} and {b.name or (i + 1) % n} overlap "
                    f"(centre distance {math.sqrt(D2):.2f} mm): move them apart"
                )
            lam = math.sqrt(D2 - delta * delta)
            t = ((lam * dx + delta * dy) / D2, (lam * dy - delta * dx) / D2)
            lx, ly = _left(t)
            p = (a.x - a.rho * lx, a.y - a.rho * ly)
            q = (b.x - b.rho * lx, b.y - b.rho * ly)
            self.tangents.append((p, q, t, lam))
        self.arcs = []  # (theta_in, sweep) per wheel, sweep >= 0 in its side sense
        for j in range(n):
            w = self.wheels[j]
            q_in = self.tangents[j - 1][1]
            p_out = self.tangents[j][0]
            th_in = math.atan2(q_in[1] - w.y, q_in[0] - w.x)
            th_out = math.atan2(p_out[1] - w.y, p_out[0] - w.x)
            sweep = (w.side * (th_out - th_in)) % (2 * math.pi)
            self.arcs.append((th_in, sweep))
        self.segments = []  # (kind, start_s, length, data)
        s = 0.0
        for j in range(n):
            th_in, sweep = self.arcs[j]
            ln = self.wheels[j].r * sweep
            self.segments.append(("arc", s, ln, j))
            s += ln
            self.segments.append(("line", s, self.tangents[j][3], j))
            s += self.tangents[j][3]
        self.length = s

    # -- queries ---------------------------------------------------------- #
    def wrap_angle(self, j: int) -> float:
        """Wrap angle (rad) on wheel ``j``."""
        return self.arcs[j][1]

    def span_lengths(self) -> List[float]:
        return [t[3] for t in self.tangents]

    def at(self, s: float) -> Tuple[Pt, Pt]:
        """(point, unit tangent) at arc length ``s`` (wraps around)."""
        s %= self.length
        for kind, s0, ln, j in self.segments:
            if s <= s0 + ln or (kind, j) == ("line", len(self.wheels) - 1):
                u = s - s0
                if kind == "arc":
                    w = self.wheels[j]
                    th = self.arcs[j][0] + w.side * u / w.r
                    p = (w.x + w.r * math.cos(th), w.y + w.r * math.sin(th))
                    t = (-math.sin(th) * w.side, math.cos(th) * w.side)
                    return p, t
                p0, _, t, _ = self.tangents[j]
                return (p0[0] + t[0] * u, p0[1] + t[1] * u), t
        raise AssertionError("unreachable")

    def offset(self, s: float, d: float) -> Pt:
        """Point ``d`` to the left (toothed side) of the path at ``s``."""
        (x, y), t = self.at(s)
        lx, ly = _left(t)
        return (x + d * lx, y + d * ly)

    def sample(self, s0: float, s1: float, d: float, step: float) -> List[Pt]:
        """Points from ``s0`` to ``s1`` offset by ``d``, at most ``step`` apart
        on arcs, always including both ends and segment joints."""
        cuts = [s0, s1]
        for _, sj, _, _ in self.segments:
            for k in (-1, 0, 1):
                v = sj + k * self.length
                if s0 < v < s1:
                    cuts.append(v)
        cuts.sort()
        out: List[Pt] = []
        for a, b in zip(cuts, cuts[1:]):
            mid = (a + b) / 2
            kind = self._kind_at(mid)
            n = 1 if kind == "line" else max(1, int(math.ceil((b - a) / step)))
            for i in range(n):
                out.append(self.offset(a + (b - a) * i / n, d))
        out.append(self.offset(s1, d))
        return out

    def _kind_at(self, s: float) -> str:
        s %= self.length
        for kind, s0, ln, _ in self.segments:
            if s0 <= s <= s0 + ln:
                return kind
        return "line"

    def chord_walk(self, step: float, count: int, s_start: float = 0.0) -> List[float]:
        """Arc-length positions of ``count + 1`` points, each at straight
        distance ``step`` from the previous (rollers of a chain)."""
        out = [s_start]
        s = s_start
        for _ in range(count):
            p0, _ = self.at(s)
            lo, hi = s, s + step * 1.6
            for _ in range(60):
                mid = (lo + hi) / 2
                if math.dist(self.at(mid)[0], p0) < step:
                    lo = mid
                else:
                    hi = mid
            s = (lo + hi) / 2
            out.append(s)
        return out


# --------------------------------------------------------------------------- #
# Part builders
# --------------------------------------------------------------------------- #


def dedupe(pts: Sequence[Pt], tol: float = 1e-6) -> List[Pt]:
    """Drop consecutive (and closing) duplicate points."""
    out: List[Pt] = []
    for q in pts:
        if not out or math.dist(out[-1], q) > tol:
            out.append((float(q[0]), float(q[1])))
    while len(out) > 1 and math.dist(out[0], out[-1]) <= tol:
        out.pop()
    return out


def _poly(part, pts: Sequence[Pt], plane=None):
    s = Sketch(plane if plane is not None else part.xy())
    return Polygon.from_points(s, dedupe(pts))


def circle(part, x: float, y: float, r: float, plane=None):
    s = Sketch(plane if plane is not None else part.xy())
    return Circle(Point(s, float(x), float(y)), float(r))


def extrude_polys(
    part,
    polys: Iterable[Sequence[Pt]],
    z0: float,
    z1: float,
    *,
    cut: bool = False,
    plane=None,
    circles: Iterable[Tuple[float, float, float]] = (),
) -> None:
    """ONE Extrusion of many closed outlines (each on its own sketch) and
    circles ``(x, y, r)``, from ``z0`` to ``z1`` along the plane normal."""
    shapes = [_poly(part, p, plane) for p in polys]
    shapes += [circle(part, x, y, r, plane) for x, y, r in circles]
    if not shapes:
        return
    part.add_operation(
        Extrusion(
            shapes if len(shapes) > 1 else shapes[0], float(z0), float(z1), cut=cut
        )
    )


def add_lathe(part, rz: Sequence[Pt], *, cut: bool = False) -> None:
    """Revolve a closed ``(r, z)`` profile (r >= 0) about the part Z axis."""
    s = Sketch(part.xz())
    shape = Polygon.from_points(s, [(float(r), float(z)) for r, z in rz])
    axis = Axis(Line(Point(s, 0.0, 0.0), Point(s, 0.0, 1.0)))
    part.add_operation(Lathe(shape, axis, cut=cut))


# --------------------------------------------------------------------------- #
# Nominal volume
# --------------------------------------------------------------------------- #


def _shape_area(shape) -> Tuple[float, float]:
    """(area, first moment about the sketch y axis = integral of x dA) of a
    Circle / Polygon / CompactPolygon in its sketch coordinates."""
    name = type(shape).__name__
    if name == "Circle":
        r = shape.radius.value
        cx = shape.center.x.value
        a = math.pi * r * r
        return a, a * cx
    if name == "Polygon":
        pts = [(ln.p1.x.value, ln.p1.y.value) for ln in shape.lines]
    elif name == "CompactPolygon":
        vals = [float(getattr(c, "value", c)) for c in shape.coords]
        pts = list(zip(vals[0::2], vals[1::2]))
    else:
        raise TypeError(f"nominal_volume: unsupported profile {name}")
    a = polygon_area(pts)
    mx = 0.0
    n = len(pts)
    for i in range(n):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % n]
        cr = x0 * y1 - x1 * y0
        mx += (x0 + x1) * cr
    mx /= 6.0
    if a < 0:
        a, mx = -a, -mx
    return a, mx


def nominal_volume(part) -> float:
    """Volume (mm^3) of a part built from Extrusions and Lathes, computed
    from the operations: + additive, - cut. Assumes the builder keeps
    additive solids disjoint and cuts inside material (drives parts do;
    known overlaps are corrected by the builder in ``volume_correction``)."""
    v = 0.0
    for op in part.operations:
        name = type(op).__name__
        sign = -1.0 if getattr(op, "cut", None) is not None and op.cut.value else 1.0
        if name == "Extrusion":
            h = abs(op.end.value - op.start.value)
            for sh in op.shape:
                a, _ = _shape_area(sh)
                v += sign * a * h
        elif name == "Lathe":
            a, mx = _shape_area(op.shape)
            ang = op.angle.value if op.angle is not None else 2 * math.pi
            v += sign * abs(mx) * ang
        else:
            raise TypeError(f"nominal_volume: unsupported operation {name}")
    return v + getattr(part, "volume_correction", 0.0)


def solve_monotone(f, lo: float, hi: float, what: str, iters: int = 80) -> float:
    """Root of a monotone ``f`` on [lo, hi] by bisection."""
    flo, fhi = f(lo), f(hi)
    if flo * fhi > 0:
        raise BeltLengthError(f"no {what} in [{lo:.2f}, {hi:.2f}]")
    for _ in range(iters):
        mid = (lo + hi) / 2
        fm = f(mid)
        if (fm > 0) == (fhi > 0):
            hi, fhi = mid, fm
        else:
            lo, flo = mid, fm
    return (lo + hi) / 2
