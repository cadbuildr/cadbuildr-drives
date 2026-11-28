"""Synchronous (timing) belt drives: pulleys, idlers and toothed belt loops.

Profiles (:data:`~cadbuildr.drives.tables.SYNC_PROFILES`): GT2 2 / 3 / 5 mm,
HTD 3M / 5M / 8M, T2.5 / T5 / T10 (DIN 7721), MXL / XL / L (ISO 5294 /
5296).

* :class:`SyncPulley` -- toothed rim with the profile's groove section
  (filleted straight-sided or round-bottomed, from the profile table) on
  the outside diameter ``z p / pi - 2 PLD``, flanges (0 / 1 / 2) with edge
  chamfers, a hub, a chamfered bore with set screws and / or a DIN 6885
  keyway. Pulley along +Z from z = 0; ``PitchPlane`` at the band mid-plane.
* :class:`BeltIdler` -- toothed or smooth (back-side) flanged idler on a
  bearing bore.
* :class:`SyncBelt` -- closed belt on two pulleys at the exact centre
  distance for its tooth count; :class:`SyncBeltLoop` -- the same belt on
  any wheel path (pulleys inside the loop, back-side idlers outside).
  Every tooth is the profile's tooth section, laid on the pitch path.

Kernel-free calculators are in :mod:`cadbuildr.drives.calc`.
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
    extrude_polys,
    polygon_area,
    rounded_section,
)
from ._hub import (
    ALUMINIUM,
    BELT,
    STEEL,
    BomMixin,
    check_bore_type,
    cut_bore,
    radial_set_screws,
    set_screw_size,
)
from .calc import center_distance_for_belt, teeth_in_mesh
from .errors import BeltLengthError, BoreError, CenterDistanceError, DrivesError
from .interfaces import BeltDatum, PitchPlane
from .tables import SYNC_PROFILES, SyncProfile, sync_profile

__all__ = [
    "BeltIdler",
    "SyncBelt",
    "SyncBeltLoop",
    "SyncPulley",
    "area_inside_circle",
    "groove_polygon",
]

PROFILES = SYNC_PROFILES
BoreType = Literal["set_screw", "keyed", "keyed+set_screw", "pilot"]
Flanges = Literal["both", "one", "none"]


def band_width(belt_width: float) -> float:
    """Toothed band width for a belt width. Follows ISO 5294 Table 4
    (minimum flanged width: 6.4 -> 7.1, 9.5 -> 10.4, 12.7 -> 14, 25.4 ->
    26.7): belt + min(1.3, max(0.6, 0.1 x belt))."""
    return belt_width + min(1.3, max(0.6, 0.1 * belt_width))


def _clip_convex(
    subject: Sequence[Tuple[float, float]], clip: Sequence[Tuple[float, float]]
):
    """Sutherland-Hodgman: ``subject`` clipped by the convex CCW ``clip``."""
    out = list(subject)
    n = len(clip)
    for i in range(n):
        a, b = clip[i], clip[(i + 1) % n]
        inp, out = out, []
        if not inp:
            break

        def inside(p):
            return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]) >= 0

        def cross(p, q):
            x1, y1, x2, y2 = p[0], p[1], q[0], q[1]
            x3, y3, x4, y4 = a[0], a[1], b[0], b[1]
            den = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4)
            t = ((x1 - x3) * (y3 - y4) - (y1 - y3) * (x3 - x4)) / den
            return (x1 + t * (x2 - x1), y1 + t * (y2 - y1))

        s = inp[-1]
        for e in inp:
            if inside(e):
                if not inside(s):
                    out.append(cross(s, e))
                out.append(e)
            elif inside(s):
                out.append(cross(s, e))
            s = e
    return out


def area_inside_circle(poly, r: float, n: int = 2048) -> float:
    """Area of ``poly`` inside the circle of radius ``r`` at the origin."""
    circ = [
        (r * math.cos(2 * math.pi * i / n), r * math.sin(2 * math.pi * i / n))
        for i in range(n)
    ]
    clipped = _clip_convex(poly, circ)
    return abs(polygon_area(clipped)) if len(clipped) >= 3 else 0.0


def groove_polygon(r_od: float, section, angle: float, cap: float = 0.4):
    """Closed cutting outline of one groove: the ``(u, depth)`` section
    wrapped on the OD (polar mapping, u along the arc), centred on
    ``angle``, closed ``cap`` mm outside the OD."""
    pts = [list(p) for p in section]
    pts[0][1] = pts[-1][1] = -cap  # margins rise out of the OD: no tangent faces
    out = []
    for u, d in pts:
        th = angle + u / r_od
        rr = r_od - d
        out.append((rr * math.cos(th), rr * math.sin(th)))
    u0, u1 = pts[0][0], pts[-1][0]
    for u in (u1 + (u0 - u1) / 3, u1 + 2 * (u0 - u1) / 3):  # cap arc outside the OD
        th = angle + u / r_od
        rr = r_od + cap
        out.append((rr * math.cos(th), rr * math.sin(th)))
    return out


def _groove_section(prof: SyncProfile):
    return rounded_section(
        prof.groove_width / 2,
        prof.groove_depth,
        prof.groove_angle,
        prof.groove_bottom_r,
        prof.groove_top_r,
        seg=4,
    )


def _tooth_section(prof: SyncProfile):
    return rounded_section(
        prof.tooth_width / 2,
        prof.tooth_height,
        prof.tooth_angle,
        prof.tooth_tip_r,
        prof.tooth_root_r,
        seg=4,
    )


def _toothed_rim(
    part: Any, prof: SyncProfile, teeth: int, z0: float, z1: float
) -> Dict[str, float]:
    """OD cylinder minus ``teeth`` grooves (one cut Extrusion)."""
    r_p = teeth * prof.pitch / (2 * math.pi)
    r_od = r_p - prof.pld
    section = _groove_section(prof)
    land = 2 * math.pi * r_od / teeth - prof.groove_width
    if land < 0.1 * prof.pitch:
        raise DrivesError(f"{prof.name}: {teeth} teeth leave no land between grooves")
    extrude_polys(part, [], z0, z1, circles=[(0.0, 0.0, r_od)])
    polys = [
        groove_polygon(r_od, section, 2 * math.pi * i / teeth) for i in range(teeth)
    ]
    extrude_polys(part, polys, z0, z1, cut=True)
    # the cut outline also covers air outside the OD: add it back
    p0 = polys[0]
    outside = abs(polygon_area(p0)) - area_inside_circle(p0, r_od)
    part.volume_correction = getattr(
        part, "volume_correction", 0.0
    ) + teeth * outside * (z1 - z0)
    groove_area = area_inside_circle(p0, r_od)
    return {
        "r_p": r_p,
        "r_od": r_od,
        "r_root": r_od - prof.groove_depth,
        "groove_area": groove_area,
    }


def _profile_checks(owner: Any, prof: SyncProfile, teeth: int) -> List[dict]:
    out = []
    if teeth < prof.min_teeth:
        out.append(
            issue(
                "warning",
                "drives.min_teeth",
                f"{teeth} teeth is below the {prof.name} minimum of {prof.min_teeth}",
                fix=f"use at least {prof.min_teeth} teeth (belt fatigue / tooth jump)",
            )
        )
    return out


@part(
    category="Synchronous belts",
    name="Timing pulley",
    standard="GT2 / HTD / T (DIN 7721) / MXL-XL-L (ISO 5294)",
    description="Synchronous belt pulley with the profile's real groove section, flanges, hub, chamfered bore with set screws or a DIN 6885 keyway.",
    configurations={
        "GT2 20T 5 mm bore (6 mm belt)": dict(
            profile="GT2-2M", teeth=20, bore=5, belt_width=6
        ),
        "GT2 16T 5 mm bore": dict(profile="GT2-2M", teeth=16, bore=5, belt_width=6),
        "GT2 60T 8 mm bore": dict(profile="GT2-2M", teeth=60, bore=8, belt_width=6),
        "HTD 5M 30T keyed 14 mm": dict(
            profile="HTD5M",
            teeth=30,
            bore=14,
            belt_width=15,
            bore_type="keyed+set_screw",
        ),
        "HTD 8M 34T keyed 25 mm": dict(
            profile="HTD8M",
            teeth=34,
            bore=25,
            belt_width=30,
            bore_type="keyed",
            hub_length=20,
        ),
        "T5 20T 8 mm": dict(profile="T5", teeth=20, bore=8, belt_width=10),
        "T10 24T keyed 20 mm": dict(
            profile="T10",
            teeth=24,
            bore=20,
            belt_width=25,
            bore_type="keyed+set_screw",
            hub_length=16,
        ),
        "MXL 30T 5 mm": dict(profile="MXL", teeth=30, bore=5, belt_width=6.4),
        "XL 20T 8 mm": dict(profile="XL", teeth=20, bore=8, belt_width=9.5),
        "L 24T keyed 16 mm": dict(
            profile="L",
            teeth=24,
            bore=16,
            belt_width=19.1,
            bore_type="keyed",
            hub_length=15,
        ),
    },
)
class SyncPulley(BomMixin, Part):
    """Timing pulley.

    Sources: pitch diameter z p / pi and OD = PD - 2a (ISO 5294, ISO 13050);
    groove sections per profile in :data:`~cadbuildr.drives.tables.SYNC_PROFILES`
    (ISO 5294:1989 Table 2 for MXL / XL / L); band width ISO 5294 Table 4;
    DIN 6885-1 hub keyway.
    Estimated: flange height (belt height + 0.5) and thickness, hub diameter
    (max(1.6 bore + 6, bore + 3 x screw)), set-screw size, 0.3 mm flange
    chamfers. Grooves are the nominal section wrapped on the OD (the
    standards define the exact flank by the generating rack, which differs
    per tooth count by a few hundredths of a mm).

    Args:
        profile: belt profile (GT2-2M, HTD5M, T5, XL...).
        teeth: number of grooves.
        belt_width: belt width (the toothed band is ISO 5294 Table 4 wider).
        bore: bore diameter.
        bore_type: set_screw, keyed (DIN 6885), keyed+set_screw or pilot (plain).
        flanges: both, one (bottom) or none.
        hub: add a hub above the top flange.
        hub_length: hub length.
        hub_diameter: hub diameter (0 = automatic).
        material: aluminium or steel.
    """

    def __init__(
        self,
        profile: OneOf[PROFILES] = "GT2-2M",
        teeth: Num(min=8, max=150, step=1, integer=True, unit=None) = 20,
        belt_width: Num(min=3, max=100, step=0.1) = 6,
        bore: Num(min=2, max=80, step=0.5) = 5,
        bore_type: BoreType = "set_screw",
        flanges: Flanges = "both",
        hub: bool = True,
        hub_length: Num(min=3, max=60, step=0.5) = 7,
        hub_diameter: Num(min=0, max=150, step=0.5) = 0,
        material: Literal["aluminium", "steel"] = "aluminium",
    ):
        prof = sync_profile(profile)
        check_bore_type(bore_type, "SyncPulley")
        z = int(teeth)
        if z < 8:
            raise DrivesError("SyncPulley: at least 8 teeth")
        if flanges not in ("both", "one", "none"):
            raise DrivesError(
                f"SyncPulley: flanges {flanges!r} not in both / one / none"
            )
        bw = band_width(float(belt_width))
        tf = prof.flange_thickness
        z_b0 = tf if flanges in ("both", "one") else 0.0
        z_b1 = z_b0 + bw
        rim = _toothed_rim(self, prof, z, z_b0, z_b1)
        r_od, r_root = rim["r_od"], rim["r_root"]
        r_f = r_od + prof.flange_height
        c = min(0.3, tf / 3)
        if flanges in ("both", "one"):
            add_lathe(self, [(0, 0), (r_f - c, 0), (r_f, c), (r_f, tf), (0, tf)])
        top = z_b1
        keyed = bore_type.startswith("keyed")
        screws = bore_type in ("set_screw", "keyed+set_screw")
        ss = set_screw_size(float(bore))
        r_h = 0.0
        if hub:
            hd = float(hub_diameter) or max(
                1.6 * float(bore) + 6.0, float(bore) + 3.0 * ss
            )
            r_h = hd / 2
        top_flange = flanges == "both"
        prof_pts = [(0.0, z_b1)]
        if top_flange:
            prof_pts += [(r_f, z_b1), (r_f, z_b1 + tf - c), (r_f - c, z_b1 + tf)]
            top = z_b1 + tf
        if hub:
            hc = min(0.5, 0.1 * float(hub_length))
            prof_pts += [
                (r_h, top),
                (r_h, top + hub_length - hc),
                (r_h - hc, top + hub_length),
            ]
            top = top + float(hub_length)
        prof_pts += [(0.0, top)]
        if len(prof_pts) >= 4:
            add_lathe(self, prof_pts)
        wall_r = min(r_root, r_h) if hub else r_root
        self.key = cut_bore(
            self, float(bore), 0.0, top, keyed=keyed, outer_r=wall_r, owner="SyncPulley"
        )
        if screws:
            if not hub:
                raise BoreError(
                    "SyncPulley: set screws need a hub (hub=True) or bore_type='keyed'/'pilot'"
                )
            a0 = 0.0 if not keyed else 0.0  # over the key (DIN practice) + 90 deg
            radial_set_screws(
                self,
                bore=float(bore),
                hub_r=r_h,
                z=top - float(hub_length) / 2,
                angles_deg=(a0, a0 + 90.0),
                size=ss,
            )
        # anchors and interfaces
        self.add_anchor(make_anchor("bottom", (0.0, 0.0, 0.0), z_down=True))
        self.add_anchor(make_anchor("top", (0.0, 0.0, top)))
        self.add_anchor(make_anchor("axis", (0.0, 0.0, 0.0)))
        self.add_anchor(make_anchor("pitch_plane", (0.0, 0.0, (z_b0 + z_b1) / 2)))
        self.add_interface(Bore(d=float(bore)), "axis")
        self.add_interface(PlaneFace(), "bottom")
        self.add_interface(PlaneFace(), "top")
        self.add_interface(PitchPlane(system="sync", profile=prof.name), "pitch_plane")
        self.profile, self.teeth, self.bore = prof.name, z, float(bore)
        self.pitch = prof.pitch
        self.pitch_diameter, self.outside_diameter = 2 * rim["r_p"], 2 * r_od
        self.root_diameter, self.flange_diameter = 2 * r_root, (
            2 * r_f if flanges != "none" else 0.0
        )
        self.band = (z_b0, z_b1)
        self.belt_width, self.height = float(belt_width), top
        self.hub_diameter = 2 * r_h
        self.groove_area = rim["groove_area"]
        self.standard = prof.standard
        self.material = material
        self.bom_extra = {
            "teeth": z,
            "profile": prof.name,
            "bore": float(bore),
            "bore_type": bore_type,
        }
        self.paint(ALUMINIUM if material == "aluminium" else STEEL)

    def bom_designation(self) -> str:
        return f"{self.profile} {self.teeth}T pulley, bore {self.bore:g}"

    def __checks__(self):
        return _profile_checks(self, sync_profile(self.profile), self.teeth)


@part(
    category="Synchronous belts",
    name="Belt idler",
    standard="GT2 / HTD / T / MXL-XL-L",
    description="Flanged belt idler on a bearing bore: toothed (runs on the belt teeth) or smooth (runs on the belt back).",
    configurations={
        "GT2 20T toothed, 5 mm": dict(
            profile="GT2-2M", kind="toothed", teeth=20, bore=5
        ),
        "GT2 smooth 18 mm, 5 mm": dict(
            profile="GT2-2M", kind="smooth", outside_diameter=18, bore=5
        ),
        "HTD 5M smooth 40 mm": dict(
            profile="HTD5M", kind="smooth", outside_diameter=40, bore=10, belt_width=15
        ),
    },
)
class BeltIdler(BomMixin, Part):
    """Belt idler (no hub; the bore is the bearing seat).

    Sources: toothed rim as :class:`SyncPulley`. Estimated: flanges as the
    pulley's; smooth idler crown is flat (no crowning).

    Args:
        profile: belt profile it guides.
        kind: toothed (inside the loop, on the teeth) or smooth (on the belt back).
        teeth: teeth of a toothed idler.
        outside_diameter: running diameter of a smooth idler.
        belt_width: belt width.
        bore: bore (bearing outside diameter or pin).
    """

    def __init__(
        self,
        profile: OneOf[PROFILES] = "GT2-2M",
        kind: Literal["toothed", "smooth"] = "toothed",
        teeth: Num(min=8, max=80, step=1, integer=True, unit=None) = 20,
        outside_diameter: Num(min=6, max=200, step=0.5) = 18,
        belt_width: Num(min=3, max=100, step=0.1) = 6,
        bore: Num(min=2, max=60, step=0.5) = 5,
    ):
        prof = sync_profile(profile)
        if kind not in ("toothed", "smooth"):
            raise DrivesError(f"BeltIdler: kind {kind!r} not in toothed / smooth")
        bw = band_width(float(belt_width))
        tf = prof.flange_thickness
        z_b0, z_b1 = tf, tf + bw
        if kind == "toothed":
            rim = _toothed_rim(self, prof, int(teeth), z_b0, z_b1)
            r_run, r_root = rim["r_od"], rim["r_root"]
            self.teeth = int(teeth)
            self.pitch_diameter = 2 * rim["r_p"]
            # path radius for a toothed wheel: pitch radius
            self.path_radius = rim["r_p"]
        else:
            r_run = r_root = float(outside_diameter) / 2
            extrude_polys(self, [], z_b0, z_b1, circles=[(0.0, 0.0, r_run)])
            self.teeth = None
            self.pitch_diameter = None
            # belt back rides the roller: pitch line = OD/2 + back thickness
            self.path_radius = r_run + (prof.belt_height - prof.tooth_height - prof.pld)
        r_f = r_run + prof.flange_height
        c = min(0.3, tf / 3)
        top = z_b1 + tf
        add_lathe(self, [(0, 0), (r_f - c, 0), (r_f, c), (r_f, tf), (0, tf)])
        add_lathe(
            self, [(0, z_b1), (r_f, z_b1), (r_f, top - c), (r_f - c, top), (0, top)]
        )
        cut_bore(
            self, float(bore), 0.0, top, keyed=False, outer_r=r_root, owner="BeltIdler"
        )
        self.add_anchor(make_anchor("bottom", (0.0, 0.0, 0.0), z_down=True))
        self.add_anchor(make_anchor("top", (0.0, 0.0, top)))
        self.add_anchor(make_anchor("axis", (0.0, 0.0, 0.0)))
        self.add_anchor(make_anchor("pitch_plane", (0.0, 0.0, (z_b0 + z_b1) / 2)))
        self.add_interface(Bore(d=float(bore)), "axis")
        self.add_interface(PlaneFace(), "bottom")
        self.add_interface(PlaneFace(), "top")
        self.add_interface(PitchPlane(system="sync", profile=prof.name), "pitch_plane")
        self.profile, self.kind, self.bore = prof.name, kind, float(bore)
        self.outside_diameter, self.height, self.band = 2 * r_run, top, (z_b0, z_b1)
        self.standard = prof.standard
        self.material = "aluminium"
        self.paint(ALUMINIUM)

    def bom_designation(self) -> str:
        if self.kind == "toothed":
            return f"{self.profile} {self.teeth}T toothed idler, bore {self.bore:g}"
        return f"{self.profile} smooth idler OD {self.outside_diameter:g}, bore {self.bore:g}"


class SyncBeltLoop(BomMixin, Part):
    """Closed synchronous belt on a :class:`~cadbuildr.drives._geom.WrapPath`
    (built by assemblies; :class:`SyncBelt` is the library item).

    The belt lies in its own XY plane, centred on z = 0 over ``width``; the
    origin is the centre of the first wheel (``datum`` anchor, a
    ``BeltDatum``). Each tooth is the profile's tooth section; the back is
    the pitch path offset by the belt back thickness. The path pitch length
    must be ``belt_teeth x pitch`` within ``tol`` (raises
    :class:`BeltLengthError`); teeth are spaced length / belt_teeth.
    Tooth 0 sits on the first wheel's tooth 0 (angle 0 on its arc, +X).
    """

    def __init__(
        self,
        profile: str,
        wheels: Sequence[Wheel],
        belt_teeth: int,
        width: float,
        tol: Optional[float] = None,
    ):
        prof = sync_profile(profile)
        path = WrapPath(wheels)
        n = int(belt_teeth)
        tol = prof.pitch * 0.02 if tol is None else tol
        if abs(path.length - n * prof.pitch) > tol:
            raise BeltLengthError(
                f"{prof.name} belt of {n} teeth is {n * prof.pitch:g} mm but the path is "
                f"{path.length:.3f} mm: move a wheel / tensioner or pick "
                f"{round(path.length / prof.pitch)} teeth"
            )
        w = float(width)
        step = path.length / n
        # tooth 0 on the first groove of wheel 0 (grooves at k x 360/z) along its arc
        w0 = path.wheels[0]
        th_in = path.arcs[0][0]
        s0 = 0.0
        if w0.teeth:
            g = 2 * math.pi / w0.teeth
            if w0.side > 0:
                s0 = (math.ceil(th_in / g - 1e-9) * g - th_in) * w0.r
            else:
                s0 = (th_in - math.floor(th_in / g + 1e-9) * g) * w0.r
        back = prof.belt_height - prof.tooth_height - prof.pld
        section = _tooth_section(prof)
        cells = []
        area = 0.0
        for k in range(n):
            sc = s0 + k * step
            sa, sb = sc - step / 2, sc + step / 2
            front = [path.offset(sa, prof.pld)]
            front += [path.offset(sc + uu, prof.pld + d) for uu, d in section]
            front.append(path.offset(sb, prof.pld))
            backs = path.sample(sa, sb, -back, step / 3)
            cell = front + list(reversed(backs))
            cells.append(cell)
            area += abs(polygon_area(cell))
        extrude_polys(self, cells, -w / 2, w / 2)
        datum = self.add_anchor(make_anchor("datum", (0.0, 0.0, 0.0)))
        self.add_interface(BeltDatum(system="sync", profile=prof.name), datum)
        self.path, self.profile, self.teeth, self.width = path, prof.name, n, w
        self.pitch = prof.pitch
        self.pitch_length = n * prof.pitch
        self.section_area = area
        self.tooth_s0 = s0
        self.standard = prof.standard
        self.material = (
            "polyurethane"
            if prof.family == "trapezoidal" and prof.name.startswith("T")
            else "rubber"
        )
        self.paint(BELT)

    def bom_designation(self) -> str:
        return f"{self.profile} belt {self.pitch_length:g} mm ({self.teeth} teeth) x {self.width:g}"

    def tooth_phase(self, j: int) -> float:
        """Angle (rad) to turn wheel ``j`` (a toothed pulley with groove 0 on
        +X) so a groove meets the belt tooth nearest the middle of its arc."""
        w = self.path.wheels[j]
        if not w.teeth:
            return 0.0
        th_in, sweep = self.path.arcs[j]
        s_arc = None
        for kind, s0, ln, jj in self.path.segments:
            if kind == "arc" and jj == j:
                s_arc = s0
        mid = s_arc + w.r * sweep / 2
        step = self.path.length / self.teeth
        k = round((mid - self.tooth_s0) / step)
        s_t = self.tooth_s0 + k * step
        th = th_in + w.side * (s_t - s_arc) / w.r
        g = 2 * math.pi / w.teeth
        return th % g

    def mesh(self) -> List[Dict[str, Any]]:
        """Per wheel: wrap angle (deg) and teeth in mesh (toothed wheels)."""
        out = []
        for j, w in enumerate(self.path.wheels):
            wrap = math.degrees(self.path.wrap_angle(j))
            out.append(
                {
                    "wheel": w.name or j,
                    "wrap_deg": wrap,
                    "teeth_in_mesh": teeth_in_mesh(w.teeth, wrap) if w.teeth else None,
                    "side": w.side,
                    "driving": w.driving,
                }
            )
        return out

    def __checks__(self):
        out = []
        for m in self.mesh():
            tim = m["teeth_in_mesh"]
            if tim is not None and m["side"] > 0 and m["driving"] and tim < 6:
                out.append(
                    issue(
                        "warning",
                        "drives.teeth_in_mesh",
                        f"only {tim} teeth in mesh on wheel {m['wheel']} (wrap {m['wrap_deg']:.0f} deg); "
                        "below 6 teeth in mesh the belt's capacity drops and teeth can jump",
                        fix="larger pulley, longer centre distance or an idler to increase wrap",
                        delta={"teeth_in_mesh": tim, "minimum": 6},
                    )
                )
        return out


@part(
    category="Synchronous belts",
    name="Timing belt (closed loop)",
    standard="GT2 / HTD / T (DIN 7721) / MXL-XL-L (ISO 5296)",
    description="Closed toothed belt wrapped on two pulleys at the exact centre distance for its tooth count; every tooth is the profile's section.",
    configurations={
        "GT2 200T on 20T + 20T (400 mm)": dict(
            profile="GT2-2M", teeth_1=20, teeth_2=20, belt_teeth=200, width=6
        ),
        "GT2 158T on 20T + 40T": dict(
            profile="GT2-2M", teeth_1=20, teeth_2=40, belt_teeth=158, width=6
        ),
        "HTD 5M 80T on 18T + 36T": dict(
            profile="HTD5M", teeth_1=18, teeth_2=36, belt_teeth=80, width=15
        ),
        "T5 100T on 20T + 20T": dict(
            profile="T5", teeth_1=20, teeth_2=20, belt_teeth=100, width=10
        ),
        "XL 90T on 12T + 24T": dict(
            profile="XL", teeth_1=12, teeth_2=24, belt_teeth=90, width=9.5
        ),
    },
)
class SyncBelt(SyncBeltLoop):
    """Closed belt on two pulleys (pulley 1 on the origin, pulley 2 on +X).

    Sources: pitch length = teeth x pitch (ISO 5296 / DIN 7721 / Gates);
    centre distance solved exactly from the open-belt length.

    Args:
        profile: belt profile.
        teeth_1: teeth of pulley 1 (origin).
        teeth_2: teeth of pulley 2 (+X).
        belt_teeth: belt tooth count (pitch length = teeth x pitch).
        width: belt width.
    """

    def __init__(
        self,
        profile: OneOf[PROFILES] = "GT2-2M",
        teeth_1: Num(min=8, max=150, step=1, integer=True, unit=None) = 20,
        teeth_2: Num(min=8, max=150, step=1, integer=True, unit=None) = 20,
        belt_teeth: Num(min=20, max=1500, step=1, integer=True, unit=None) = 200,
        width: Num(min=3, max=100, step=0.1) = 6,
    ):
        prof = sync_profile(profile)
        d1 = int(teeth_1) * prof.pitch / math.pi
        d2 = int(teeth_2) * prof.pitch / math.pi
        c = center_distance_for_belt(int(belt_teeth) * prof.pitch, d1, d2)
        r_out = (d1 + d2) / 4 + prof.flange_height
        if c < (d1 + d2) / 2 + 2 * prof.flange_height:
            raise CenterDistanceError(
                f"a {int(belt_teeth)}-tooth belt puts the pulleys {c:.1f} mm apart: their "
                f"flanges touch (need > {(d1 + d2) / 2 + 2 * prof.flange_height:.1f}); use a longer belt"
            )
        wheels = [
            Wheel(0.0, 0.0, d1 / 2, 1, int(teeth_1), "pulley_1"),
            Wheel(c, 0.0, d2 / 2, 1, int(teeth_2), "pulley_2"),
        ]
        super().__init__(prof.name, wheels, int(belt_teeth), float(width))
        self.center_distance = c
        del r_out
