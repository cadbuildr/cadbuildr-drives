"""V-belt sheaves: ISO 4184 classical (A, B, C) and DIN 7753 narrow (SPZ,
SPA) sections, grooves per ISO 4183 / DIN 2211.

:class:`VSheave` is one lathe profile: ``grooves`` grooves of datum width
``wd`` at the datum diameter, 34 or 38 degree groove angle (by datum
diameter), height ``b`` above the datum and depth ``h`` below it, groove
pitch ``e``, edge distance ``f``, 0.5 mm groove-edge chamfers; an optional
hub boss; chamfered bore with set screw / DIN 6885 keyway.
"""

from __future__ import annotations

import math
from typing import Literal

from cadbuildr.foundation import Part, make_anchor
from cadbuildr.foundation.checks import issue
from cadbuildr.foundation.interfaces import Bore, PlaneFace
from cadbuildr.foundation.library import Num, OneOf, part

from ._geom import add_lathe
from ._hub import (
    STEEL,
    BomMixin,
    check_bore_type,
    cut_bore,
    radial_set_screws,
    set_screw_size,
)
from .calc import vbelt_groove_angle
from .errors import DrivesError
from .interfaces import PitchPlane
from .tables import VBELT_SECTIONS, vbelt_section

__all__ = ["VSheave", "groove_profile"]

BoreType = Literal["set_screw", "keyed", "keyed+set_screw", "pilot"]


def groove_profile(section: str, datum_d: float, grooves: int, chamfer: float = 0.5):
    """``(r, z)`` outline of the grooved rim, from the bottom face (z = 0)
    over the rim to the top face, at radius >= the groove bottoms."""
    s = vbelt_section(section)
    ang = math.radians(vbelt_groove_angle(section, datum_d) / 2)
    rd = datum_d / 2
    re = rd + s.b
    rb = rd - s.h
    width = 2 * s.f + (grooves - 1) * s.e
    pts = [(re - chamfer, 0.0)] if chamfer else [(re, 0.0)]
    if chamfer:
        pts.append((re, chamfer))
    for g in range(grooves):
        zc = s.f + g * s.e
        half_top = s.wd / 2 + s.b * math.tan(ang)
        half_bot = s.wd / 2 - s.h * math.tan(ang)
        if half_bot <= 0.2:
            raise DrivesError(f"{section}: groove too deep for its angle")
        zt0, zt1 = zc - half_top, zc + half_top
        if chamfer:
            pts += [(re, zt0 - chamfer), (re - chamfer, zt0 + chamfer * math.tan(ang))]
        else:
            pts.append((re, zt0))
        pts += [(rb, zc - half_bot), (rb, zc + half_bot)]
        if chamfer:
            pts += [(re - chamfer, zt1 - chamfer * math.tan(ang)), (re, zt1 + chamfer)]
        else:
            pts.append((re, zt1))
    if chamfer:
        pts += [(re, width - chamfer), (re - chamfer, width)]
    else:
        pts.append((re, width))
    return pts, width, re, rb


@part(
    category="V-belts",
    name="V-belt sheave",
    standard="ISO 4183 / DIN 2211 grooves for ISO 4184 / DIN 7753 belts",
    description="Multi-groove V-belt sheave with the standard groove angle (34 / 38 deg by datum diameter), datum width, groove pitch and edge distance; hub boss, chamfered bore, set screw or DIN 6885 keyway.",
    configurations={
        "SPZ 100 x 1": dict(section="SPZ", datum_diameter=100, grooves=1, bore=19),
        "SPA 160 x 2": dict(section="SPA", datum_diameter=160, grooves=2, bore=28),
        "A 90 x 1 (34 deg)": dict(section="A", datum_diameter=90, grooves=1, bore=16),
        "B 200 x 3": dict(
            section="B", datum_diameter=200, grooves=3, bore=38, bore_type="keyed"
        ),
        "C 250 x 2": dict(
            section="C",
            datum_diameter=250,
            grooves=2,
            bore=48,
            bore_type="keyed",
            hub_length=20,
        ),
    },
)
class VSheave(BomMixin, Part):
    """V-belt sheave.

    Sources: ISO 4183 / DIN 2211-1 groove dimensions (wd, b min, h min, e,
    f, 34 deg up to the section's datum-diameter limit, 38 deg above);
    minimum datum diameters (DIN 2211 / ISO 4183 recommendations).
    Estimated: 0.5 mm groove-edge chamfers (the standards allow a radius),
    solid web (no spokes or lightening recesses), hub diameter
    (max(1.6 bore + 10, bore + 3 screw)).

    Args:
        section: belt section (SPZ, SPA, A, B, C).
        datum_diameter: datum (pitch) diameter.
        grooves: number of grooves.
        bore: bore diameter.
        bore_type: set_screw, keyed, keyed+set_screw or pilot.
        hub_length: hub boss length beyond the rim (0 = none).
    """

    def __init__(
        self,
        section: OneOf[VBELT_SECTIONS] = "SPZ",
        datum_diameter: Num(min=40, max=1000, step=1) = 100,
        grooves: Num(min=1, max=10, step=1, integer=True, unit=None) = 1,
        bore: Num(min=6, max=150, step=0.5) = 19,
        bore_type: BoreType = "keyed+set_screw",
        hub_length: Num(min=0, max=100, step=0.5) = 12,
    ):
        s = vbelt_section(section)
        check_bore_type(bore_type, "VSheave")
        n = int(grooves)
        if n < 1:
            raise DrivesError("VSheave: at least one groove")
        rim, width, re, rb = groove_profile(section, float(datum_diameter), n)
        ss = set_screw_size(float(bore))
        r_h = 0.0
        hl = float(hub_length)
        profile = [(0.0, 0.0)] + rim
        top = width
        if hl > 0:
            r_h = min(
                rb - 2.0, max(1.6 * float(bore) / 2 + 5.0, float(bore) / 2 + 1.5 * ss)
            )
            hc = min(1.0, 0.1 * hl)
            profile += [(r_h, width), (r_h, width + hl - hc), (r_h - hc, width + hl)]
            top = width + hl
        profile.append((0.0, top))
        add_lathe(self, profile)
        keyed = bore_type.startswith("keyed")
        wall = min(rb, r_h) if r_h else rb
        self.key = cut_bore(
            self, float(bore), 0.0, top, keyed=keyed, outer_r=wall, owner="VSheave"
        )
        if bore_type in ("set_screw", "keyed+set_screw"):
            if hl <= 0:
                raise DrivesError("VSheave: set screws need a hub (hub_length > 0)")
            radial_set_screws(
                self,
                bore=float(bore),
                hub_r=r_h,
                z=width + hl / 2,
                angles_deg=(0.0,),
                size=ss,
            )
        self.add_anchor(make_anchor("bottom", (0.0, 0.0, 0.0), z_down=True))
        self.add_anchor(make_anchor("top", (0.0, 0.0, top)))
        self.add_anchor(make_anchor("axis", (0.0, 0.0, 0.0)))
        self.add_anchor(make_anchor("pitch_plane", (0.0, 0.0, s.f)))
        self.add_interface(Bore(d=float(bore)), "axis")
        self.add_interface(PlaneFace(), "bottom")
        self.add_interface(PlaneFace(), "top")
        self.add_interface(PitchPlane(system="vbelt", profile=s.name), "pitch_plane")
        self.section, self.grooves, self.bore = s.name, n, float(bore)
        self.datum_diameter = float(datum_diameter)
        self.outside_diameter, self.groove_bottom_diameter = 2 * re, 2 * rb
        self.groove_angle = vbelt_groove_angle(section, float(datum_diameter))
        self.width, self.height, self.hub_diameter = width, top, 2 * r_h
        self.standard = s.standard
        self.material = "cast iron"
        self.bom_extra = {
            "section": s.name,
            "datum_diameter": float(datum_diameter),
            "grooves": n,
        }
        self.paint(STEEL)

    def bom_designation(self) -> str:
        return f"{self.section} {self.datum_diameter:g} x {self.grooves} sheave, bore {self.bore:g}"

    def __checks__(self):
        s = vbelt_section(self.section)
        if self.datum_diameter < s.d_min:
            return [
                issue(
                    "warning",
                    "drives.min_diameter",
                    f"{self.section} sheave datum diameter {self.datum_diameter:g} mm is below the recommended minimum {s.d_min:g} mm",
                    fix=f"use at least {s.d_min:g} mm (belt bending fatigue)",
                )
            ]
        return []
