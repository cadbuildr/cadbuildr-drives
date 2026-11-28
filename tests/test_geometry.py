"""Geometry against published / hand-computed values: pitch lengths and
diameters, volumes (from the built operations) and bounding boxes."""

import math

import pytest

from cadbuildr.foundation import component_extents
from cadbuildr.drives import (
    BeltIdler,
    KeyedShaft,
    ParallelKey,
    RollerChain,
    ClampCollar,
    Sprocket,
    SyncBelt,
    SyncPulley,
    VSheave,
    chain,
    nominal_volume,
    sync_profile,
)
from cadbuildr.drives._geom import WrapPath, Wheel, polygon_area, rounded_section
from cadbuildr.drives.chain import _iso606_form, sprocket_gap_outline
from cadbuildr.drives.sync import band_width


def size(part):
    return component_extents(part).size


def ring_chamfer(r, c):
    """Volume of a 45-degree c x c triangle ring at radius r..r+c (Pappus)."""
    return 2 * math.pi * (r + c / 3) * c * c / 2


# --------------------------------------------------------------------------- #
# Synchronous belts
# --------------------------------------------------------------------------- #


def test_gt2_200t_loop_is_400mm():
    belt = SyncBelt(profile="GT2-2M", teeth_1=20, teeth_2=20, belt_teeth=200, width=6)
    assert belt.pitch_length == pytest.approx(400.0)
    assert belt.path.length == pytest.approx(400.0, abs=1e-6)
    # equal pulleys: L = 2C + pi d  ->  C = (400 - 40) / 2
    assert belt.center_distance == pytest.approx((400 - 20 * 2.0) / 2, abs=1e-6)


def test_gt2_belt_volume_and_box():
    prof = sync_profile("GT2-2M")
    belt = SyncBelt()
    sec = rounded_section(
        prof.tooth_width / 2,
        prof.tooth_height,
        prof.tooth_angle,
        prof.tooth_tip_r,
        prof.tooth_root_r,
    )
    tooth_area = abs(polygon_area(sec))
    body = prof.belt_height - prof.tooth_height
    expected = (400.0 * body + 200 * tooth_area) * 6.0
    assert nominal_volume(belt) == pytest.approx(expected, rel=0.015)
    sx, sy, sz = size(belt)
    back = prof.belt_height - prof.tooth_height - prof.pld
    r = 20 * 2.0 / (2 * math.pi)
    assert sz == pytest.approx(6.0)
    assert sy == pytest.approx(2 * (r + back), abs=0.05)  # back is tessellated
    assert sx == pytest.approx(180.0 + 2 * (r + back), abs=0.05)


@pytest.mark.parametrize(
    "profile,teeth,od",
    [
        ("GT2-2M", 20, 12.22),  # vendor GT2 20T OD 12.22
        ("T5", 20, 31.00),  # RS PRO T5 20T OD 31.00
        ("T10", 20, 61.8),  # Optibelt T10 20T OD 61.8
        ("XL", 20, 31.83),  # ISO 5294: 20 x 5.08 / pi - 0.508
        ("HTD5M", 30, 46.60),  # 30 x 5 / pi - 1.143
    ],
)
def test_pulley_outside_diameter(profile, teeth, od):
    p = SyncPulley(
        profile=profile, teeth=teeth, bore=5, belt_width=sync_profile(profile).widths[0]
    )
    assert p.outside_diameter == pytest.approx(od, abs=0.03)
    assert p.pitch_diameter == pytest.approx(
        teeth * sync_profile(profile).pitch / math.pi
    )


def test_xl_pulley_volume_hand_computed():
    """XL 20T, no flanges / hub, plain 8 mm bore: OD cylinder minus 20
    ISO 5294 Table 2 grooves (trapezoid bw 1.32, hg 1.65, phi 25 deg)
    minus the bore and its two 0.5 mm chamfers."""
    p = SyncPulley(
        profile="XL",
        teeth=20,
        belt_width=9.5,
        bore=8,
        bore_type="pilot",
        flanges="none",
        hub=False,
    )
    bw = band_width(9.5)
    r_od = p.outside_diameter / 2
    w_top = 1.32 + 2 * 1.65 * math.tan(math.radians(25))
    groove = (1.32 + w_top) / 2 * 1.65
    expected = (
        math.pi * r_od**2 * bw
        - 20 * groove * bw
        - math.pi * 16 * bw
        - 2 * ring_chamfer(4.0, 0.5)
    )
    assert nominal_volume(p) == pytest.approx(expected, rel=0.01)
    assert size(p) == pytest.approx(
        (p.outside_diameter, p.outside_diameter, bw), abs=1e-6
    )


def test_pulley_flanges_hub_box():
    p = SyncPulley()  # GT2 20T, both flanges, hub 7
    prof = sync_profile("GT2-2M")
    assert p.flange_diameter == pytest.approx(
        p.outside_diameter + 2 * prof.flange_height
    )
    sx, sy, sz = size(p)
    assert sx == pytest.approx(p.flange_diameter, abs=1e-6)
    assert sz == pytest.approx(2 * prof.flange_thickness + band_width(6) + 7.0)
    assert len(p.threads) == 2 and p.threads[0]["size"] == "M3"
    assert p.threads[0]["minor_d"] == pytest.approx(3 - 1.0825 * 0.5, abs=1e-3)


def test_keyed_pulley_keyway_depth():
    p = SyncPulley(profile="HTD5M", teeth=30, bore=14, belt_width=15, bore_type="keyed")
    assert p.key == {
        "b": 5.0,
        "h": 5.0,
        "t1": 3.0,
        "t2": 2.3,
        "bore": 14.0,
    }  # DIN 6885 12..17


def test_idler_smooth_path_radius():
    prof = sync_profile("GT2-2M")
    i = BeltIdler(kind="smooth", outside_diameter=18)
    assert i.path_radius == pytest.approx(
        9 + prof.belt_height - prof.tooth_height - prof.pld
    )


def test_wrap_path_two_wheels_matches_open_belt_formula():
    from cadbuildr.drives import belt_length

    p = WrapPath([Wheel(0, 0, 10, 1), Wheel(100, 0, 25, 1)])
    assert p.length == pytest.approx(belt_length(20, 50, 100), abs=1e-9)
    assert math.degrees(p.wrap_angle(0)) == pytest.approx(
        180 - 2 * math.degrees(math.asin(15 / 100))
    )


# --------------------------------------------------------------------------- #
# Roller chain
# --------------------------------------------------------------------------- #


@pytest.mark.parametrize(
    "number,teeth", [("40", 15), ("40", 30), ("25", 12), ("08B", 17), ("50", 21)]
)
def test_sprocket_pitch_diameter(number, teeth):
    c = chain(number)
    s = Sprocket(
        chain_number=number, teeth=teeth, hub_type="A", bore=8, bore_type="pilot"
    )
    assert s.pitch_diameter == pytest.approx(
        c.p / math.sin(math.radians(180 / teeth)), abs=1e-9
    )
    # ISO 606 tip diameter within [d + p(1 - 1.6/z) - d1, d + 1.25 p - d1]
    d = s.pitch_diameter
    assert d + c.p * (1 - 1.6 / teeth) - c.d1 <= s.tip_diameter <= d + 1.25 * c.p - c.d1
    assert s.root_diameter == pytest.approx(d - c.d1)
    assert size(s)[0] == pytest.approx(s.tip_diameter, abs=1e-6)
    assert size(s)[2] == pytest.approx(c.tooth_width)


def test_sprocket_40_15t_published():
    """#40 15T: PD 61.08 mm (2.405 in, ANSI tables), tip ~ 66.8 (2.63 in)."""
    s = Sprocket(chain_number="40", teeth=15, hub_type="A", bore=10, bore_type="pilot")
    assert s.pitch_diameter == pytest.approx(61.08, abs=0.01)
    assert s.tip_diameter == pytest.approx(66.8, abs=0.3)


def test_sprocket_seat_radius_and_volume_bounds():
    c = chain("40")
    f = _iso606_form(c, 15)
    gap = sprocket_gap_outline(c, 15, 0.0)
    R = f["d"] / 2
    # the closest outline points to the roller centre are on the seat radius
    dmin = min(math.dist(p, (R, 0.0)) for p in gap)
    assert dmin == pytest.approx(f["ri"], abs=1e-6)
    assert 0.505 * c.d1 <= f["ri"] <= 0.505 * c.d1 + 0.069 * c.d1 ** (1 / 3)
    s = Sprocket(chain_number="40", teeth=15, hub_type="A", bore=10, bore_type="pilot")
    bf = c.tooth_width
    v = nominal_volume(s)
    bore = math.pi * 25 * bf
    assert (
        math.pi * (s.root_diameter / 2) ** 2 * bf - bore
        < v
        < math.pi * (s.tip_diameter / 2) ** 2 * bf - bore
    )


def test_chain_closes_exactly_and_matches_iso10823():
    ch = RollerChain(chain_number="40", teeth_1=15, teeth_2=30, links=60)
    assert abs(ch.closure_gap) < 1e-6
    assert ch.center_distance == pytest.approx(ch.center_distance_formula, abs=0.05)
    assert ch.length == pytest.approx(60 * 12.7)
    pts = ch.roller_centres
    for a, b in zip(pts, pts[1:] + pts[:1]):
        assert math.dist(a, b) == pytest.approx(12.7, abs=1e-6)


def test_chain_volume_and_width():
    c = chain("40")
    ch = RollerChain(chain_number="40", teeth_1=15, teeth_2=30, links=60)
    plate = abs(polygon_area(ch._plate((0.0, 0.0), (c.p, 0.0), c.h2)))
    # plate area between a stadium of the waist and two full discs
    assert (
        2 * math.pi * (c.h2 / 2) ** 2 * 0.75
        < plate
        < math.pi * (c.h2 / 2) ** 2 + c.p * c.h2
    )
    expected = (
        60 * 2 * plate * c.t
        + 60 * math.pi * (c.d1 / 2) ** 2 * c.b1
        + 60 * 2 * math.pi * (c.d2 / 2) ** 2 * 0.3 * c.d2
    )
    assert nominal_volume(ch) == pytest.approx(expected, rel=1e-6)
    assert size(ch)[2] == pytest.approx(c.b1 + 4 * c.t + 2 * 0.3 * c.d2)


# --------------------------------------------------------------------------- #
# V-belt sheaves, shafts, keys, collars
# --------------------------------------------------------------------------- #


@pytest.mark.parametrize(
    "section,dd,angle",
    [("SPZ", 71, 34), ("SPZ", 100, 38), ("A", 90, 34), ("B", 200, 38), ("C", 250, 34)],
)
def test_sheave_groove_angle_and_od(section, dd, angle):
    from cadbuildr.drives import vbelt_section

    s = VSheave(
        section=section,
        datum_diameter=dd,
        grooves=2,
        bore=16 if dd < 120 else 30,
        bore_type="keyed",
    )
    sec = vbelt_section(section)
    assert s.groove_angle == angle
    assert s.outside_diameter == pytest.approx(dd + 2 * sec.b)
    assert s.width == pytest.approx(2 * sec.f + sec.e)
    assert size(s)[0] == pytest.approx(s.outside_diameter, abs=1e-6)


def test_sheave_volume_hand_computed():
    """SPZ 100 x 1, no hub, pilot bore 20: disc of OD 104 x 16 minus one
    groove (trapezoid by Pappus at its centroid radius) minus the bore;
    groove-edge chamfers within the 0.5 % tolerance."""
    s = VSheave(
        section="SPZ",
        datum_diameter=100,
        grooves=1,
        bore=20,
        bore_type="pilot",
        hub_length=0,
    )
    t = math.tan(math.radians(19))
    top, bot = 8.5 / 2 + 2.0 * t, 8.5 / 2 - 9.0 * t
    h = 11.0
    area = (top + bot) * h
    rc = 52 - h * (2 * bot + top) / (
        3 * (top + bot)
    )  # centroid radius of the trapezoid
    expected = math.pi * 52**2 * 16 - 2 * math.pi * rc * area - math.pi * 100 * 16
    assert nominal_volume(s) == pytest.approx(expected, rel=0.005)


def test_keyed_shaft_volume():
    """20 x 120, two DIN 471 grooves (d2 19.0, m 1.3), 1.5 mm end chamfers,
    no keyseat: pi r^2 L - chamfers - grooves."""
    sh = KeyedShaft(diameter=20, length=120, keyseats="", grooves="40,80")
    r, c = 10.0, 1.5
    cham = math.pi * (r**2 * c - (r**3 - (r - c) ** 3) / 3)
    grooves = 2 * math.pi * (r**2 - 9.5**2) * 1.3
    assert nominal_volume(sh) == pytest.approx(
        math.pi * r * r * 120 - 2 * cham - grooves, rel=1e-6
    )
    assert size(sh) == pytest.approx((20.0, 20.0, 120.0))


def test_keyseat_removes_din6885_volume():
    plain = KeyedShaft(diameter=20, length=120, keyseats="", grooves="")
    keyed = KeyedShaft(
        diameter=20, length=120, keyseats="60", keyseat_length=30, grooves=""
    )
    b, t1, lk = 6.0, 3.5, 30.0  # DIN 6885: d 17..22 -> 6 x 6, t1 3.5
    removed = nominal_volume(plain) - nominal_volume(keyed)
    plan = (lk - b) * b + math.pi * (b / 2) ** 2
    # material removed lies between the flat-floor prism under the chord and
    # the full prism to the outside diameter
    chord_h = 10 - math.sqrt(100 - 9)
    assert plan * (t1 - chord_h) < removed < plan * t1


def test_parallel_key_din6885():
    k = ParallelKey(shaft_diameter=20, length=30)
    assert (k.b, k.h) == (6.0, 6.0)
    assert size(k) == pytest.approx((30.0, 6.0, 6.0))
    s = 0.25
    full = (30 - 6) * 6 + math.pi * 9
    top = (30 - 6) * (6 - 2 * s) + math.pi * ((6 - 2 * s) / 2) ** 2
    assert nominal_volume(k) == pytest.approx(
        full * (6 - s) + top * s, rel=2e-3
    )  # tessellated ends


def test_collar_box():
    c = ClampCollar(bore="20", pieces="two-piece")
    assert size(c) == pytest.approx((40.0, 40.0, 13.0))
    assert c.screw == "M5"
