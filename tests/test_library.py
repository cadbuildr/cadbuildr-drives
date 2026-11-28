"""Manifest, every item and configuration, interfaces, checks, errors,
calculators, assemblies and BOM."""

import math

import numpy as np
import pytest

from cadbuildr.foundation import Assembly
from cadbuildr.foundation.dag_utils import show_dag
from cadbuildr.foundation.interfaces import IncompatibleInterfaces
from cadbuildr.foundation.interference import _walk
from cadbuildr.foundation.library import discover, get_manifest
from cadbuildr.foundation.library.evaluate import evaluate
from cadbuildr.foundation.library.registry import call_configurable

import cadbuildr.drives as D
from cadbuildr.drives import calc

ROOT = "cadbuildr.drives"
ERRORS = []
ITEMS = discover(ROOT, ERRORS)
# assemblies and long belts are the slow ones: build their defaults only
SLOW = {"MotorBeltDrive", "GT2XYBeltPath", "ChainDrive", "ChainDrivePair"}


def warnings_of(obj):
    return [i for i in obj.check() if i["severity"] in ("warning", "error")]


def test_discover_and_manifest():
    assert ERRORS == []
    m = get_manifest(ROOT)
    assert "errors" not in m or not m["errors"]
    ids = {i["id"] for i in m["items"]}
    listed = {f"drives:{x}" for s in D.TOOLBAR["sections"] for x in s["items"]}
    assert ids == listed
    assert len(ids) >= 24
    for item in m["items"]:
        assert item["id"].startswith("drives:")


CASES = [(it.cls, None) for it in ITEMS] + [
    (it.cls, name) for it in ITEMS if it.cls not in SLOW for name in it.presets
]


@pytest.mark.parametrize(
    "cls,preset", CASES, ids=[f"{c}-{p or 'default'}" for c, p in CASES]
)
def test_every_item_and_configuration_builds(cls, preset):
    item = next(i for i in ITEMS if i.cls == cls)
    inputs = dict(item.presets[preset]) if preset else {}
    obj = call_configurable(item, inputs)
    dag = show_dag(obj)
    assert dag["DAG"]
    errors = [i for i in obj.check() if i["severity"] == "error"]
    assert errors == []


def test_evaluate_by_id():
    out = evaluate(
        {
            "item": "drives:SyncPulley",
            "inputs": {"profile": "HTD5M", "teeth": 24, "bore": 12, "belt_width": 15},
        }
    )
    assert out["ok"], out.get("error")
    bad = evaluate({"item": "drives:SyncPulley", "inputs": {"profile": "GT9"}})
    assert not bad["ok"] and "UnknownSizeError" in bad["error"]


# -- named errors -------------------------------------------------------------


def test_named_errors():
    with pytest.raises(D.UnknownSizeError, match="belt profile"):
        D.SyncPulley(profile="GT9")
    with pytest.raises(D.UnknownSizeError, match="chain number"):
        D.Sprocket(chain_number="99")
    with pytest.raises(D.BoreError, match="wall"):
        D.SyncPulley(teeth=16, bore=10)
    with pytest.raises(D.BoreError, match="unknown bore_type"):
        D.SyncPulley(bore_type="splined")
    with pytest.raises(D.BoreError, match="6885"):
        D.SyncPulley(
            profile="HTD8M", teeth=60, bore=70, bore_type="keyed", belt_width=30
        )
    with pytest.raises(D.BeltLengthError):
        D.SyncBelt(teeth_1=40, teeth_2=60, belt_teeth=60)
    with pytest.raises(D.CenterDistanceError):
        D.SyncBelt(teeth_1=40, teeth_2=40, belt_teeth=50)
    with pytest.raises(D.BeltLengthError):
        D.RollerChain(links=20, teeth_1=30, teeth_2=40)
    with pytest.raises(D.BoreError):
        D.RigidCoupling(size="16", bore_a=10)
    with pytest.raises(D.DrivesError, match="groove"):
        D.KeyedShaft(diameter=20, length=50, grooves="49.5", keyseats="")
    with pytest.raises(D.DrivesError, match="comma"):
        D.KeyedShaft(keyseats="ten")
    with pytest.raises(D.DrivesError):
        D.Sprocket(hub_type="A", bore_type="set_screw")
    # the base class is a ValueError so generic handlers keep working
    assert issubclass(D.DrivesError, ValueError)


# -- __checks__ ------------------------------------------------------------------


def test_teeth_in_mesh_warning():
    belt = D.SyncBelt(profile="XL", teeth_1=12, teeth_2=24, belt_teeth=90, width=9.5)
    found = [i for i in belt.check() if i["code"] == "drives.teeth_in_mesh"]
    assert len(found) == 1 and found[0]["delta"]["teeth_in_mesh"] == 5
    ok = D.SyncBelt(profile="GT2-2M", teeth_1=20, teeth_2=20, belt_teeth=200)
    assert warnings_of(ok) == []
    # in show_dag too
    assert any(c["code"] == "drives.teeth_in_mesh" for c in show_dag(belt)["checks"])


def test_min_teeth_per_profile():
    p = D.SyncPulley(profile="GT2-2M", teeth=10, bore=2)
    assert [i["code"] for i in warnings_of(p)] == ["drives.min_teeth"]
    assert warnings_of(D.SyncPulley(profile="GT2-2M", teeth=12, bore=3)) == []
    assert [
        i["code"]
        for i in warnings_of(
            D.SyncPulley(profile="HTD8M", teeth=20, bore=20, belt_width=20)
        )
    ] == ["drives.min_teeth"]


def test_chain_odd_pitches_warning():
    ch = D.RollerChain(links=61)
    assert ch.offset_link
    assert [i["code"] for i in warnings_of(ch)] == ["drives.odd_pitches"]
    assert warnings_of(D.RollerChain(links=60)) == []


def test_sheave_min_diameter_warning():
    assert [
        i["code"]
        for i in warnings_of(D.VSheave(section="SPA", datum_diameter=80, bore=16))
    ] == ["drives.min_diameter"]


# -- interfaces / connect ------------------------------------------------------


def test_pulley_on_keyed_shaft_with_key():
    a = Assembly()
    shaft = D.KeyedShaft(
        diameter=14, length=80, keyseats="40", keyseat_length=20, grooves=""
    )
    pul = D.SyncPulley(
        profile="HTD5M", teeth=30, bore=14, belt_width=15, bore_type="keyed+set_screw"
    )
    key = D.ParallelKey(shaft_diameter=14, length=20)
    a.ground(shaft)
    a.connect(pul.interface("axis"), shaft.interface("axis"), offset=30)
    a.connect(key.interface("bottom"), shaft.interface("keyseat_0"))
    assert [i for i in a.check() if i["severity"] == "error"] == []
    leaves = {lf.path: lf for lf in _walk(a)[0]}
    k = leaves["parallel_key"]
    # the key's underside sits on the keyseat floor (x = r - t1), its top inside the hub keyway
    floor = 7.0 - 3.0
    assert k.translation[0] == pytest.approx(floor, abs=1e-6)
    assert (k.rotation @ [0, 0, 1])[0] == pytest.approx(1.0)


def test_belt_does_not_fit_other_profile():
    a = Assembly()
    pul = D.SyncPulley(profile="HTD5M", teeth=30, bore=8, belt_width=15)
    belt = D.SyncBelt()
    a.ground(pul)
    with pytest.raises(IncompatibleInterfaces):
        a.connect(belt.interface("datum"), pul.interface("pitch_plane"))


@pytest.mark.parametrize(
    "cls,deg", [(D.JawCoupling, 60.0), (D.OldhamCoupling, 90.0), (D.DiscCoupling, 90.0)]
)
def test_coupling_halves_clock(cls, deg):
    c = cls()
    leaves = {lf.path: lf for lf in _walk(c)[0]}
    x = leaves["hub_b"].rotation @ [1.0, 0.0, 0.0]
    z = leaves["hub_b"].rotation @ [0.0, 0.0, 1.0]
    assert abs(math.degrees(math.atan2(x[1], x[0]))) == pytest.approx(deg, abs=1e-6)
    assert z[2] == pytest.approx(-1.0)
    assert leaves["hub_b"].translation[2] == pytest.approx(c.length)
    assert set(c.misalignment) == {"angular_deg", "parallel_mm", "axial_mm"}


# -- calculators -----------------------------------------------------------------


def test_calculator_round_trips():
    L = calc.belt_length(40, 80, 150)
    assert calc.center_distance_for_belt(L, 40, 80) == pytest.approx(150, abs=1e-6)
    lp = calc.chain_length_pitches(15, 30, 300, 12.7)
    assert calc.chain_center_distance(lp, 15, 30, 12.7) == pytest.approx(300, abs=1e-9)
    ld = calc.vbelt_datum_length(100, 200, 400)
    assert ld == pytest.approx(2 * 400 + math.pi * 150 + 100**2 / 1600)
    assert calc.vbelt_center_distance(ld, 100, 200) == pytest.approx(400, abs=1e-9)
    assert calc.teeth_in_mesh(20, 180) == 10
    assert calc.wrap_angle(20, 20, 100) == pytest.approx(180)
    assert calc.sprocket_pitch_diameter(12.7, 15) == pytest.approx(
        12.7 / math.sin(math.pi / 15)
    )
    assert (
        calc.vbelt_groove_angle("SPZ", 80) == 34
        and calc.vbelt_groove_angle("SPZ", 81) == 38
    )
    rep = calc.drive_report(20, 60, speed_rpm=600, torque_nm=0.5, efficiency=1.0)
    assert (
        rep["ratio"] == 3
        and rep["output_rpm"] == 200
        and rep["output_torque_nm"] == pytest.approx(1.5)
    )
    with pytest.raises(D.BeltLengthError):
        calc.center_distance_for_belt(100, 40, 80)


# -- assemblies ----------------------------------------------------------------


def test_motor_belt_drive_tensioner_fits_belt_exactly():
    d = D.MotorBeltDrive()
    assert d.belt.path.length == pytest.approx(d.belt.teeth * 2.0, abs=1e-6)
    r = d.report_data
    assert r["ratio"] == 3 and r["output_torque_nm"] == pytest.approx(0.4 * 3 * 0.98)
    assert r["teeth_in_mesh_driver"] >= 6
    issues = d.check()
    assert [i for i in issues if i["severity"] in ("warning", "error")] == []
    assert any(i["code"] == "drives.report" for i in issues)
    leaves = {lf.path: lf for lf in _walk(d)[0]}
    # belt mid-plane = both pulleys' pitch planes; driven pulley at the centre distance
    zb = leaves["belt"].translation[2]
    p2 = leaves["driven_pulley"]
    assert p2.translation[0] == pytest.approx(d.center_distance)
    assert p2.translation[2] + sum(d.driven_pulley.band) / 2 == pytest.approx(zb)
    assert d.report().title.startswith("GT2-2M belt drive")


def test_chain_drive_pair():
    d = D.ChainDrivePair()
    assert d.report_data["links"] == 60
    assert d.report_data["chain_speed_m_s"] == pytest.approx(15 * 12.7 * 300 / 60000)
    assert [i for i in d.check() if i["severity"] in ("warning", "error")] == []
    odd = D.ChainDrivePair(links=61)
    assert "drives.odd_pitches" in [i["code"] for i in odd.check()]


def test_gt2_xy_belt_path():
    d = D.GT2XYBeltPath()
    r = d.report_data
    assert r["travel_per_rev_mm"] == 40 and r["steps_per_mm"] == 80
    assert r["teeth_in_mesh_motor"] >= 6
    assert d.belt.path.length == pytest.approx(r["belt_teeth"] * 2.0, abs=1e-6)
    assert [i for i in d.check() if i["severity"] in ("warning", "error")] == []
    leaves = {lf.path: lf for lf in _walk(d)[0]}
    lo = np.vstack([b.corners() for b in leaves["belt"].world_boxes]).min(0)
    hi = np.vstack([b.corners() for b in leaves["belt"].world_boxes]).max(0)
    # the belt wraps the 300 x 200 idler rectangle
    assert lo[0] < -6 and hi[0] > 306 and hi[1] > 206


# -- BOM -------------------------------------------------------------------------


def test_bom_contract():
    p = D.SyncPulley()
    b = p.__bom__()
    assert b["designation"] == "GT2-2M 20T pulley, bore 5"
    assert b["material"] == "aluminium" and b["mass_kg"] == pytest.approx(
        D.nominal_volume(p) * 2.7e-6, rel=1e-3
    )
    c = D.JawCoupling()
    assert c.hub_a.__bom__()["designation"].startswith("L070 jaw hub")
    assert D.RigidCoupling().__bom__()["extra"]["misalignment"]["angular_deg"] == 0.0
