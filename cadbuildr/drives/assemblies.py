"""Drive assemblies and demos, built with ``ground`` + ``connect`` only.

* :class:`MotorBeltDrive` -- stdlib NEMA stepper, timing pulley on the
  motor shaft, driven pulley keyed on a :class:`KeyedShaft` (with its
  :class:`ParallelKey`), a closed belt and (optionally) a back-side
  tensioner idler placed so the belt's tooth count fits exactly.
* :class:`ChainDrive` -- two sprockets keyed on shafts and a roller chain at
  the centre distance where it closes exactly.
* :class:`GT2XYBeltPath` -- demo: a GT2 loop round four toothed corner
  idlers (one axis of an XY gantry) driven by a NEMA 17 through an omega
  (two guide idlers, 180 degrees of wrap); the motor slides to tension.
* :class:`ChainDrivePair` -- demo: #40 15T / 30T chain drive.

Each assembly reports ratio, speeds, torques, belt / chain data and teeth
in mesh (:meth:`report`, also as an ``info`` issue from ``__checks__``);
belts / chains / pulleys add their own warnings (teeth in mesh < 6, minimum
teeth, odd chain pitches), which ``check()`` collects.
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Optional

from cadbuildr.foundation import Assembly, StringParameter
from cadbuildr.foundation.checks import Report, issue
from cadbuildr.foundation.library import Num, OneOf, assembly
from cadbuildr.stdlib.actuators.stepper_motors.nema_stepper_part import StepperMotor

from ._geom import Wheel, WrapPath, solve_monotone
from .calc import belt_length, center_distance_for_belt, drive_report
from .chain import ChainLoop, Sprocket, chain_drive_geometry
from .errors import BeltLengthError, CenterDistanceError, DrivesError
from .shafts import KeyedShaft, ParallelKey
from .sync import PROFILES, BeltIdler, SyncBeltLoop, SyncPulley
from .tables import CHAINS, chain, din6885_for, sync_profile

__all__ = ["ChainDrive", "ChainDrivePair", "GT2XYBeltPath", "MotorBeltDrive"]

MOTORS = StepperMotor.TABLE


def _named(p, name: str):
    p.name = StringParameter(value=name)
    return p


class _Reporting:
    """``report()`` -> :class:`Report`; ``__checks__`` returns it as info."""

    def report(self) -> Report:
        return Report(title=self.report_title, data=dict(self.report_data))

    def __checks__(self):
        d = self.report_data
        msg = ", ".join(
            f"{k} {v:.4g}" if isinstance(v, float) else f"{k} {v}"
            for k, v in d.items()
            if not isinstance(v, (list, dict))
        )
        return [
            issue(
                "info",
                "drives.report",
                f"{self.report_title}: {msg}",
                delta={k: v for k, v in d.items() if not isinstance(v, (list, dict))},
            )
        ]


def _span_y(a: Wheel, b: Wheel, x: float) -> float:
    """Height at ``x`` of the span leaving ``a`` towards ``b`` (two-wheel loop)."""
    path = WrapPath([a, b])
    ox, oy = path.origin  # path coordinates have wheel ``a`` at the origin
    p0, q0, _, _ = path.tangents[0]
    t = (x - ox - p0[0]) / (q0[0] - p0[0])
    return oy + p0[1] + t * (q0[1] - p0[1])


def _tensioner_y(
    wheels_fn, length: float, y_touch: float, direction: float, travel: float
) -> float:
    """Position (along ``direction`` from ``y_touch``, where the idler just
    touches the span) of a back-side idler that makes the path exactly
    ``length``: march in 0.25 mm steps until the path is long enough, then
    bisect inside that step."""

    def f(y):
        return WrapPath(wheels_fn(y)).length - length

    y0 = y_touch
    if f(y0) > 0:
        raise BeltLengthError(
            "belt too short: even an untouched tensioner makes the path longer"
        )
    step = 0.25 * direction
    y1 = y0
    while abs(y1 - y_touch) < travel:
        y1 = y0 + step
        if f(y1) >= 0:
            return solve_monotone(f, min(y0, y1), max(y0, y1), "tensioner position")
        y0 = y1
    raise BeltLengthError(
        f"tensioner would travel more than {travel:g} mm: change the belt tooth count"
    )


@assembly(
    category="Drive assemblies",
    name="Motor belt drive",
    standard="timing belt drive (GT2 / HTD / T / MXL-XL-L)",
    description="NEMA stepper with a timing pulley, a driven pulley keyed on a shaft, a closed belt and a back-side tensioner placed so the belt's tooth count fits exactly; ratio / torque report and teeth-in-mesh checks.",
    configurations={
        "GT2 20T -> 60T, NEMA 17": dict(
            profile="GT2-2M", teeth_driver=20, teeth_driven=60, center_distance=120
        ),
        "GT2 16T -> 40T, no tensioner": dict(
            profile="GT2-2M",
            teeth_driver=16,
            teeth_driven=40,
            center_distance=100,
            tensioner=False,
        ),
        "HTD 5M 18T -> 36T, NEMA 23": dict(
            profile="HTD5M",
            motor="NEMA23",
            teeth_driver=18,
            teeth_driven=36,
            center_distance=150,
            belt_width=15,
            driven_bore=14,
        ),
        "T5 20T -> 30T": dict(
            profile="T5",
            teeth_driver=20,
            teeth_driven=30,
            center_distance=130,
            belt_width=10,
            driven_bore=10,
        ),
    },
)
class MotorBeltDrive(_Reporting, Assembly):
    """Motor + pulley pair + belt (+ tensioner).

    The motor is grounded at the origin (shaft up +Z); the driven shaft
    stands at ``(center_distance, 0)``. Without a tensioner the belt tooth
    count is the nearest to ``center_distance`` and the centre distance is
    solved exactly; with one, the belt has a few teeth more and the
    tensioner (a smooth idler on the belt back, mid top span) is lowered
    until the path length is exactly the belt's pitch length.

    Args:
        profile: belt profile.
        motor: NEMA frame (stdlib StepperMotor).
        teeth_driver: motor pulley teeth.
        teeth_driven: driven pulley teeth.
        center_distance: nominal centre distance.
        belt_width: belt width.
        driven_bore: driven shaft diameter (keyed, DIN 6885).
        tensioner: add a back-side tensioner idler.
        speed_rpm: motor speed for the report.
        torque_nm: motor torque for the report.
    """

    def __init__(
        self,
        profile: OneOf[PROFILES] = "GT2-2M",
        motor: OneOf[MOTORS] = "NEMA17",
        teeth_driver: Num(min=10, max=80, step=1, integer=True, unit=None) = 20,
        teeth_driven: Num(min=10, max=150, step=1, integer=True, unit=None) = 60,
        center_distance: Num(min=30, max=2000, step=1) = 120,
        belt_width: Num(min=3, max=100, step=0.1) = 6,
        driven_bore: Num(min=6.5, max=58, step=0.5) = 8,
        tensioner: bool = True,
        speed_rpm: Num(min=1, max=10000, step=1, unit="rpm") = 600,
        torque_nm: Num(min=0.01, max=100, step=0.01, unit="Nm") = 0.4,
    ):
        prof = sync_profile(profile)
        z1, z2 = int(teeth_driver), int(teeth_driven)
        p = prof.pitch
        d1, d2 = z1 * p / math.pi, z2 * p / math.pi
        mot = _named(StepperMotor(frame=motor), "motor")
        self.ground(mot)
        shaft_d = MOTORS[motor]["shaft_d"]
        pul1 = _named(
            SyncPulley(
                profile=prof.name,
                teeth=z1,
                belt_width=belt_width,
                bore=shaft_d,
                bore_type="set_screw",
            ),
            "motor_pulley",
        )
        self.connect(pul1.interface("axis"), mot.interface("shaft"), offset=2.0)
        body = MOTORS[motor]["body"]
        if float(center_distance) < (d2 / 2 + prof.flange_height + body / 2 + 2):
            raise CenterDistanceError(
                f"driven pulley ({d2:.1f} mm) hits the motor at {float(center_distance):g} mm: increase center_distance"
            )
        # belt plane height (world z) from the motor pulley
        z_belt = (
            mot.anchor("shaft").frame.position[2]
            + 2.0
            + (pul1.band[0] + pul1.band[1]) / 2
        )
        c_nom = float(center_distance)
        L_open = belt_length(d1, d2, c_nom)
        tens = None
        if tensioner:
            n = int(math.ceil(L_open / p + 0.25))
            idler = BeltIdler(
                profile=prof.name,
                kind="smooth",
                outside_diameter=max(12.0, round(0.5 * d1)),
                belt_width=belt_width,
                bore=5,
            )
            r_path = idler.path_radius
            c = c_nom
            r1, r2 = d1 / 2, d2 / 2

            def wheels(y):
                return [
                    Wheel(0.0, 0.0, r1, 1, z1, "motor_pulley"),
                    Wheel(c, 0.0, r2, 1, z2, "driven_pulley"),
                    Wheel(c / 2, y, r_path, -1, None, "tensioner", driving=False),
                ]

            ws2 = wheels(0.0)
            y_touch = (
                _span_y(ws2[1], ws2[0], c / 2) + r_path
            )  # idler just on the top span
            y = _tensioner_y(wheels, n * p, y_touch, -1.0, 0.8 * (r1 + r2))
            ws = wheels(y)
            tens = _named(idler, "tensioner")
            self.ground(
                tens, at=(c / 2, y, z_belt - (idler.band[0] + idler.band[1]) / 2)
            )
        else:
            n = int(round(L_open / p))
            c = center_distance_for_belt(n * p, d1, d2)
            ws = [
                Wheel(0.0, 0.0, d1 / 2, 1, z1, "motor_pulley"),
                Wheel(c, 0.0, d2 / 2, 1, z2, "driven_pulley"),
            ]
        belt = _named(SyncBeltLoop(prof.name, ws, n, float(belt_width)), "belt")
        # driven side: keyed shaft (rotated to the belt tooth phase), key, pulley
        phase = belt.tooth_phase(1)
        bore = float(driven_bore)
        hub_len = max(8.0, 0.8 * bore)
        pul2 = SyncPulley(
            profile=prof.name,
            teeth=z2,
            belt_width=belt_width,
            bore=bore,
            bore_type="keyed+set_screw",
            hub_length=hub_len,
        )
        _named(pul2, "driven_pulley")
        k = din6885_for(bore)
        z_p2 = z_belt - (pul2.band[0] + pul2.band[1]) / 2  # pulley bottom (world z)
        shaft_len = pul2.height + 40.0
        z_shaft0 = z_p2 - 20.0
        key_len = max(k["b"] * 2, round(pul2.height - 2))
        shaft = _named(
            KeyedShaft(
                diameter=bore,
                length=shaft_len,
                keyseats=f"{20.0 + pul2.height / 2:g}",
                keyseat_length=key_len,
                grooves="",
            ),
            "driven_shaft",
        )
        self.ground(shaft, at=(c, 0.0, z_shaft0), rot_deg=math.degrees(phase))
        self.connect(pul2.interface("axis"), shaft.interface("axis"), offset=20.0)
        key = _named(ParallelKey(shaft_diameter=bore, length=key_len), "key")
        self.connect(key.interface("bottom"), shaft.interface("keyseat_0"))
        self.connect(belt.interface("datum"), pul1.interface("pitch_plane"))
        self.motor, self.motor_pulley, self.driven_pulley, self.belt = (
            mot,
            pul1,
            pul2,
            belt,
        )
        self.driven_shaft, self.key, self.tensioner = shaft, key, tens
        self.center_distance = c
        rep = drive_report(
            z1,
            z2,
            speed_rpm=float(speed_rpm),
            torque_nm=float(torque_nm),
            pitch_d_driver=d1,
        )
        mesh = belt.mesh()
        rep.update(
            {
                "profile": prof.name,
                "belt_teeth": n,
                "belt_pitch_length_mm": n * p,
                "center_distance_mm": c,
                "teeth_in_mesh_driver": mesh[0]["teeth_in_mesh"],
                "wrap_driver_deg": mesh[0]["wrap_deg"],
                "mesh": mesh,
            }
        )
        self.report_title = f"{prof.name} belt drive {z1}T -> {z2}T"
        self.report_data = rep


@assembly(
    category="Drive assemblies",
    name="Chain drive",
    standard="ISO 606 / ANSI B29.1 roller chain drive",
    description="Two sprockets keyed on shafts (DIN 6885 keys) and a closed roller chain at the centre distance where it closes exactly; ratio / torque / chain-speed report, odd-pitch and wrap checks.",
    configurations={
        "#40 15T -> 30T, 60 pitches": dict(
            chain_number="40", teeth_1=15, teeth_2=30, links=60
        ),
        "08B 17T -> 25T, 70 pitches": dict(
            chain_number="08B", teeth_1=17, teeth_2=25, links=70, bore_1=16, bore_2=20
        ),
        "#25 12T -> 36T, 90 pitches": dict(
            chain_number="25", teeth_1=12, teeth_2=36, links=90, bore_1=8, bore_2=12
        ),
    },
)
class ChainDrive(_Reporting, Assembly):
    """Chain drive in the XY plane: shaft 1 at the origin, shaft 2 on +X.

    Args:
        chain_number: chain (#25..#60, 06B..10B).
        teeth_1: driver sprocket teeth.
        teeth_2: driven sprocket teeth.
        links: chain length in pitches.
        bore_1: driver shaft diameter.
        bore_2: driven shaft diameter.
        speed_rpm: driver speed for the report.
        torque_nm: driver torque for the report.
    """

    def __init__(
        self,
        chain_number: OneOf[CHAINS] = "40",
        teeth_1: Num(min=9, max=120, step=1, integer=True, unit=None) = 15,
        teeth_2: Num(min=9, max=120, step=1, integer=True, unit=None) = 30,
        links: Num(min=20, max=400, step=1, integer=True, unit=None) = 60,
        bore_1: Num(min=6.5, max=58, step=0.5) = 15,
        bore_2: Num(min=6.5, max=58, step=0.5) = 20,
        speed_rpm: Num(min=1, max=5000, step=1, unit="rpm") = 300,
        torque_nm: Num(min=0.1, max=2000, step=0.1, unit="Nm") = 20,
    ):
        cs = chain(chain_number)
        z1, z2, n = int(teeth_1), int(teeth_2), int(links)
        cd, c0 = chain_drive_geometry(cs.name, z1, z2, n)
        spr = []
        shafts = []
        for i, (z, bore) in enumerate(((z1, float(bore_1)), (z2, float(bore_2)))):
            s = _named(
                Sprocket(
                    chain_number=cs.name,
                    teeth=z,
                    hub_type="B",
                    bore=bore,
                    bore_type="keyed+set_screw",
                    hub_length=max(10.0, 0.8 * bore),
                ),
                f"sprocket_{i + 1}",
            )
            spr.append(s)
        tip = max(s.tip_diameter for s in spr)
        if cd < (spr[0].tip_diameter + spr[1].tip_diameter) / 2 + 2:
            raise CenterDistanceError(
                f"sprockets overlap at {cd:.1f} mm: use more links"
            )
        r1, r2 = spr[0].pitch_diameter / 2, spr[1].pitch_diameter / 2
        ws = [
            Wheel(0.0, 0.0, r1, 1, z1, "sprocket_1"),
            Wheel(cd, 0.0, r2, 1, z2, "sprocket_2"),
        ]
        path = WrapPath(ws)
        g = 2 * math.pi / z1
        s0 = (math.ceil(path.arcs[0][0] / g - 1e-9) * g - path.arcs[0][0]) * r1
        loop = _named(ChainLoop(cs.name, ws, n, s_start=s0), "chain")
        # phase of sprocket 2: a roller in a seat
        w2 = ws[1]
        phase = 0.0
        for x, y in loop.roller_centres:
            if abs(math.hypot(x - w2.x, y - w2.y) - w2.r) < 1e-3:
                phase = math.atan2(y - w2.y, x - w2.x) % (2 * math.pi / z2)
                break
        z_off = 20.0
        for i, (s, x, ph) in enumerate(((spr[0], 0.0, 0.0), (spr[1], cd, phase))):
            bore = s.bore
            k = din6885_for(bore)
            key_len = max(2 * k["b"], round(s.height - 2))
            sh = _named(
                KeyedShaft(
                    diameter=bore,
                    length=s.height + 40.0,
                    keyseats=f"{z_off + s.height / 2:g}",
                    keyseat_length=key_len,
                    grooves="",
                ),
                f"shaft_{i + 1}",
            )
            if i == 0:
                self.ground(sh)
            else:
                self.ground(sh, at=(x, 0.0, 0.0), rot_deg=math.degrees(ph))
            self.connect(s.interface("axis"), sh.interface("axis"), offset=z_off)
            key = _named(
                ParallelKey(shaft_diameter=bore, length=key_len), f"key_{i + 1}"
            )
            self.connect(key.interface("bottom"), sh.interface("keyseat_0"))
            shafts.append(sh)
        self.connect(loop.interface("datum"), spr[0].interface("pitch_plane"))
        self.sprockets, self.shafts, self.chain = spr, shafts, loop
        self.center_distance = cd
        rep = drive_report(
            z1,
            z2,
            speed_rpm=float(speed_rpm),
            torque_nm=float(torque_nm),
            efficiency=0.97,
            pitch_d_driver=spr[0].pitch_diameter,
        )
        rep["chain_speed_m_s"] = z1 * cs.p * float(speed_rpm) / 60000.0
        rep.update(
            {
                "chain": cs.name,
                "links": n,
                "chain_length_mm": n * cs.p,
                "center_distance_mm": cd,
                "center_distance_formula_mm": c0,
                "teeth_in_mesh_driver": loop.mesh()[0]["teeth_in_mesh"],
                "mesh": loop.mesh(),
            }
        )
        del tip
        self.report_title = f"#{cs.name} chain drive {z1}T -> {z2}T"
        self.report_data = rep


@assembly(
    category="Demos",
    name="Chain drive pair (#40 15T / 30T)",
    description="Demo: #40 roller chain on 15T and 30T sprockets keyed on 15 / 20 mm shafts, 60 pitches.",
)
class ChainDrivePair(ChainDrive):
    """Demo chain drive. Args:
    links: chain length in pitches (try 61 for the offset-link warning).
    """

    def __init__(
        self, links: Num(min=50, max=120, step=1, integer=True, unit=None) = 60
    ):
        super().__init__(
            chain_number="40",
            teeth_1=15,
            teeth_2=30,
            links=int(links),
            bore_1=15,
            bore_2=20,
        )


@assembly(
    category="Demos",
    name="GT2 XY belt path",
    standard="GT2 2 mm",
    description="Demo: one axis of an XY gantry -- a GT2 belt round four toothed corner idlers, driven by a NEMA 17 through an omega (two guide idlers); the motor slides so the 2 mm-pitch belt fits exactly; travel per motor turn and steps / mm in the report.",
    configurations={
        "300 x 200": dict(width=300, depth=200),
        "400 x 300": dict(width=400, depth=300),
    },
)
class GT2XYBeltPath(_Reporting, Assembly):
    """A rectangular GT2 loop round four toothed corner idlers. Under the
    bottom span an omega -- two smooth guide idlers on the belt back and
    the NEMA 17 pulley between and below them -- gives the motor 180
    degrees of wrap. The motor slides along -Y to tension the belt (a
    slotted mount): its drop is solved so the 2 mm-pitch belt fits exactly.
    The loop is closed for the model; a real gantry belt is cut and clamped
    to the carriage.

    Args:
        width: idler spacing along X.
        depth: idler spacing along Y.
        motor_teeth: motor pulley teeth.
        idler_teeth: corner idler teeth.
        microsteps: driver microstepping (steps / mm in the report).
    """

    def __init__(
        self,
        width: Num(min=100, max=1500, step=1) = 300,
        depth: Num(min=80, max=1500, step=1) = 200,
        motor_teeth: Num(min=16, max=40, step=1, integer=True, unit=None) = 20,
        idler_teeth: Num(min=12, max=40, step=1, integer=True, unit=None) = 20,
        microsteps: Num(min=1, max=256, step=1, integer=True, unit=None) = 16,
    ):
        prof = sync_profile("GT2-2M")
        p = prof.pitch
        W, H = float(width), float(depth)
        zm, zi = int(motor_teeth), int(idler_teeth)
        rm, ri = zm * p / (2 * math.pi), zi * p / (2 * math.pi)
        corners = [(W, 0.0), (W, H), (0.0, H), (0.0, 0.0)]
        guide = BeltIdler(
            profile="GT2-2M", kind="smooth", outside_diameter=12, belt_width=6, bore=4
        )
        rg = guide.path_radius
        xa, xb = W / 2 - rm - rg, W / 2 + rm + rg
        yg = -ri - rg  # guide idlers just under the bottom span line

        def wheels(h):
            # CCW loop with an omega under the bottom span: motor (W/2, -h)
            # -> guide B -> corners -> guide A
            return (
                [
                    Wheel(W / 2, -h, rm, 1, zm, "motor_pulley"),
                    Wheel(xb, yg, rg, -1, None, "guide_b", driving=False),
                ]
                + [
                    Wheel(x, y, ri, 1, zi, f"idler_{i + 1}", driving=False)
                    for i, (x, y) in enumerate(corners)
                ]
                + [Wheel(xa, yg, rg, -1, None, "guide_a", driving=False)]
            )

        h0 = ri + 2 * rg + rm + 10.0
        n = int(math.ceil(WrapPath(wheels(h0)).length / p))
        h = _tensioner_y(wheels, n * p, h0, 1.0, 30.0)
        ws = wheels(h)
        belt = _named(SyncBeltLoop("GT2-2M", ws, n, 6.0), "belt")
        mot = _named(StepperMotor(frame="NEMA17"), "motor")
        self.ground(mot, at=(W / 2, -h, 0.0))
        pul = _named(
            SyncPulley(profile="GT2-2M", teeth=zm, belt_width=6, bore=5), "motor_pulley"
        )
        self.connect(pul.interface("axis"), mot.interface("shaft"), offset=2.0)
        z_belt = (
            mot.anchor("shaft").frame.position[2]
            + 2.0
            + (pul.band[0] + pul.band[1]) / 2
        )
        self.connect(belt.interface("datum"), pul.interface("pitch_plane"))
        idlers = []
        for i, (x, y) in enumerate(corners):
            idl = _named(
                BeltIdler(
                    profile="GT2-2M", kind="toothed", teeth=zi, belt_width=6, bore=5
                ),
                f"idler_{i + 1}",
            )
            ph = belt.tooth_phase(2 + i)
            self.ground(
                idl,
                at=(x, y, z_belt - (idl.band[0] + idl.band[1]) / 2),
                rot_deg=math.degrees(ph),
            )
            idlers.append(idl)
        guides = []
        for nm, x in (("guide_a", xa), ("guide_b", xb)):
            g = (
                guide
                if nm == "guide_a"
                else BeltIdler(
                    profile="GT2-2M",
                    kind="smooth",
                    outside_diameter=12,
                    belt_width=6,
                    bore=4,
                )
            )
            self.ground(_named(g, nm), at=(x, yg, z_belt - (g.band[0] + g.band[1]) / 2))
            guides.append(g)
        self.guides = guides
        self.motor, self.motor_pulley, self.belt, self.idlers = mot, pul, belt, idlers
        travel = zm * p
        self.report_title = f"GT2 XY belt path {W:g} x {H:g}"
        self.report_data = {
            "belt_teeth": n,
            "belt_pitch_length_mm": n * p,
            "travel_per_rev_mm": travel,
            "steps_per_mm": 200 * int(microsteps) / travel,
            "teeth_in_mesh_motor": belt.mesh()[0]["teeth_in_mesh"],
            "wrap_motor_deg": belt.mesh()[0]["wrap_deg"],
            "motor_drop_mm": h,
            "mesh": belt.mesh(),
        }
