---
name: cadbuildr-drives
description: Power transmission with cadbuildr.drives — timing pulleys and toothed belts (GT2 2/3/5 mm, HTD 3M/5M/8M, T2.5/T5/T10, MXL/XL/L) with real tooth profiles, ISO 606 sprockets and roller chains of real links, V-belt sheaves (SPZ/SPA/A/B/C), couplings (rigid, jaw/spider, bellows, Oldham, disc), keyed shafts with DIN 6885 keys and DIN 471 grooves, clamp collars, motor belt drives and chain drives with ratio/torque reports, and calculators (belt length <-> centre distance, teeth in mesh, chain pitches, V-belt length).
---

# cadbuildr-drives

Use it whenever something is **driven by a belt, a chain or a coupling**.
Never draw a pulley as a cylinder, never hand-place a belt, never guess a
centre distance: the library builds the standard's tooth forms, solves the
centre distance (or tensioner) for an exact belt / chain, and checks teeth in
mesh. Needs `cadbuildr-foundation`, `cadbuildr-stdlib`.

```python
from cadbuildr.foundation import show
from cadbuildr.drives import MotorBeltDrive

drive = MotorBeltDrive(profile="GT2-2M", motor="NEMA17", teeth_driver=20, teeth_driven=60, center_distance=120)
print(drive.report().data)       # ratio, output rpm / torque, belt teeth, teeth in mesh, wrap
print([i for i in drive.check() if i["severity"] != "info"])   # [] = good drive
show(drive)
```

## Timing belts

```python
from cadbuildr.drives import SyncPulley, BeltIdler, SyncBelt, SYNC_PROFILES

SyncPulley(profile="GT2-2M", teeth=20, bore=5, belt_width=6)                 # set screws (default)
SyncPulley(profile="HTD5M", teeth=30, bore=14, belt_width=15, bore_type="keyed+set_screw")
SyncPulley(profile="T10", teeth=24, bore=20, belt_width=25, bore_type="keyed", flanges="none", hub_length=16)
BeltIdler(profile="GT2-2M", kind="smooth", outside_diameter=18, bore=5)   # back-side idler
SyncBelt(profile="GT2-2M", teeth_1=20, teeth_2=40, belt_teeth=158)       # C solved exactly
```

Profiles: `GT2-2M` (alias `GT2`), `GT2-3M`, `GT2-5M`, `HTD3M`, `HTD5M`, `HTD8M`
(aliases `3M`/`5M`/`8M`), `T2.5`, `T5`, `T10`, `MXL`, `XL`, `L`.
`bore_type`: `set_screw`, `keyed` (DIN 6885), `keyed+set_screw`, `pilot`.
`flanges`: `both`, `one`, `none`. Pulley attributes: `pitch_diameter`,
`outside_diameter`, `flange_diameter`, `band` (z of the toothed band),
`height`, `threads` (cosmetic thread data).

A belt on any path: `SyncBeltLoop(profile, wheels, belt_teeth, width)` with
`Wheel(x, y, r, side, teeth, name, driving=True)`; wheels in loop order
(counter-clockwise), `side=+1` inside the loop on the teeth, `-1` a back-side
idler (its `r` is `BeltIdler.path_radius`). Raises `BeltLengthError` when the
path is not `belt_teeth x pitch` long: move a wheel, or let
`MotorBeltDrive(tensioner=True)` place the tensioner. `belt.tooth_phase(j)`
is the angle to clock wheel `j` so a groove meets a belt tooth; `belt.mesh()`
lists wrap and teeth in mesh.

## Roller chain

```python
from cadbuildr.drives import Sprocket, RollerChain, ChainDrive
Sprocket(chain_number="40", teeth=15, hub_type="B", bore=15, bore_type="keyed+set_screw")
Sprocket(chain_number="25", teeth=15, hub_type="A", bore=6, bore_type="pilot")  # plate
RollerChain(chain_number="40", teeth_1=15, teeth_2=30, links=60)  # closes exactly; .center_distance
ChainDrive(chain_number="08B", teeth_1=17, teeth_2=25, links=70, bore_1=16, bore_2=20)
```

Chains: `25`, `35`, `40`, `50`, `60` (ANSI) and `06B`, `08B`, `10B` (ISO 606).
Odd `links` -> offset link + `drives.odd_pitches` warning.

## V-belts, couplings, shafts

```python
from cadbuildr.drives import VSheave, RigidCoupling, JawCoupling, BellowsCoupling, OldhamCoupling, DiscCoupling
from cadbuildr.drives import KeyedShaft, ParallelKey, ClampCollar
VSheave(section="SPA", datum_diameter=160, grooves=2, bore=28)    # 34 / 38 deg by diameter
JawCoupling(size="L070", bore_a=12, bore_b=14)                     # .misalignment, .rated_torque
RigidCoupling(size="20", bore_a=5, bore_b=8, style="clamp")
KeyedShaft(diameter=20, length=120, keyseats="20,100", grooves="40,80")
ParallelKey(shaft_diameter=20, length=30); ClampCollar(bore="10", pieces="two-piece")
```

## Mating (connect, never transforms)

```python
a.ground(shaft)
a.connect(pulley.interface("axis"), shaft.interface("axis"), offset=30, angle=0.0)   # Bore on Shaft
a.connect(key.interface("bottom"), shaft.interface("keyseat_0"))                     # KeyFace on Keyseat
a.connect(belt.interface("datum"), pulley.interface("pitch_plane"))                  # BeltDatum on PitchPlane
a.connect(coupling.interface("bore_a"), motor.interface("shaft"), offset=2)
```

A GT2 belt does not mate an HTD pulley (`IncompatibleInterfaces`).

## Calculators (`cadbuildr.drives.calc`)

`belt_length(d1, d2, C)`, `center_distance_for_belt(L, d1, d2)`,
`wrap_angle(d_small, d_large, C)`, `teeth_in_mesh(z, wrap_deg)`,
`sync_pitch_diameter(profile, z)`, `sprocket_pitch_diameter(p, z)`,
`chain_length_pitches(z1, z2, C, p)`, `chain_center_distance(Lp, z1, z2, p)`,
`vbelt_datum_length(d, D, C)`, `vbelt_center_distance(Ld, d, D)`,
`drive_report(z_driver, z_driven, speed_rpm=, torque_nm=, efficiency=)`.

## Checks

`check()` / `show_dag(...)["checks"]`: `drives.teeth_in_mesh` (< 6 on a
driving pulley), `drives.min_teeth` (per profile / sprocket < 9),
`drives.odd_pitches`, `drives.wrap` (chain < 120 deg), `drives.min_diameter`
(V-belt sheave), `drives.report` (info: the drive's numbers).

Errors (all `ValueError`): `UnknownSizeError`, `BoreError`,
`BeltLengthError`, `CenterDistanceError`, `DrivesError`.
