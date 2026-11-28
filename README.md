# cadbuildr-drives

## Summary

Power transmission as a CADbuildr library (`pip install cadbuildr-drives`,
`import cadbuildr.drives`, library id `drives`): timing belts and pulleys,
roller chain and sprockets, V-belt sheaves, couplings, keyed shafts and
collars, whole drives, and the calculators behind them. Every part is built
from its standard's geometry, every option builds, bad inputs raise named
errors, and drives report ratio, torque and teeth in mesh.

| Family | Items | Standard / source |
|---|---|---|
| Synchronous belts | `SyncPulley`, `BeltIdler`, `SyncBelt` (`SyncBeltLoop` for any path) | GT2 2/3/5 mm (Gates PowerGrip GT2), HTD 3M/5M/8M (ISO 13050 H, Gates HTD), T2.5/T5/T10 (DIN 7721), MXL/XL/L (ISO 5296 belts, ISO 5294 pulleys) |
| Roller chain | `Sprocket` (hub type A / B), `RollerChain` (`ChainLoop`) | ANSI B29.1 #25, #35, #40, #50, #60; ISO 606 06B, 08B, 10B; ISO 606 tooth form |
| V-belts | `VSheave` | ISO 4184 A/B/C, DIN 7753 SPZ/SPA; grooves ISO 4183 / DIN 2211 |
| Couplings | `RigidCoupling`, `JawCoupling` (+ `JawHub`, `JawSpider`), `BellowsCoupling`, `OldhamCoupling` (+ hub / disc), `DiscCoupling` (+ hub / pack) | Lovejoy L-type sizes; servo-coupling sizes typical of Ruland / MISUMI (Estimated) |
| Shafts | `KeyedShaft`, `ParallelKey`, `ClampCollar` (clamp, one / two piece) | DIN 6885-1 keys, DIN 471 grooves, ISO 4762 screw seats |
| Drives | `MotorBeltDrive`, `ChainDrive`; demos `GT2XYBeltPath`, `ChainDrivePair` | stdlib NEMA steppers |

- **Real geometry.** Pulley grooves are the profile's section (ISO 5294
  Table 2 straight-sided grooves with their radii for MXL / XL / L;
  round-bottomed grooves for HTD / GT2) on the outside diameter
  `z p / pi - 2 PLD`. Belts are closed loops of real teeth laid on the pitch
  path around 2+ wheels (pulleys inside the loop, back-side idlers outside).
  Sprockets carry the ISO 606 seating and flank arcs, tip diameter and tooth
  width. Chains are real links: inner / outer plates, rollers, pin heads,
  with rollers at chord = pitch round the sprockets. Hollow parts are hollow
  (bellows, collars, every bore), bores are chamfered, keyways and
  set screws are cut.
- **Exact lengths.** `SyncBelt` solves the centre distance for a tooth count
  (GT2 200T on 20T + 20T is exactly 400 mm at C = 180 mm); `RollerChain`
  solves the centre distance where the chain closes exactly (within a few
  microns of the ISO 10823 formula); assemblies place a tensioner (or slide
  the motor) so the belt's pitch length fits exactly.
- **Checks.** `__checks__` on belts (teeth in mesh below 6 on a driving
  pulley), pulleys / sprockets (minimum teeth per profile), chains (odd
  pitch count needs an offset link; wrap < 120 deg), sheaves (below the
  section's minimum diameter), and drive assemblies (an `info` report).
- **Mating.** Hubs carry foundation `Bore` (on `Shaft`: slide with
  `offset`, clock with `angle`); shafts `Shaft` / `ShaftEnd` / `Keyseat`;
  keys `KeyFace`; belts and chains wrap their first wheel through
  `BeltDatum` <-> `PitchPlane` (same system and profile only); coupling
  pieces meet on `CouplingFace` / `CouplingSeat` with clock symmetry.
- **BOM.** Every part has `__bom__()` (designation, standard, material,
  nominal volume and mass).

```python
from cadbuildr.foundation import show
from cadbuildr.drives import MotorBeltDrive, calc

drive = MotorBeltDrive(profile="GT2-2M", teeth_driver=20, teeth_driven=60, center_distance=120)
print(drive.report().data["output_torque_nm"], drive.check())
show(drive)

calc.center_distance_for_belt(400, 12.73, 25.46)   # GT2 200T on 20T + 40T
calc.chain_length_pitches(15, 30, 250, 12.7)       # #40 chain
```

```bash
python -m cadbuildr.foundation.library manifest cadbuildr.drives
echo '{"item": "drives:SyncPulley", "inputs": {"profile": "HTD5M", "teeth": 30, "bore": 14}}' | python -m cadbuildr.foundation.library eval
```

Agent recipes: [`SKILL.md`](SKILL.md) (mirror:
`threepointo/skills/libraries/cadbuildr_drives.md`). Content plan:
`docs/specs/plan_library-content_00003/packages/drives.md`.

### Simplifications that remain

| Simplification | Why | What would fix it |
|---|---|---|
| Pulley grooves are the nominal section wrapped on the OD, not the per-diameter generated involute (ISO 5294 / ISO 13050 define the flank by the generating rack). | No polygon boolean in the library to sweep the rack envelope. | A rack-envelope generator (numeric min-radius envelope) per tooth count. |
| T-series groove widths / depths / angle, HTD / GT2 tooth widths and radii, GT2 3 / 5 mm tip radii are Estimated (see `tables.py`). | DIN 7721-2, ISO 13050 H / R tables are paywalled; values come from datasheets and scaling. | Check against the purchased standards / Gates drawings. |
| Set-screw and clamp-screw threads are cosmetic (tap-drill hole + `ScrewHole(thread=True)`, major / minor diameters in `part.threads`). | Helical internal threads are slow to render and add nothing to fit. | Foundation cosmetic-thread op (thread annotation on a hole face). |
| Chains are solid where the assembled chain is solid (pins / bushings merged into plates and rollers); plate waist 0.86 h and pin-head height are Estimated. | One part per chain keeps a 100-link chain at ~8 operations. | Separate link parts once foundation has fast component patterns along a path. |
| Sprocket tooth side relief is a straight bevel, not the ISO 606 rx = p arc. | Lathe profile with straight edges only. | Arc edges in the lathe profile (CompactPolygon lowering is slow today). |
| No V-belt loop part (sheaves and formulas only). | The trapezoid section must sweep round the sheaves; Sweep along a closed planar path is not used by any library yet. | Partial `Lathe` arcs + straight extrusions per span, verified in the kernel. |
| Coupling dimensions other than Lovejoy OD / length / max bore are typical catalogue values (Estimated). | No standard covers servo couplings. | Vendor-specific tables (Ruland, MISUMI) as presets. |
| Volumes are nominal (computed from the operations), not kernel-measured. | No kernel in the Python test environment. | Kernel-side volume / bbox checks in the QA bridge. |

## Tags

cad, python, library, power-transmission, timing-belt, pulley, gt2, htd, sprocket, roller-chain, v-belt, coupling, shaft, keyway

## Status

yellow

## Guidelines

- Every dimension comes from a cited standard or datasheet in the table's
  comment or the part docstring; anything else is listed as `Estimated`.
- Parts are placed with `ground` / `connect` on interfaces, never with
  transforms; belts and chains attach to their first wheel's `PitchPlane`.
- Every documented option builds and every bad input raises a named error
  (`UnknownSizeError`, `BoreError`, `BeltLengthError`,
  `CenterDistanceError`, `DrivesError`, all `ValueError`s).
- Long outlines are drawn as many small closed cells in one `Extrusion`
  (foundation's `Polygon.from_points` is quadratic in points per sketch).
- Additive solids stay disjoint and cuts stay inside material so
  `nominal_volume()` (BOM mass, tests) is exact; known overlaps are added
  back in `volume_correction`.
- The package is self-contained (no monorepo-only imports) so it can move to
  its own repository as-is.

## Dependencies

### Upstream

- `cadbuildr-foundation` (library configurables, interfaces, anchors, checks)
- `cadbuildr-stdlib` (`StepperMotor` in the drive assemblies)

### Downstream

- None yet (planned: mechanisms `BeltDrive` on `SyncPulley`, robotics
  joints, gantry projects).
