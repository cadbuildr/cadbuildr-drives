# Changelog

All notable changes to `cadbuildr-drives` are listed here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/); versions follow
[Semantic Versioning](https://semver.org/).

## [0.1.0] - 2026-11-28

### Added

- Synchronous belts: `SyncPulley` (GT2 2/3/5 mm, HTD 3M/5M/8M, T2.5/T5/T10,
  MXL/XL/L) with the profile's groove section, flanges, hub, chamfered bore,
  set screws or DIN 6885 keyway; `BeltIdler` (toothed / smooth);
  `SyncBelt` / `SyncBeltLoop` toothed loops on two or more wheels, with a
  teeth-in-mesh check (< 6) and a minimum-teeth check per profile.
- Roller chain: `Sprocket` with the ISO 606 tooth form (hub types A / B),
  `RollerChain` / `ChainLoop` of real links, exact closure, odd-pitch
  (offset link) warning.
- V-belts: `VSheave` (SPZ, SPA, A, B, C; 34 / 38 degree grooves).
- Couplings: `RigidCoupling`, `JawCoupling` (L-series), `BellowsCoupling`,
  `OldhamCoupling`, `DiscCoupling` and their pieces.
- Shafts: `KeyedShaft` (DIN 6885 keyseats, DIN 471 grooves), `ParallelKey`,
  clamp `ClampCollar` (one / two piece).
- Assemblies: `MotorBeltDrive` (tensioner solved for an exact belt),
  `ChainDrive`; demos `GT2XYBeltPath`, `ChainDrivePair`; ratio / torque
  reports.
- Calculators (`cadbuildr.drives.calc`): belt length <-> centre distance,
  teeth in mesh, chain length in pitches, V-belt datum length.
