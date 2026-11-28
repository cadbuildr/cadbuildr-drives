"""cadbuildr-drives: power transmission as library parts.

Synchronous belts (GT2 2/3/5 mm, HTD 3M/5M/8M, T2.5/T5/T10, MXL/XL/L) with
real tooth profiles, roller chain (ANSI B29.1 #25..#60, ISO 606 06B..10B)
with the ISO 606 sprocket tooth form, V-belt sheaves (ISO 4184 A/B/C,
DIN 7753 SPZ/SPA), couplings (rigid, jaw/spider, bellows, Oldham, disc),
keyed shafts / keys / clamp collars, drive assemblies with ratio and torque
reports, and kernel-free calculators (:mod:`.calc`).

Shafts and bores mate through foundation's ``Shaft`` / ``Bore``; belts and
chains wrap their first wheel through ``PitchPlane`` / ``BeltDatum``
(:mod:`.interfaces`).
"""

from . import interfaces  # noqa: F401  (registers the drives mate rules)
from .assemblies import ChainDrive, ChainDrivePair, GT2XYBeltPath, MotorBeltDrive
from .calc import (
    belt_length,
    center_distance_for_belt,
    chain_center_distance,
    chain_length_pitches,
    drive_report,
    sprocket_pitch_diameter,
    sprocket_tip_diameter,
    sync_outside_diameter,
    sync_pitch_diameter,
    teeth_in_mesh,
    vbelt_center_distance,
    vbelt_datum_length,
    vbelt_groove_angle,
    wrap_angle,
)
from .chain import ChainLoop, RollerChain, Sprocket, chain_drive_geometry
from .couplings import (
    BellowsCoupling,
    DiscCoupling,
    DiscHub,
    DiscPack,
    JawCoupling,
    JawHub,
    JawSpider,
    OldhamCoupling,
    OldhamDisc,
    OldhamHub,
    RigidCoupling,
)
from .errors import (
    BeltLengthError,
    BoreError,
    CenterDistanceError,
    DrivesError,
    UnknownSizeError,
)
from .interfaces import (
    BeltDatum,
    CouplingFace,
    CouplingSeat,
    KeyFace,
    Keyseat,
    PitchPlane,
)
from .shafts import KeyedShaft, ParallelKey, ClampCollar
from .sync import BeltIdler, SyncBelt, SyncBeltLoop, SyncPulley
from .tables import (
    CHAINS,
    SYNC_PROFILES,
    VBELT_SECTIONS,
    chain,
    din6885_for,
    sync_profile,
    vbelt_section,
)
from .vbelt import VSheave
from ._geom import Wheel, WrapPath, nominal_volume

LIBRARY_ID = "drives"
LIBRARY_NAME = "Drives"
LIBRARY_TAB = "Drives"

TOOLBAR = {
    "tab": LIBRARY_TAB,
    "sections": [
        {
            "id": "sync",
            "label": "Timing belts",
            "items": ["SyncPulley", "SyncBelt", "BeltIdler"],
        },
        {"id": "chain", "label": "Roller chain", "items": ["Sprocket", "RollerChain"]},
        {"id": "vbelt", "label": "V-belts", "items": ["VSheave"]},
        {
            "id": "couplings",
            "label": "Couplings",
            "items": [
                "RigidCoupling",
                "JawCoupling",
                "BellowsCoupling",
                "OldhamCoupling",
                "DiscCoupling",
                "JawHub",
                "JawSpider",
                "OldhamHub",
                "OldhamDisc",
                "DiscHub",
                "DiscPack",
            ],
        },
        {
            "id": "shafts",
            "label": "Shafts & collars",
            "items": ["KeyedShaft", "ParallelKey", "ClampCollar"],
        },
        {
            "id": "assemblies",
            "label": "Drives",
            "items": ["MotorBeltDrive", "ChainDrive"],
        },
        {"id": "demos", "label": "Demos", "items": ["GT2XYBeltPath", "ChainDrivePair"]},
    ],
}

__all__ = [
    "BeltDatum",
    "BeltIdler",
    "BeltLengthError",
    "BellowsCoupling",
    "BoreError",
    "CHAINS",
    "CenterDistanceError",
    "ChainDrive",
    "ChainDrivePair",
    "ChainLoop",
    "CouplingFace",
    "CouplingSeat",
    "DiscCoupling",
    "DiscHub",
    "DiscPack",
    "DrivesError",
    "GT2XYBeltPath",
    "JawCoupling",
    "JawHub",
    "JawSpider",
    "KeyFace",
    "KeyedShaft",
    "Keyseat",
    "LIBRARY_ID",
    "MotorBeltDrive",
    "OldhamCoupling",
    "OldhamDisc",
    "OldhamHub",
    "ParallelKey",
    "PitchPlane",
    "RigidCoupling",
    "RollerChain",
    "SYNC_PROFILES",
    "ClampCollar",
    "Sprocket",
    "SyncBelt",
    "SyncBeltLoop",
    "SyncPulley",
    "TOOLBAR",
    "UnknownSizeError",
    "VBELT_SECTIONS",
    "VSheave",
    "Wheel",
    "WrapPath",
    "belt_length",
    "center_distance_for_belt",
    "chain",
    "chain_center_distance",
    "chain_drive_geometry",
    "chain_length_pitches",
    "din6885_for",
    "drive_report",
    "nominal_volume",
    "sprocket_pitch_diameter",
    "sprocket_tip_diameter",
    "sync_outside_diameter",
    "sync_pitch_diameter",
    "sync_profile",
    "teeth_in_mesh",
    "vbelt_center_distance",
    "vbelt_datum_length",
    "vbelt_groove_angle",
    "vbelt_section",
    "wrap_angle",
]
