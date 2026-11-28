"""Interface types drives adds, with their mate rules.

Shafts and bores use foundation's ``Shaft`` / ``Bore`` (cylindrical joint:
``offset`` slides the hub along the shaft, ``angle`` clocks it). Drives adds:

* ``PitchPlane(system, profile)`` (male) on a pulley / sprocket / sheave /
  idler: the wheel centre on the mid-plane of its toothed band, +Z along
  the wheel axis, +X towards tooth / groove 0.
  ``BeltDatum(system, profile)`` (female) on a belt / chain: the centre of
  the first wheel it wraps, on the belt mid-plane, +Z along the wheel axes.
  Rule: rigid, same frame (``flip=False``), ``system`` and ``profile`` equal
  -- a GT2 belt does not go on an HTD pulley.
* ``Keyseat(b)`` (female, floor of a shaft keyseat, +Z out of the floor)
  <-> ``KeyFace(b)`` (male, underside of a parallel key, +Z out of it):
  rigid, face to face, DIN 6885 width ``b`` equal.
* ``CouplingFace(series)`` (male) <-> ``CouplingSeat(series)`` (female):
  the faces where coupling elements meet (jaw hub <-> spider, Oldham hub <->
  disc, disc hub <-> disc pack): rigid, face to face, same series.
"""

from __future__ import annotations

from cadbuildr.foundation.interfaces import Interface, mate_rule

__all__ = [
    "BeltDatum",
    "CouplingFace",
    "CouplingSeat",
    "KeyFace",
    "Keyseat",
    "PitchPlane",
]


class PitchPlane(Interface):
    """Wheel centre on the toothed band mid-plane (+Z along the axis)."""

    PARAMS = ("system", "profile")
    ROLE = "male"


class BeltDatum(Interface):
    """A belt / chain datum: first wheel centre, belt mid-plane."""

    PARAMS = ("system", "profile")
    ROLE = "female"


class Keyseat(Interface):
    """Floor of a DIN 6885 keyseat in a shaft (+Z out of the floor)."""

    PARAMS = ("b", "length")
    ROLE = "female"


class KeyFace(Interface):
    """Underside of a DIN 6885 parallel key (+Z out of it)."""

    PARAMS = ("b", "length")
    ROLE = "male"


class CouplingFace(Interface):
    """Mating face of a coupling hub (+Z out of the face)."""

    PARAMS = ("series",)
    ROLE = "male"


class CouplingSeat(Interface):
    """Mating face of a coupling insert (spider, disc, disc pack)."""

    PARAMS = ("series",)
    ROLE = "female"


@mate_rule(PitchPlane, BeltDatum, flip=False, equal=["system", "profile"])
def belt_on_wheel(wheel, datum, ctx):
    """A belt / chain wrapped on its first wheel (same pitch plane)."""
    return None


@mate_rule(KeyFace, Keyseat, equal=["b"])
def key_in_keyseat(key, seat, ctx):
    """A parallel key pressed into its shaft keyseat."""
    return None


@mate_rule(CouplingFace, CouplingSeat, equal=["series"])
def coupling_faces(face, seat, ctx):
    """Two coupling elements face to face."""
    return None
