"""Named errors: every bad input says what is wrong and what to change."""

from __future__ import annotations

__all__ = [
    "BeltLengthError",
    "BoreError",
    "CenterDistanceError",
    "DrivesError",
    "UnknownSizeError",
]


class DrivesError(ValueError):
    """Base class of every cadbuildr-drives error."""


class UnknownSizeError(DrivesError, KeyError):
    """A profile / chain number / section / size not in the standard's table."""

    def __init__(self, what: str, value: object, choices) -> None:
        self.what, self.value, self.choices = what, value, list(choices)
        super().__init__(
            f"unknown {what} {value!r}: choose from {', '.join(map(str, self.choices))}"
        )

    def __str__(self) -> str:  # KeyError would repr() the message
        return self.args[0]


class BoreError(DrivesError):
    """A bore (or keyway) that does not fit the hub / pulley / sprocket."""


class BeltLengthError(DrivesError):
    """A belt / chain that does not fit its path (length, tooth count)."""


class CenterDistanceError(DrivesError):
    """Wheels too close (overlapping) or a centre distance with no solution."""
