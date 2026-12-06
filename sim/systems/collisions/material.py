from typing import Literal

from sim.systems.collisions.types import CollisionParams

RestitutionMixMode = Literal["min", "mul", "product", "avg", "mean"]


def mix_restitution(
    e_a: float,
    e_b: float,
    mode: RestitutionMixMode = "min",
) -> float:
    """Łączy współczynniki sprężystości dwóch ciał."""
    if mode == "min":
        return min(e_a, e_b)
    if mode in ("mul", "product"):
        return e_a * e_b
    if mode in ("avg", "mean"):
        return 0.5 * (e_a + e_b)
    raise ValueError(f"Nieznany tryb mieszania sprężystości: {mode!r}")


__all__ = ["CollisionParams", "RestitutionMixMode", "mix_restitution"]
