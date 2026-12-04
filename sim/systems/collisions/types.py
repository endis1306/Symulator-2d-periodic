from dataclasses import dataclass
import math
from typing import Literal, Optional

from sim.vectors.vec2d import Vec


@dataclass(frozen=True)
class CollisionParams:
    """Parametry kolizji obiektu (tryb, sprężystość, tarcie)."""

    mode: Literal["destroy", "bounce"] = "destroy"
    restitution: float = 0.0  # 0 <= e <= 1
    friction: float = 0.0  # etap późniejszy (Coulomb)

    def __post_init__(self) -> None:
        if isinstance(self.restitution, bool) or not isinstance(self.restitution, (int, float)):
            raise TypeError("Pole 'restitution' musi być liczbą.")
        if not math.isfinite(self.restitution) or not (0.0 <= float(self.restitution) <= 1.0):
            raise ValueError("Pole 'restitution' musi należeć do przedziału [0, 1].")


@dataclass(frozen=True)
class Contact:
    """Dane geometryczne pojedynczego kontaktu (normalna od A do B)."""

    normal: Vec
    depth: float
    point: Vec


@dataclass
class BodyState:
    """Lekki stan ciała dla czystych funkcji fizyki kolizji."""

    pos: Vec
    vel: Vec
    omega: float
    inv_mass: float  # 0.0 dla static
    inv_I: float  # 0.0 dla static


@dataclass(frozen=True)
class CollisionInfo:
    """Informacja o kolizji obiektu w bieżącej klatce (dla UI/RL/logów)."""

    other_id: Optional[str]  # id partnera lub None dla granicy (Boundary)
    kind: Literal["object", "boundary"]
    point: Optional[Vec]
    normal: Optional[Vec]
    impulse: float = 0.0
