from __future__ import annotations

from dataclasses import dataclass
from typing import Any, List, Protocol, Sequence, Tuple

from sim.geometry.box import Box
from sim.systems.collisions.types import BodyState, Contact
from sim.vectors.vec2d import Vec, vec_cross, vec_dot, vec_sub


class Boundary(Protocol):
    """Strategia granic świata (np. ściany, docelowo torus)."""

    def apply(self, bodies: Sequence[Tuple[BodyState, Any]]) -> None:
        """Koryguje pozycje i prędkości ciał względem granicy po kroku fizyki."""
        ...

    def pair_offsets(self, box_a: Box, box_b: Box) -> List[Vec]:
        """Zwraca przesunięcia obrazów dla pary AABB ([(0, 0)] dla świata płaskiego)."""
        ...

    def wall_contacts(self, moved_shape: Any) -> List[Contact]:
        """Zwraca listę kontaktów ciała ze ścianami granicy do pętli solvera."""
        ...


def _deepest_vertex_or_edge_midpoint(
    points: Sequence[Vec],
    coord_index: int,
    find_min: bool,
    eps: float = 1e-9,
) -> Vec:
    """Zwraca najgłębszy wierzchołek lub środek krawędzi przy remisie (płaskie uderzenie)."""
    extreme = min(p[coord_index] for p in points) if find_min else max(p[coord_index] for p in points)
    tied = [p for p in points if abs(p[coord_index] - extreme) <= eps]
    n = len(tied)
    return (sum(p[0] for p in tied) / n, sum(p[1] for p in tied) / n)


@dataclass
class WallBoundary:
    """Granica świata w postaci czterech ścian ograniczających `world_box`."""

    world_box: Box
    restitution: float = 0.0

    def __post_init__(self) -> None:
        if not (0.0 <= self.restitution <= 1.0):
            raise ValueError(
                f"Współczynnik sprężystości 'restitution' musi należeć do [0, 1], otrzymano {self.restitution}."
            )

    def pair_offsets(self, box_a: Box, box_b: Box) -> List[Vec]:
        return [(0.0, 0.0)]

    def wall_contacts(self, moved_shape: Any) -> List[Contact]:
        """Wylicza kontakty kształtu w układzie świata ze ścianami `world_box`.

        Normalna każdego kontaktu wskazuje od ściany do wnętrza świata.
        Dla wielokąta sprawdzane są rzeczywiste wierzchołki (nie `Box`).
        """
        if not moved_shape:
            return []

        shape_type = moved_shape[0]
        contacts: List[Contact] = []
        box = self.world_box

        if shape_type == "circle":
            _, pos, r, _ = moved_shape
            cx, cy = float(pos[0]), float(pos[1])
            if cx - r < box.minx:
                contacts.append(
                    Contact(
                        normal=(1.0, 0.0),
                        depth=box.minx - (cx - r),
                        point=(box.minx, cy),
                    )
                )
            if cx + r > box.maxx:
                contacts.append(
                    Contact(
                        normal=(-1.0, 0.0),
                        depth=(cx + r) - box.maxx,
                        point=(box.maxx, cy),
                    )
                )
            if cy - r < box.miny:
                contacts.append(
                    Contact(
                        normal=(0.0, 1.0),
                        depth=box.miny - (cy - r),
                        point=(cx, box.miny),
                    )
                )
            if cy + r > box.maxy:
                contacts.append(
                    Contact(
                        normal=(0.0, -1.0),
                        depth=(cy + r) - box.maxy,
                        point=(cx, box.maxy),
                    )
                )
            return contacts

        if shape_type == "polygon":
            _, points, _, _ = moved_shape
            if not points:
                return []

            p_left = _deepest_vertex_or_edge_midpoint(points, 0, find_min=True)
            if p_left[0] < box.minx:
                contacts.append(
                    Contact(
                        normal=(1.0, 0.0),
                        depth=box.minx - p_left[0],
                        point=(box.minx, p_left[1]),
                    )
                )

            p_right = _deepest_vertex_or_edge_midpoint(points, 0, find_min=False)
            if p_right[0] > box.maxx:
                contacts.append(
                    Contact(
                        normal=(-1.0, 0.0),
                        depth=p_right[0] - box.maxx,
                        point=(box.maxx, p_right[1]),
                    )
                )

            p_bottom = _deepest_vertex_or_edge_midpoint(points, 1, find_min=True)
            if p_bottom[1] < box.miny:
                contacts.append(
                    Contact(
                        normal=(0.0, 1.0),
                        depth=box.miny - p_bottom[1],
                        point=(p_bottom[0], box.miny),
                    )
                )

            p_top = _deepest_vertex_or_edge_midpoint(points, 1, find_min=False)
            if p_top[1] > box.maxy:
                contacts.append(
                    Contact(
                        normal=(0.0, -1.0),
                        depth=p_top[1] - box.maxy,
                        point=(p_top[0], box.maxy),
                    )
                )
            return contacts

        return []

    def apply(self, bodies: Sequence[Tuple[BodyState, Any]]) -> None:
        """Rozwiązuje kontakty ze ścianami dla par `(BodyState, moved_shape)`."""
        for state, moved_shape in bodies:
            if state.inv_mass <= 0.0:
                continue

            contacts = self.wall_contacts(moved_shape)
            for contact in contacts:
                # Prędkość punktu kontaktu ciała względem nieruchomej ściany
                r_b = vec_sub(contact.point, state.pos)
                perp_r = (-r_b[1], r_b[0])
                v_contact = (
                    state.vel[0] + state.omega * perp_r[0],
                    state.vel[1] + state.omega * perp_r[1],
                )
                vn = vec_dot(v_contact, contact.normal)
                if vn >= 0.0:
                    continue

                rn = vec_cross(r_b, contact.normal)
                denom = state.inv_mass + (rn * rn) * state.inv_I
                if denom <= 0.0:
                    continue

                j = -(1.0 + self.restitution) * vn / denom
                state.vel = (
                    state.vel[0] + j * state.inv_mass * contact.normal[0],
                    state.vel[1] + j * state.inv_mass * contact.normal[1],
                )
                state.omega = state.omega + j * state.inv_I * rn

            for contact in contacts:
                # Korekcja pozycji po impulsie przez przypisanie nowego wektora
                state.pos = (
                    state.pos[0] + contact.normal[0] * contact.depth,
                    state.pos[1] + contact.normal[1] * contact.depth,
                )
