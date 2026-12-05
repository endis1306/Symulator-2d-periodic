"""Orkiestracja rozwiązywania kolizji sprężystych (impulsy sekwencyjne + granica)."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, List, Literal, Optional, Sequence, Tuple

from sim.geometry.box import Box
from sim.systems.collisions.boundary import Boundary
from sim.systems.collisions.contact import compute_contact_parts
from sim.systems.collisions.convex import decompose_convex, is_convex
from sim.systems.collisions.correction import correct_positions
from sim.systems.collisions.impulse import resolve_contact
from sim.systems.collisions.material import RestitutionMixMode, mix_restitution
from sim.systems.collisions.types import BodyState, CollisionInfo, CollisionParams, Contact
from sim.vectors.vec2d import Vec


@dataclass
class SolverBody:
    """Reprezentacja ciała w czystym solverze kolizji (bez zależności od SimObject)."""

    obj_id: str
    state: BodyState
    moved_shape: Any
    collision_params: CollisionParams
    static: bool = False
    collision_parts: Optional[List[Any]] = None


@dataclass(frozen=True)
class CollisionEvent:
    """Zdarzenie kolizji wyprodukowane przez solver w bieżącej klatce."""

    a_id: str
    b_id: Optional[str]
    kind: Literal["object", "boundary"]
    point: Vec
    normal: Vec
    impulse: float


@dataclass
class SolverResult:
    """Wynik pojedynczego kroku solvera: zdarzenia oraz wpisy per obiekt."""

    events: List[CollisionEvent] = field(default_factory=list)
    per_object: Dict[str, List[CollisionInfo]] = field(default_factory=dict)


def _translate_moved_shape(moved_shape: Any, dx: float, dy: float) -> Any:
    """Przesuwa krotkę `moved_shape` o `(dx, dy)` bez mutacji starych obiektów."""
    if (dx == 0.0 and dy == 0.0) or not moved_shape:
        return moved_shape

    kind = moved_shape[0]
    if kind == "circle":
        _, pos, r, box = moved_shape
        new_pos = (float(pos[0]) + dx, float(pos[1]) + dy)
        new_box = Box(box.minx + dx, box.miny + dy, box.maxx + dx, box.maxy + dy)
        return ("circle", new_pos, r, new_box)

    if kind == "polygon":
        _, points, edges, box = moved_shape
        new_points = [(float(p[0]) + dx, float(p[1]) + dy) for p in points]
        new_edges = [
            ((float(a[0]) + dx, float(a[1]) + dy), (float(b[0]) + dx, float(b[1]) + dy))
            for a, b in edges
        ]
        new_box = Box(box.minx + dx, box.miny + dy, box.maxx + dx, box.maxy + dy)
        return ("polygon", new_points, new_edges, new_box)

    return moved_shape


def _shift_moved_shape_to_state(body: SolverBody, old_pos: Vec) -> None:
    """Odświeża `body.moved_shape` i `body.collision_parts` po zmianie `body.state.pos`."""
    dx = float(body.state.pos[0]) - float(old_pos[0])
    dy = float(body.state.pos[1]) - float(old_pos[1])
    if dx != 0.0 or dy != 0.0:
        body.moved_shape = _translate_moved_shape(body.moved_shape, dx, dy)
        if body.collision_parts is not None:
            body.collision_parts = [
                _translate_moved_shape(part, dx, dy) for part in body.collision_parts
            ]


def _offset_moved_shape(moved_shape: Any, offset: Vec) -> Any:
    return _translate_moved_shape(moved_shape, float(offset[0]), float(offset[1]))


def _collect_candidate_pairs(
    bodies: Sequence[SolverBody],
    boundary: Optional[Boundary],
) -> List[Tuple[int, int]]:
    """Buduje zbiór par kandydatów (broad-phase `Box.intersects`) na bazie aktualnych pozycji."""
    pairs: List[Tuple[int, int]] = []
    n = len(bodies)
    for i in range(n):
        a = bodies[i]
        a_bounce = a.collision_params.mode == "bounce"
        box_a = a.moved_shape[-1]
        for j in range(i + 1, n):
            b = bodies[j]
            if a.state.inv_mass <= 0.0 and b.state.inv_mass <= 0.0:
                continue
            if a.static and b.static:
                continue
            b_bounce = b.collision_params.mode == "bounce"
            if not ((a_bounce and (b_bounce or b.static)) or (b_bounce and a.static)):
                continue
            box_b = b.moved_shape[-1]
            offsets = (
                boundary.pair_offsets(box_a, box_b)
                if boundary is not None
                else [(0.0, 0.0)]
            )
            if any(
                box_a.intersects(
                    Box(
                        box_b.minx + ox,
                        box_b.miny + oy,
                        box_b.maxx + ox,
                        box_b.maxy + oy,
                    )
                )
                for ox, oy in offsets
            ):
                pairs.append((i, j))
    return pairs


def _get_collision_parts(body: SolverBody) -> List[Any]:
    """Zwraca części wypukłe ciała; wklęsły wielokąt bez `collision_parts` rozkłada raz."""
    if body.collision_parts is not None:
        return body.collision_parts
    shape = body.moved_shape
    if shape and shape[0] == "polygon" and not is_convex(shape[1]):
        parts: List[Any] = []
        for part_pts in decompose_convex(shape[1]):
            n = len(part_pts)
            part_edges = [(part_pts[k], part_pts[(k + 1) % n]) for k in range(n)]
            parts.append(("polygon", part_pts, part_edges, Box.from_points(part_pts)))
        body.collision_parts = parts
        return parts
    return [shape]


def _collect_object_contacts(
    bodies: Sequence[SolverBody],
    pair_indices: Sequence[Tuple[int, int]],
    boundary: Optional[Boundary],
) -> List[Tuple[int, int, Contact]]:
    """Zbiera aktywne kontakty obiekt–obiekt i sortuje je deterministycznie."""
    contacts: List[Tuple[int, int, Contact]] = []
    for i, j in pair_indices:
        a = bodies[i]
        b = bodies[j]
        if a.state.inv_mass <= 0.0 and b.state.inv_mass <= 0.0:
            continue
        offsets = (
            boundary.pair_offsets(a.moved_shape[-1], b.moved_shape[-1])
            if boundary is not None
            else [(0.0, 0.0)]
        )
        parts_a = _get_collision_parts(a)
        parts_b = _get_collision_parts(b)
        best_contact: Optional[Contact] = None
        for offset in offsets:
            shifted_parts_b = [_offset_moved_shape(part, offset) for part in parts_b]
            c = compute_contact_parts(parts_a, shifted_parts_b)
            if c is not None and (best_contact is None or c.depth > best_contact.depth):
                best_contact = c
        if best_contact is not None:
            contacts.append((i, j, best_contact))

    # Deterministyczne sortowanie: najpierw najgłębsze penetracje, potem indeksy par
    contacts.sort(key=lambda item: (-item[2].depth, item[0], item[1]))
    return contacts


def resolve_collisions(
    bodies: Sequence[SolverBody],
    pair_indices: Sequence[Tuple[int, int]],
    boundary: Optional[Boundary] = None,
    *,
    iterations: int = 4,
    restitution_mix: RestitutionMixMode = "min",
    v_rest: float = 0.05,
    slop: float = 1e-3,
    percent: float = 0.8,
) -> SolverResult:
    """Rozwiązuje kontakty obiekt–obiekt oraz kontakty z `boundary` w pętli iteracyjnej.

    Moduł jest czysty (nie importuje `World` ani `SimObject`). Modyfikuje `state.pos`,
    `state.vel`, `state.omega` oraz `moved_shape` przekazanych `SolverBody` wyłącznie
    dla ciał nie-statycznych (`inv_mass > 0`).
    """
    result = SolverResult(
        events=[],
        per_object={b.obj_id: [] for b in bodies},
    )
    if iterations <= 0 or not bodies:
        return result

    wall_restitution = float(getattr(boundary, "restitution", 0.0)) if boundary is not None else 0.0

    # Akumulatory impulsów i ostatnich danych kontaktu dla zdarzeń bieżącej klatki
    pair_acc: Dict[Tuple[int, int], Tuple[Contact, float]] = {}
    wall_acc: Dict[Tuple[int, Tuple[float, float]], Tuple[Contact, float]] = {}

    active_pairs: Sequence[Tuple[int, int]] = pair_indices
    for it in range(iterations):
        # 1. Kontakty obiekt–obiekt (od 2. iteracji odświeżamy pary po korekcjach pozycji)
        if it > 0 and len(bodies) > 1:
            active_pairs = _collect_candidate_pairs(bodies, boundary)
        obj_contacts = _collect_object_contacts(bodies, active_pairs, boundary)
        for i, j, contact in obj_contacts:
            a = bodies[i]
            b = bodies[j]
            e = mix_restitution(
                a.collision_params.restitution,
                b.collision_params.restitution,
                mode=restitution_mix,
            )
            j_imp = resolve_contact(a.state, b.state, contact, e=e, v_rest=v_rest)

            old_a_pos = a.state.pos
            old_b_pos = b.state.pos
            correct_positions(a.state, b.state, contact, slop=slop, percent=percent)
            _shift_moved_shape_to_state(a, old_a_pos)
            _shift_moved_shape_to_state(b, old_b_pos)

            key = (i, j)
            prev = pair_acc.get(key)
            prev_imp = prev[1] if prev is not None else 0.0
            pair_acc[key] = (contact, prev_imp + j_imp)

        # 2. Kontakty ze ścianami granicy w ramach tej samej iteracji solvera
        if boundary is not None:
            for i, body in enumerate(bodies):
                if body.state.inv_mass <= 0.0:
                    continue
                if body.collision_params.mode != "bounce":
                    continue
                w_contacts = boundary.wall_contacts(body.moved_shape)
                if not w_contacts:
                    continue
                # Deterministyczne sortowanie kontaktów ściennych (najgłębsze najpierw)
                w_contacts.sort(key=lambda c: (-c.depth, c.normal[0], c.normal[1]))
                for w_contact in w_contacts:
                    # Odświeżamy kontakt po ewentualnej korekcji z poprzedniej ściany (narożnik)
                    refreshed = [
                        c
                        for c in boundary.wall_contacts(body.moved_shape)
                        if c.normal == w_contact.normal
                    ]
                    if not refreshed:
                        continue
                    cur_contact = refreshed[0]
                    wall_state = BodyState(
                        pos=cur_contact.point,
                        vel=(0.0, 0.0),
                        omega=0.0,
                        inv_mass=0.0,
                        inv_I=0.0,
                    )
                    j_imp = resolve_contact(
                        wall_state,
                        body.state,
                        cur_contact,
                        e=wall_restitution,
                        v_rest=v_rest,
                    )
                    old_pos = body.state.pos
                    correct_positions(
                        wall_state,
                        body.state,
                        cur_contact,
                        slop=0.0,
                        percent=1.0,
                    )
                    _shift_moved_shape_to_state(body, old_pos)

                    w_key = (i, (float(cur_contact.normal[0]), float(cur_contact.normal[1])))
                    prev_w = wall_acc.get(w_key)
                    prev_w_imp = prev_w[1] if prev_w is not None else 0.0
                    wall_acc[w_key] = (cur_contact, prev_w_imp + j_imp)

    # Budowa wynikowych zdarzeń w deterministycznej kolejności
    for (i, j) in sorted(pair_acc.keys()):
        contact, total_j = pair_acc[(i, j)]
        a_id = bodies[i].obj_id
        b_id = bodies[j].obj_id
        n = contact.normal
        neg_n: Vec = (-float(n[0]), -float(n[1]))
        result.events.append(
            CollisionEvent(
                a_id=a_id,
                b_id=b_id,
                kind="object",
                point=contact.point,
                normal=n,
                impulse=total_j,
            )
        )
        result.per_object[a_id].append(
            CollisionInfo(
                other_id=b_id,
                kind="object",
                point=contact.point,
                normal=n,
                impulse=total_j,
            )
        )
        result.per_object[b_id].append(
            CollisionInfo(
                other_id=a_id,
                kind="object",
                point=contact.point,
                normal=neg_n,
                impulse=total_j,
            )
        )

    for (i, _), (contact, total_j) in sorted(wall_acc.items(), key=lambda kv: kv[0]):
        obj_id = bodies[i].obj_id
        # Normalna kontaktu ściennego wskazuje od ściany do wnętrza; dla obiektu na zewnątrz to -normal
        outward_n: Vec = (-float(contact.normal[0]), -float(contact.normal[1]))
        result.events.append(
            CollisionEvent(
                a_id=obj_id,
                b_id=None,
                kind="boundary",
                point=contact.point,
                normal=outward_n,
                impulse=total_j,
            )
        )
        result.per_object[obj_id].append(
            CollisionInfo(
                other_id=None,
                kind="boundary",
                point=contact.point,
                normal=outward_n,
                impulse=total_j,
            )
        )

    return result


__all__ = ["CollisionEvent", "SolverBody", "SolverResult", "resolve_collisions"]
