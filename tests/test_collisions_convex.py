import math
from pathlib import Path
from typing import List

import pytest

from sim.geometry.box import Box
from sim.geometry.shape import Circle, Polygon
from sim.systems.collisions.contact import compute_contact_parts
from sim.systems.collisions.convex import (
    decompose_convex,
    is_convex,
    polygon_area,
    signed_area,
)
from sim.vectors.vec2d import Vec


SEEKER_A_POINTS: List[Vec] = [
    (6.0, 0.0),
    (2.0, 1.2),
    (1.0, 1.2),
    (1.0, 4.0),
    (2.0, 5.0),
    (0.0, 6.0),
    (-2.0, 5.0),
    (-1.0, 4.0),
    (-1.0, 1.2),
    (-4.0, 1.2),
    (-6.0, 0.0),
    (-4.0, -1.2),
    (-1.0, -1.2),
    (-1.0, -4.0),
    (-2.0, -5.0),
    (0.0, -6.0),
    (2.0, -5.0),
    (1.0, -4.0),
    (1.0, -1.2),
    (2.0, -1.2),
]


class _DummyBody:
    def __init__(self, pos: Vec, theta: float = 0.0) -> None:
        self._pos = [float(pos[0]), float(pos[1])]
        self._theta = float(theta)

    def get_positionXY(self):
        return self._pos

    def get_theta(self) -> float:
        return self._theta


def test_convex_decomposition_seeker_a_area_and_convexity():
    assert not is_convex(SEEKER_A_POINTS)
    parts = decompose_convex(SEEKER_A_POINTS)

    assert len(parts) > 1
    assert len(parts) < 18  # Hertel-Mehlhorn łączy trójkąty w większe części

    total_area = polygon_area(SEEKER_A_POINTS)
    parts_area = sum(polygon_area(part) for part in parts)
    assert parts_area == pytest.approx(total_area, rel=1e-9, abs=1e-9)

    for part in parts:
        assert len(part) >= 3
        assert is_convex(part)
        assert signed_area(part) > 0.0


def test_convex_polygon_returns_single_part():
    square: List[Vec] = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
    assert is_convex(square)
    parts = decompose_convex(square)
    assert len(parts) == 1
    assert polygon_area(parts[0]) == pytest.approx(4.0, abs=1e-9)


def test_polygon_moved_format_unchanged_and_convex_parts_cached():
    poly = Polygon(points=SEEKER_A_POINTS)
    body = _DummyBody((10.0, 20.0), theta=0.5)
    poly.sync(body)

    # Cache w układzie lokalnym policzony raz w konstruktorze
    cached_local = poly.convex_parts_local
    assert len(cached_local) > 1
    assert poly.convex_parts_local is cached_local

    # Format moved() musi być identyczny jak dotychczas: ("polygon", points, edges, Box)
    moved = poly.moved()
    assert isinstance(moved, tuple)
    assert len(moved) == 4
    assert moved[0] == "polygon"
    assert len(moved[1]) == len(SEEKER_A_POINTS)
    assert len(moved[2]) == len(SEEKER_A_POINTS)
    assert isinstance(moved[3], Box)

    # convex_parts_moved() zwraca części wypukłe w formacie moved()
    moved_parts = poly.convex_parts_moved()
    assert len(moved_parts) == len(cached_local)
    total_moved_area = 0.0
    for part in moved_parts:
        assert isinstance(part, tuple)
        assert len(part) == 4
        assert part[0] == "polygon"
        assert is_convex(part[1])
        assert len(part[2]) == len(part[1])
        assert isinstance(part[3], Box)
        total_moved_area += polygon_area(part[1])

    assert total_moved_area == pytest.approx(polygon_area(SEEKER_A_POINTS), rel=1e-9)


def test_circle_in_cross_concavity_no_false_contact():
    poly = Polygon(points=SEEKER_A_POINTS)
    poly.sync(_DummyBody((0.0, 0.0), theta=0.0))

    # Wcięcie między prawym ramieniem (x=2, y=1.2) a górnym ramieniem (x=1, y=4)
    # Punkt (3.0, 3.0) jest wewnątrz AABB krzyża [-6,6]x[-6,6], ale poza kształtem.
    # Odległość od (3.0, 3.0) do najbliższych krawędzi krzyża wynosi 2.0 (do x=1,y=4) i 1.8 (do y=1.2).
    # Promień r = 1.0 mieści się we wcięciu bez dotykania ramion.
    circle = Circle(r=1.0)
    circle.sync(_DummyBody((3.0, 3.0), theta=0.0))

    assert poly.moved()[-1].intersects(circle.moved()[-1])
    assert compute_contact_parts(poly.convex_parts_moved(), [circle.moved()]) is None
    assert compute_contact_parts([circle.moved()], poly.convex_parts_moved()) is None


def test_circle_hitting_cross_arm_returns_valid_contact():
    poly = Polygon(points=SEEKER_A_POINTS)
    poly.sync(_DummyBody((0.0, 0.0), theta=0.0))

    # Koło o r=1.0 w (6.5, 0.0) zahacza o czubek prawego ramienia w (6.0, 0.0)
    circle = Circle(r=1.0)
    circle.sync(_DummyBody((6.5, 0.0), theta=0.0))

    c = compute_contact_parts(poly.convex_parts_moved(), [circle.moved()])
    assert c is not None
    assert c.depth == pytest.approx(0.5, abs=1e-6)
    assert c.normal[0] == pytest.approx(1.0, abs=1e-6)
    assert c.normal[1] == pytest.approx(0.0, abs=1e-6)

    c_rev = compute_contact_parts([circle.moved()], poly.convex_parts_moved())
    assert c_rev is not None
    assert c_rev.depth == pytest.approx(0.5, abs=1e-6)
    assert c_rev.normal[0] == pytest.approx(-1.0, abs=1e-6)


def test_nonconvex_polygon_vs_nonconvex_polygon():
    # Dwa kształty L-kształtne: wcięcie drugiego nie styka się z pierwszym,
    # mimo że ich ogólne AABB się przecinają.
    l_shape: List[Vec] = [
        (-2.0, -2.0),
        (2.0, -2.0),
        (2.0, 0.0),
        (0.0, 0.0),
        (0.0, 2.0),
        (-2.0, 2.0),
    ]
    poly_a = Polygon(points=l_shape)
    poly_a.sync(_DummyBody((0.0, 0.0), theta=0.0))

    # Odwrócone L przesunięte tak, że jego wypustka jest daleko, a AABB się przecinają
    l_shape_2: List[Vec] = [
        (-2.0, 0.0),
        (0.0, 0.0),
        (0.0, -2.0),
        (2.0, -2.0),
        (2.0, 2.0),
        (-2.0, 2.0),
    ]
    poly_b = Polygon(points=l_shape_2)
    # Przesuwamy poly_b o (2.5, 2.5): lewy dolny narożnik wcięty, brak kolizji z L_A
    poly_b.sync(_DummyBody((2.5, 2.5), theta=0.0))
    assert poly_a.moved()[-1].intersects(poly_b.moved()[-1])
    assert compute_contact_parts(poly_a.convex_parts_moved(), poly_b.convex_parts_moved()) is None

    # Teraz nakładamy dwa krzyże seeker_A na prawym ramieniu: x=11.5 (czubki w 6.0 i 5.5)
    cross_a = Polygon(points=SEEKER_A_POINTS)
    cross_a.sync(_DummyBody((0.0, 0.0), theta=0.0))
    cross_b = Polygon(points=SEEKER_A_POINTS)
    cross_b.sync(_DummyBody((11.5, 0.0), theta=0.0))

    c = compute_contact_parts(cross_a.convex_parts_moved(), cross_b.convex_parts_moved())
    assert c is not None
    expected_depth = 0.5 * 1.2 / math.hypot(2.0, 1.2)
    assert c.depth == pytest.approx(expected_depth, abs=1e-6)
    assert c.normal[0] > 0.5

    # Nakładanie dwóch L-kształtów o płaskich krawędziach na głębokość 0.5
    poly_a2 = Polygon(points=l_shape)
    poly_a2.sync(_DummyBody((0.0, 0.0), theta=0.0))
    poly_b2 = Polygon(points=l_shape)
    poly_b2.sync(_DummyBody((3.5, 0.0), theta=0.0))
    c2 = compute_contact_parts(poly_a2.convex_parts_moved(), poly_b2.convex_parts_moved())
    assert c2 is not None
    assert c2.depth == pytest.approx(0.5, abs=1e-6)
    assert c2.normal[0] == pytest.approx(1.0, abs=1e-6)


def test_convex_and_contact_modules_are_pure():
    root = Path(__file__).resolve().parent.parent
    for rel in ("sim/systems/collisions/convex.py", "sim/systems/collisions/contact.py"):
        src = (root / rel).read_text(encoding="utf-8")
        assert "World" not in src
        assert "SimObject" not in src


def test_resolver_uses_precomputed_parts_and_updates_transforms(monkeypatch):
    from sim.core.body_params import BodyParams
    from sim.core.sim_object import SimObject
    from sim.core.world import World
    from sim.geometry import shape as shape_mod
    from sim.systems.collisions import convex as convex_mod
    from sim.systems.collisions.types import CollisionParams
    from sim.systems.logic.logic import Logic
    from sim.vectors.vec2dM import to_vec2M

    def _static_logic() -> Logic:
        logic = Logic(type="static")
        logic._bind = lambda _simobj: (lambda _simobjs: (0.0, 0.0))
        return logic

    cross_poly = Polygon(points=SEEKER_A_POINTS)
    cross_obj = SimObject(
        id="cross",
        shape=cross_poly,
        positionXY=to_vec2M(10.0, 10.0),
        velocityXY=to_vec2M(0.0, 0.0),
        bodyParams=BodyParams(mass=10.0, I=10.0),
        collisionParams=CollisionParams(mode="bounce", restitution=1.0),
        logic=_static_logic(),
    )
    ball_obj = SimObject(
        id="ball",
        shape=Circle(r=1.0),
        positionXY=to_vec2M(16.5, 10.0),
        velocityXY=to_vec2M(-10.0, 0.0),
        bodyParams=BodyParams(mass=1.0, I=1.0),
        collisionParams=CollisionParams(mode="bounce", restitution=1.0),
        logic=_static_logic(),
    )
    world = World(
        world_box=Box(0.0, 0.0, 40.0, 40.0),
        delta_t=0.01,
        simobjs=[cross_obj, ball_obj],
    )
    world.sync()

    # Podczas kroku symulacji decompose_convex nie może być wołane ponownie
    def _forbid_decompose(*_args, **_kwargs):
        raise AssertionError("decompose_convex called at runtime")

    monkeypatch.setattr(convex_mod, "decompose_convex", _forbid_decompose)
    monkeypatch.setattr(shape_mod, "decompose_convex", _forbid_decompose)

    world.next_state()
    assert cross_obj.has_collided() is True
    assert ball_obj.has_collided() is True
    assert ball_obj.velocityXY[0] > 0.0


def test_resolve_collisions_disjoint_concave_polygons_without_collision_parts():
    from sim.systems.collisions.resolver import SolverBody, resolve_collisions
    from sim.systems.collisions.types import BodyState, CollisionParams

    l_shape: List[Vec] = [
        (-2.0, -2.0),
        (2.0, -2.0),
        (2.0, 0.0),
        (0.0, 0.0),
        (0.0, 2.0),
        (-2.0, 2.0),
    ]
    l_shape_2: List[Vec] = [
        (-2.0, 0.0),
        (0.0, 0.0),
        (0.0, -2.0),
        (2.0, -2.0),
        (2.0, 2.0),
        (-2.0, 2.0),
    ]
    poly_a = Polygon(points=l_shape)
    poly_a.sync(_DummyBody((0.0, 0.0), theta=0.0))
    poly_b = Polygon(points=l_shape_2)
    poly_b.sync(_DummyBody((2.5, 2.5), theta=0.0))

    # AABB obu wklęsłych wielokątów się przecinają, ale kształty są rozłączne
    assert poly_a.moved()[-1].intersects(poly_b.moved()[-1])

    body_a = SolverBody(
        obj_id="a",
        state=BodyState(pos=(0.0, 0.0), vel=(0.0, 0.0), omega=0.0, inv_mass=1.0, inv_I=1.0),
        moved_shape=poly_a.moved(),
        collision_params=CollisionParams(mode="bounce", restitution=1.0),
    )
    body_b = SolverBody(
        obj_id="b",
        state=BodyState(pos=(2.5, 2.5), vel=(-1.0, -1.0), omega=0.0, inv_mass=1.0, inv_I=1.0),
        moved_shape=poly_b.moved(),
        collision_params=CollisionParams(mode="bounce", restitution=1.0),
    )

    res = resolve_collisions([body_a, body_b], [(0, 1)], boundary=None, iterations=4)
    assert res.events == []
    assert res.per_object["a"] == []
    assert res.per_object["b"] == []
