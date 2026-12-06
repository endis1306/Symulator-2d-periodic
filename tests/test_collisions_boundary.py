import math
import pytest

from sim.geometry.box import Box
from sim.geometry.shape import Circle, Polygon
from sim.systems.collisions.boundary import Boundary, WallBoundary
from sim.systems.collisions.types import BodyState


class _DummyObj:
    def __init__(self, pos, theta=0.0):
        self._pos = list(pos)
        self._theta = float(theta)

    def get_positionXY(self):
        return self._pos

    def get_theta(self):
        return self._theta


def test_wall_boundary_implements_protocol_and_pair_offsets():
    world_box = Box(0.0, 0.0, 10.0, 10.0)
    boundary: Boundary = WallBoundary(world_box=world_box, restitution=0.0)
    assert boundary.pair_offsets(Box(0, 0, 1, 1), Box(9, 9, 10, 10)) == [(0.0, 0.0)]


def test_wall_boundary_invalid_restitution_raises():
    world_box = Box(0.0, 0.0, 10.0, 10.0)
    with pytest.raises(ValueError):
        WallBoundary(world_box, restitution=-0.1)
    with pytest.raises(ValueError):
        WallBoundary(world_box, restitution=1.1)


@pytest.mark.parametrize(
    "pos, vel, expected_pos, expected_vel, expected_normal, expected_depth",
    [
        ((0.8, 5.0), (-3.0, 2.0), (1.0, 5.0), (0.0, 2.0), (1.0, 0.0), 0.2),
        ((9.3, 5.0), (4.0, -1.5), (9.0, 5.0), (0.0, -1.5), (-1.0, 0.0), 0.3),
        ((5.0, 0.6), (1.5, -2.5), (5.0, 1.0), (1.5, 0.0), (0.0, 1.0), 0.4),
        ((5.0, 9.5), (-2.0, 5.0), (5.0, 9.0), (-2.0, 0.0), (0.0, -1.0), 0.5),
    ],
)
def test_circle_all_four_walls_e0(
    pos, vel, expected_pos, expected_vel, expected_normal, expected_depth
):
    world_box = Box(0.0, 0.0, 10.0, 10.0)
    boundary = WallBoundary(world_box, restitution=0.0)

    circle = Circle(r=1.0)
    circle.sync(_DummyObj(pos))
    moved = circle.moved()

    contacts = boundary.wall_contacts(moved)
    assert len(contacts) == 1
    assert contacts[0].normal == expected_normal
    assert contacts[0].depth == pytest.approx(expected_depth)

    state = BodyState(pos=pos, vel=vel, omega=0.0, inv_mass=1.0, inv_I=1.0)
    boundary.apply([(state, moved)])

    assert state.pos[0] == pytest.approx(expected_pos[0])
    assert state.pos[1] == pytest.approx(expected_pos[1])
    assert state.vel[0] == pytest.approx(expected_vel[0])
    assert state.vel[1] == pytest.approx(expected_vel[1])


def test_circle_wall_elastic_e1():
    world_box = Box(0.0, 0.0, 10.0, 10.0)
    boundary = WallBoundary(world_box, restitution=1.0)

    circle = Circle(r=1.0)
    circle.sync(_DummyObj((0.9, 5.0)))
    moved = circle.moved()

    state = BodyState(pos=(0.9, 5.0), vel=(-4.0, 3.0), omega=0.0, inv_mass=0.5, inv_I=0.5)
    boundary.apply([(state, moved)])

    assert state.pos == pytest.approx((1.0, 5.0))
    assert state.vel == pytest.approx((4.0, 3.0))


def test_circle_corner_two_walls():
    world_box = Box(0.0, 0.0, 10.0, 10.0)
    boundary = WallBoundary(world_box, restitution=0.0)

    circle = Circle(r=1.0)
    circle.sync(_DummyObj((0.7, 0.8)))
    moved = circle.moved()

    contacts = boundary.wall_contacts(moved)
    assert len(contacts) == 2

    state = BodyState(pos=(0.7, 0.8), vel=(-2.0, -3.0), omega=0.0, inv_mass=1.0, inv_I=1.0)
    boundary.apply([(state, moved)])

    assert state.pos == pytest.approx((1.0, 1.0))
    assert state.vel == pytest.approx((0.0, 0.0))


def test_circle_moving_away_from_wall_only_corrects_position():
    world_box = Box(0.0, 0.0, 10.0, 10.0)
    boundary = WallBoundary(world_box, restitution=1.0)

    circle = Circle(r=1.0)
    circle.sync(_DummyObj((0.8, 5.0)))
    moved = circle.moved()

    state = BodyState(pos=(0.8, 5.0), vel=(2.0, 1.0), omega=0.0, inv_mass=1.0, inv_I=1.0)
    boundary.apply([(state, moved)])

    assert state.pos == pytest.approx((1.0, 5.0))
    assert state.vel == pytest.approx((2.0, 1.0))


def test_polygon_rotated_deepest_vertex_vs_no_contact():
    world_box = Box(0.0, 0.0, 10.0, 10.0)
    boundary = WallBoundary(world_box, restitution=0.0)

    square = Polygon(points=[(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)])
    # Obrót o 45 stopni: najdalej wysunięty wierzchołek jest w odległości sqrt(2) ≈ 1.4142 od środka
    square.sync(_DummyObj((1.5, 5.0), theta=math.pi / 4.0))
    assert boundary.wall_contacts(square.moved()) == []

    # Przesunięcie bliżej ściany: 1.2 - sqrt(2) < 0 -> kontakt tylko z lewą ścianą
    pos = (1.2, 5.0)
    square.sync(_DummyObj(pos, theta=math.pi / 4.0))
    moved = square.moved()
    # Zafałszowany Box w krotce nie powinien wpływać na wynik (test używa wierzchołków, nie Box)
    fake_moved = (moved[0], moved[1], moved[2], Box(-100.0, -100.0, 100.0, 100.0))
    contacts = boundary.wall_contacts(fake_moved)
    assert len(contacts) == 1
    assert contacts[0].normal == (1.0, 0.0)
    assert contacts[0].depth == pytest.approx(math.sqrt(2.0) - 1.2)


def test_polygon_off_center_wall_hit_induces_omega():
    world_box = Box(0.0, 0.0, 10.0, 10.0)
    boundary = WallBoundary(world_box, restitution=0.5)

    # Kwadrat obrócony o 30 stopni uderza dolnym-lewym wierzchołkiem w lewą ścianę
    square = Polygon(points=[(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)])
    pos = (1.0, 5.0)
    square.sync(_DummyObj(pos, theta=math.pi / 6.0))
    moved = square.moved()

    contacts = boundary.wall_contacts(moved)
    assert len(contacts) == 1
    # Najgłębszy wierzchołek leży powyżej lub poniżej środka -> niezerowe r_y -> niezerowa omega
    state = BodyState(pos=pos, vel=(-2.0, 0.0), omega=0.0, inv_mass=1.0, inv_I=1.0)
    boundary.apply([(state, moved)])

    assert state.pos[0] >= 1.0
    assert state.vel[0] > 0.0
    assert state.omega != 0.0


def test_polygon_flat_wall_hit_has_zero_spurious_omega():
    world_box = Box(0.0, 0.0, 10.0, 10.0)
    boundary = WallBoundary(world_box, restitution=1.0)

    square = Polygon(points=[(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)])
    pos = (0.9, 5.0)
    square.sync(_DummyObj(pos, theta=0.0))
    moved = square.moved()

    state = BodyState(pos=pos, vel=(-2.0, 0.0), omega=0.0, inv_mass=1.0, inv_I=1.0)
    boundary.apply([(state, moved)])

    assert state.pos == pytest.approx((1.0, 5.0))
    assert state.vel == pytest.approx((2.0, 0.0))
    assert state.omega == pytest.approx(0.0)


def test_static_body_not_modified_and_new_vectors_assigned():
    world_box = Box(0.0, 0.0, 10.0, 10.0)
    boundary = WallBoundary(world_box, restitution=0.0)

    circle = Circle(r=1.0)
    circle.sync(_DummyObj((0.5, 5.0)))
    moved = circle.moved()

    static_pos = [0.5, 5.0]
    static_vel = [-1.0, 0.0]
    static_state = BodyState(pos=static_pos, vel=static_vel, omega=0.5, inv_mass=0.0, inv_I=0.0)

    dyn_pos = [0.5, 5.0]
    dyn_vel = [-1.0, 0.0]
    dyn_state = BodyState(pos=dyn_pos, vel=dyn_vel, omega=0.0, inv_mass=1.0, inv_I=1.0)

    boundary.apply([(static_state, moved), (dyn_state, moved)])

    assert static_state.pos == [0.5, 5.0]
    assert static_state.vel == [-1.0, 0.0]
    assert static_state.omega == 0.5

    # Dynamic body: przypisanie nowego wektora, bez mutacji oryginalnej listy dyn_pos/dyn_vel
    assert dyn_pos == [0.5, 5.0]
    assert dyn_vel == [-1.0, 0.0]
    assert dyn_state.pos == pytest.approx((1.0, 5.0))
    assert dyn_state.vel == pytest.approx((0.0, 0.0))
