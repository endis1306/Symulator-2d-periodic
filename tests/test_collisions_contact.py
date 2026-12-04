import math
import pytest

from sim.geometry.box import Box
from sim.systems.collisions.contact import Contact, compute_contact
from sim.systems.collisions.material import CollisionParams, mix_restitution


def _circle_moved(x: float, y: float, r: float):
    pos = [x, y]
    return ("circle", pos, r, Box.from_circle(pos, r))


def _poly_moved(points):
    n = len(points)
    edges = [(points[i], points[(i + 1) % n]) for i in range(n)]
    return ("polygon", points, edges, Box.from_points(points))


def _square(cx: float, cy: float, half: float):
    pts = [
        (cx - half, cy - half),
        (cx + half, cy - half),
        (cx + half, cy + half),
        (cx - half, cy + half),
    ]
    return _poly_moved(pts)


def test_mix_restitution_modes():
    assert CollisionParams().mode == "destroy"
    assert mix_restitution(0.2, 0.8) == pytest.approx(0.2)
    assert mix_restitution(0.2, 0.8, mode="min") == pytest.approx(0.2)
    assert mix_restitution(0.2, 0.8, mode="mul") == pytest.approx(0.16)
    assert mix_restitution(0.2, 0.8, mode="product") == pytest.approx(0.16)
    assert mix_restitution(0.2, 0.8, mode="avg") == pytest.approx(0.5)
    assert mix_restitution(0.2, 0.8, mode="mean") == pytest.approx(0.5)
    with pytest.raises(ValueError):
        mix_restitution(0.5, 0.5, mode="invalid")  # type: ignore[arg-type]


def test_circle_circle_separated_and_touching():
    a = _circle_moved(0.0, 0.0, 1.0)
    b_far = _circle_moved(5.0, 0.0, 1.0)
    assert compute_contact(a, b_far) is None

    # AABB nakładają się, ale koła nie (odległość sqrt(2)*1.5 > 2.0)
    b_diag = _circle_moved(1.5, 1.5, 1.0)
    assert compute_contact(a, b_diag) is None

    # Styk bez przenikania
    b_touch = _circle_moved(2.0, 0.0, 1.0)
    assert compute_contact(a, b_touch) is None


def test_circle_circle_overlap_and_concentric():
    a = _circle_moved(0.0, 0.0, 2.0)
    b = _circle_moved(3.0, 0.0, 1.5)
    c = compute_contact(a, b)
    assert isinstance(c, Contact)
    assert c.normal == pytest.approx((1.0, 0.0))
    assert c.depth == pytest.approx(0.5)
    assert c.point == pytest.approx((1.75, 0.0))

    # Koncentryczne koła: deterministyczna normalna jednostkowa
    b_same = _circle_moved(0.0, 0.0, 1.0)
    c_same = compute_contact(a, b_same)
    assert c_same is not None
    assert math.hypot(*c_same.normal) == pytest.approx(1.0)
    assert c_same.depth == pytest.approx(3.0)


def test_circle_polygon_edge_vertex_and_symmetry():
    sq = _square(0.0, 0.0, 1.0)  # [-1, 1] x [-1, 1]

    # Brak kontaktu mimo nakładania AABB (przy narożniku)
    c_miss = _circle_moved(1.8, 1.8, 1.0)
    assert compute_contact(c_miss, sq) is None

    # Kontakt ze ścianą prawą (x = 1)
    c_edge = _circle_moved(1.7, 0.2, 1.0)
    contact = compute_contact(c_edge, sq)
    assert contact is not None
    assert contact.normal == pytest.approx((-1.0, 0.0))
    assert contact.depth == pytest.approx(0.3)
    assert contact.point == pytest.approx((1.0, 0.2))

    # Symetria (polygon jako A, circle jako B)
    contact_rev = compute_contact(sq, c_edge)
    assert contact_rev is not None
    assert contact_rev.normal == pytest.approx((1.0, 0.0))
    assert contact_rev.depth == pytest.approx(0.3)
    assert contact_rev.point == pytest.approx((1.0, 0.2))

    # Kontakt z wierzchołkiem (1, 1)
    d = 0.5
    c_vert = _circle_moved(1.0 + d, 1.0 + d, 1.0)
    cv = compute_contact(c_vert, sq)
    assert cv is not None
    inv_s2 = -1.0 / math.sqrt(2.0)
    assert cv.normal == pytest.approx((inv_s2, inv_s2))
    assert cv.depth == pytest.approx(1.0 - math.sqrt(2.0) * d)
    assert cv.point == pytest.approx((1.0, 1.0))


def test_circle_center_inside_polygon():
    sq = _square(0.0, 0.0, 2.0)  # [-2, 2] x [-2, 2]
    # Środek przy górnej krawędzi (y = 1.5), najbliższa krawędź to górna (y = 2)
    circle = _circle_moved(0.0, 1.5, 1.0)
    c = compute_contact(circle, sq)
    assert c is not None
    # Normalna od koła (A) do wielokąta (B) przeciwna do normalnej zewnętrznej (0, 1) -> (0, -1)
    assert c.normal == pytest.approx((0.0, -1.0))
    assert c.depth == pytest.approx(1.5)
    assert c.point == pytest.approx((0.0, 2.0))


def test_polygon_polygon_sat_squares_overlap_03():
    sq_a = _square(0.0, 0.0, 1.0)     # x in [-1, 1]
    sq_b = _square(1.7, 0.0, 1.0)     # x in [0.7, 2.7] -> overlap 0.3
    c = compute_contact(sq_a, sq_b)
    assert c is not None
    assert c.depth == pytest.approx(0.3)
    assert c.normal == pytest.approx((1.0, 0.0))
    assert 0.7 <= c.point[0] <= 1.0
    assert c.point[1] == pytest.approx(0.0)


def test_polygon_polygon_sat_separated_with_overlapping_aabb():
    # Dwa romby o nachodzących AABB, ale rozłączne
    d1 = _poly_moved([(0.0, -1.0), (1.0, 0.0), (0.0, 1.0), (-1.0, 0.0)])
    d2 = _poly_moved([(1.6, 0.2), (2.6, 1.2), (1.6, 2.2), (0.6, 1.2)])
    assert d1[-1].intersects(d2[-1])
    assert compute_contact(d1, d2) is None


def test_polygon_polygon_vertex_edge_contact():
    # Romb A wbija prawy wierzchołek (1.2, 0.0) w lewą ścianę kwadratu B [1.0, 3.0] x [-1, 1]
    diamond = _poly_moved([(0.2, -1.0), (1.2, 0.0), (0.2, 1.0), (-0.8, 0.0)])
    sq = _square(2.0, 0.0, 1.0)
    c = compute_contact(diamond, sq)
    assert c is not None
    assert c.normal == pytest.approx((1.0, 0.0))
    assert c.depth == pytest.approx(0.2)
    assert c.point == pytest.approx((1.2, 0.0))


def test_unknown_shape_returns_none():
    a = _circle_moved(0.0, 0.0, 1.0)
    other = ("radial_sector", [0.0, 0.0], 2.0, [], Box(-2.0, -2.0, 2.0, 2.0))
    assert compute_contact(a, other) is None


def test_polygon_polygon_sat_containment_depth_and_normal():
    # Duży kwadrat A [-5, 5] x [-5, 5], mały kwadrat B [-4, -2] x [-1, 1] całkowicie wewnątrz A
    # Na osi X: d_pos = 5 - (-4) = 9, d_neg = -2 - (-5) = 3 -> krótsze wyjście w -X (depth=3, normal=(-1, 0))
    # Na osi Y: d_pos = 5 - (-1) = 6, d_neg = 1 - (-5) = 6
    big_a = _square(0.0, 0.0, 5.0)
    small_b = _square(-3.0, 0.0, 1.0)
    c = compute_contact(big_a, small_b)
    assert c is not None
    assert c.depth == pytest.approx(3.0)
    assert c.normal == pytest.approx((-1.0, 0.0))
