import math
import pytest

from sim.systems.collisions.correction import correct_positions
from sim.systems.collisions.impulse import resolve_contact
from sim.systems.collisions.types import BodyState, Contact
from sim.vectors.vec2d import vec_cross, vec_dot, vec_sub


def _ke_com(a: BodyState, b: BodyState, m_a: float, m_b: float) -> float:
    """Energia kinetyczna ruchu postępowego w układzie środka masy."""
    total_m = m_a + m_b
    v_com_x = (m_a * a.vel[0] + m_b * b.vel[0]) / total_m
    v_com_y = (m_a * a.vel[1] + m_b * b.vel[1]) / total_m
    va_rel_sq = (a.vel[0] - v_com_x) ** 2 + (a.vel[1] - v_com_y) ** 2
    vb_rel_sq = (b.vel[0] - v_com_x) ** 2 + (b.vel[1] - v_com_y) ** 2
    return 0.5 * m_a * va_rel_sq + 0.5 * m_b * vb_rel_sq


def test_head_on_equal_masses_e1_exchanges_velocities():
    a = BodyState(pos=(0.0, 0.0), vel=(2.0, 0.0), omega=0.0, inv_mass=1.0, inv_I=0.0)
    b = BodyState(pos=(2.0, 0.0), vel=(-1.0, 0.0), omega=0.0, inv_mass=1.0, inv_I=0.0)
    contact = Contact(normal=(1.0, 0.0), depth=0.0, point=(1.0, 0.0))

    j = resolve_contact(a, b, contact, e=1.0)

    assert j == pytest.approx(3.0)
    assert a.vel == pytest.approx((-1.0, 0.0))
    assert b.vel == pytest.approx((2.0, 0.0))


def test_head_on_equal_masses_e0_common_average_velocity():
    a = BodyState(pos=(0.0, 0.0), vel=(4.0, 0.0), omega=0.0, inv_mass=1.0, inv_I=0.0)
    b = BodyState(pos=(2.0, 0.0), vel=(-2.0, 0.0), omega=0.0, inv_mass=1.0, inv_I=0.0)
    contact = Contact(normal=(1.0, 0.0), depth=0.0, point=(1.0, 0.0))

    j = resolve_contact(a, b, contact, e=0.0)

    assert j == pytest.approx(3.0)
    assert a.vel == pytest.approx((1.0, 0.0))
    assert b.vel == pytest.approx((1.0, 0.0))


def test_head_on_equal_masses_e05_com_energy_ratio():
    m_a = 2.0
    m_b = 2.0
    a = BodyState(pos=(0.0, 0.0), vel=(3.0, 0.0), omega=0.0, inv_mass=1.0 / m_a, inv_I=0.0)
    b = BodyState(pos=(2.0, 0.0), vel=(-1.0, 0.0), omega=0.0, inv_mass=1.0 / m_b, inv_I=0.0)
    contact = Contact(normal=(1.0, 0.0), depth=0.0, point=(1.0, 0.0))

    ke_before = _ke_com(a, b, m_a, m_b)
    p_before = (m_a * a.vel[0] + m_b * b.vel[0], m_a * a.vel[1] + m_b * b.vel[1])

    e = 0.5
    resolve_contact(a, b, contact, e=e)

    ke_after = _ke_com(a, b, m_a, m_b)
    p_after = (m_a * a.vel[0] + m_b * b.vel[0], m_a * a.vel[1] + m_b * b.vel[1])

    assert p_after == pytest.approx(p_before, abs=1e-9)
    assert ke_after == pytest.approx((e ** 2) * ke_before, abs=1e-9)


def test_circle_hits_static_wall_e1_reverses_normal_preserves_tangent():
    ball = BodyState(pos=(0.0, 0.0), vel=(3.0, 4.0), omega=0.0, inv_mass=0.5, inv_I=0.5)
    wall = BodyState(pos=(1.0, 0.0), vel=(0.0, 0.0), omega=0.0, inv_mass=0.0, inv_I=0.0)
    contact = Contact(normal=(1.0, 0.0), depth=0.1, point=(1.0, 0.0))

    j = resolve_contact(ball, wall, contact, e=1.0)

    assert j > 0.0
    assert ball.vel == pytest.approx((-3.0, 4.0))
    assert wall.vel == (0.0, 0.0)
    assert wall.omega == 0.0


def test_off_center_hit_rotates_polygon_with_expected_omega_sign():
    # A (stojący) uderzony poza osią w punkcie (1, 1) przez B lecący w lewo; n = (1, 0)
    poly_a = BodyState(pos=(0.0, 0.0), vel=(0.0, 0.0), omega=0.0, inv_mass=1.0, inv_I=0.5)
    body_b = BodyState(pos=(2.0, 0.0), vel=(-2.0, 0.0), omega=0.0, inv_mass=1.0, inv_I=0.5)
    contact = Contact(normal=(1.0, 0.0), depth=0.05, point=(1.0, 1.0))

    r_a = vec_sub(contact.point, poly_a.pos)
    r_b = vec_sub(contact.point, body_b.pos)
    cross_a = vec_cross(r_a, contact.normal)
    cross_b = vec_cross(r_b, contact.normal)

    j = resolve_contact(poly_a, body_b, contact, e=0.8)

    assert j > 0.0
    # Impuls na A działa wzdłuż -n, więc znak omegaA jest przeciwny do cross2(rA, n)
    assert math.copysign(1.0, poly_a.omega) == -math.copysign(1.0, cross_a)
    # Impuls na B działa wzdłuż +n, więc znak omegaB jest zgodny z cross2(rB, n)
    assert math.copysign(1.0, body_b.omega) == math.copysign(1.0, cross_b)


def test_separating_bodies_no_impulse():
    a = BodyState(pos=(0.0, 0.0), vel=(-1.0, 0.5), omega=0.2, inv_mass=1.0, inv_I=1.0)
    b = BodyState(pos=(2.0, 0.0), vel=(1.0, -0.5), omega=-0.3, inv_mass=1.0, inv_I=1.0)
    contact = Contact(normal=(1.0, 0.0), depth=0.05, point=(1.0, 0.0))

    j = resolve_contact(a, b, contact, e=1.0)

    assert j == 0.0
    assert a.vel == (-1.0, 0.5)
    assert a.omega == 0.2
    assert b.vel == (1.0, -0.5)
    assert b.omega == -0.3


def test_v_rest_threshold_disables_restitution():
    a = BodyState(pos=(0.0, 0.0), vel=(0.02, 0.0), omega=0.0, inv_mass=1.0, inv_I=0.0)
    b = BodyState(pos=(2.0, 0.0), vel=(0.0, 0.0), omega=0.0, inv_mass=1.0, inv_I=0.0)
    contact = Contact(normal=(1.0, 0.0), depth=0.01, point=(1.0, 0.0))

    # |vn| = 0.02 < v_rest=0.05 -> e traktowane jako 0.0 -> wspólna prędkość 0.01
    j = resolve_contact(a, b, contact, e=1.0, v_rest=0.05)

    assert j == pytest.approx(0.01)
    assert a.vel == pytest.approx((0.01, 0.0))
    assert b.vel == pytest.approx((0.01, 0.0))


def test_static_static_returns_zero_without_error():
    a = BodyState(pos=(0.0, 0.0), vel=(0.0, 0.0), omega=0.0, inv_mass=0.0, inv_I=0.0)
    b = BodyState(pos=(1.0, 0.0), vel=(0.0, 0.0), omega=0.0, inv_mass=0.0, inv_I=0.0)
    contact = Contact(normal=(1.0, 0.0), depth=0.1, point=(0.5, 0.0))

    assert resolve_contact(a, b, contact, e=1.0) == 0.0
    assert correct_positions(a, b, contact) == 0.0


def test_correct_positions_reduces_depth_and_respects_slop_and_static():
    # Równe masy, percent=1.0 -> po korekcji głębokość <= slop
    a = BodyState(pos=(0.0, 0.0), vel=(0.0, 0.0), omega=0.0, inv_mass=1.0, inv_I=0.0)
    b = BodyState(pos=(1.8, 0.0), vel=(0.0, 0.0), omega=0.0, inv_mass=1.0, inv_I=0.0)
    r_sum = 2.0
    depth = r_sum - (b.pos[0] - a.pos[0])  # 0.2
    slop = 1e-3
    contact = Contact(normal=(1.0, 0.0), depth=depth, point=(0.9, 0.0))

    corr = correct_positions(a, b, contact, slop=slop, percent=1.0)
    remaining_depth = r_sum - vec_dot(vec_sub(b.pos, a.pos), contact.normal)

    assert corr > 0.0
    assert remaining_depth <= slop + 1e-12

    # Poniżej progu slop brak korekcji
    a_small = BodyState(pos=(0.0, 0.0), vel=(0.0, 0.0), omega=0.0, inv_mass=1.0, inv_I=0.0)
    b_small = BodyState(pos=(1.9995, 0.0), vel=(0.0, 0.0), omega=0.0, inv_mass=1.0, inv_I=0.0)
    c_small = Contact(normal=(1.0, 0.0), depth=0.0005, point=(1.0, 0.0))
    assert correct_positions(a_small, b_small, c_small, slop=1e-3, percent=0.8) == 0.0
    assert a_small.pos == (0.0, 0.0)
    assert b_small.pos == (1.9995, 0.0)

    # Ciało statyczne nie zmienia pozycji
    dyn = BodyState(pos=(0.0, 0.0), vel=(0.0, 0.0), omega=0.0, inv_mass=0.5, inv_I=0.0)
    stat = BodyState(pos=(1.0, 0.0), vel=(0.0, 0.0), omega=0.0, inv_mass=0.0, inv_I=0.0)
    c_wall = Contact(normal=(1.0, 0.0), depth=0.201, point=(1.0, 0.0))
    correct_positions(dyn, stat, c_wall, slop=1e-3, percent=0.8)
    assert stat.pos == (1.0, 0.0)
    assert dyn.pos == pytest.approx((-0.16, 0.0))
