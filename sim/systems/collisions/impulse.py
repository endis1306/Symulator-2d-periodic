"""Rozwiązywanie impulsów kolizji 2D z uwzględnieniem obrotu i progu spoczynku."""

from sim.systems.collisions.types import BodyState, Contact
from sim.vectors.vec2d import vec_add, vec_cross, vec_dot, vec_mul, vec_sub


def resolve_contact(
    a_state: BodyState,
    b_state: BodyState,
    contact: Contact,
    e: float,
    v_rest: float = 0.05,
) -> float:
    """Oblicza i aplikuje impuls normalny dla kontaktu między dwoma ciałami.

    Aktualizuje `vel` oraz `omega` w `a_state` i `b_state` (wyłącznie dla ciał
    nie-statycznych, tzn. z `inv_mass > 0` / `inv_I > 0`).
    Zwraca wartość impulsu normalnego `j` (0.0 gdy obiekty się rozchodzą
    lub oba są statyczne).
    """
    n = contact.normal
    r_a = vec_sub(contact.point, a_state.pos)
    r_b = vec_sub(contact.point, b_state.pos)

    # Prędkość punktu kontaktu: v_c = v + omega * perp(r), gdzie perp(r) = (-r.y, r.x)
    v_a_c = (
        a_state.vel[0] - a_state.omega * r_a[1],
        a_state.vel[1] + a_state.omega * r_a[0],
    )
    v_b_c = (
        b_state.vel[0] - b_state.omega * r_b[1],
        b_state.vel[1] + b_state.omega * r_b[0],
    )

    vn = vec_dot(vec_sub(v_b_c, v_a_c), n)
    if vn >= 0.0:
        return 0.0

    r_a_cross_n = vec_cross(r_a, n)
    r_b_cross_n = vec_cross(r_b, n)

    denom = (
        a_state.inv_mass
        + b_state.inv_mass
        + (r_a_cross_n * r_a_cross_n) * a_state.inv_I
        + (r_b_cross_n * r_b_cross_n) * b_state.inv_I
    )
    if denom <= 0.0:
        return 0.0

    effective_e = 0.0 if abs(vn) < v_rest else e
    j = -(1.0 + effective_e) * vn / denom

    impulse_vec = vec_mul(n, j)
    if a_state.inv_mass > 0.0:
        a_state.vel = vec_sub(a_state.vel, vec_mul(impulse_vec, a_state.inv_mass))
    if a_state.inv_I > 0.0:
        a_state.omega -= j * a_state.inv_I * r_a_cross_n

    if b_state.inv_mass > 0.0:
        b_state.vel = vec_add(b_state.vel, vec_mul(impulse_vec, b_state.inv_mass))
    if b_state.inv_I > 0.0:
        b_state.omega += j * b_state.inv_I * r_b_cross_n

    return j
