"""Korekcja pozycji ciał po kolizji (Baumgarte / slop + percent)."""

from sim.systems.collisions.types import BodyState, Contact
from sim.vectors.vec2d import vec_add, vec_mul, vec_sub


def correct_positions(
    a_state: BodyState,
    b_state: BodyState,
    contact: Contact,
    slop: float = 1e-3,
    percent: float = 0.8,
) -> float:
    """Rozsuwa ciała wzdłuż normalnej kontaktu proporcjonalnie do odwrotności mas.

    Aktualizuje `pos` w `a_state` i `b_state` przez przypisanie nowego wektora `Vec`
    (wyłącznie dla ciał nie-statycznych, tzn. `inv_mass > 0`).
    Zwraca wartość skalarną korekcji `corr` (0.0 gdy brak penetracji ponad `slop`
    lub oba ciała są statyczne).
    """
    total_inv_mass = a_state.inv_mass + b_state.inv_mass
    if total_inv_mass <= 0.0:
        return 0.0

    penetration = max(contact.depth - slop, 0.0)
    if penetration <= 0.0:
        return 0.0

    corr = (penetration / total_inv_mass) * percent
    correction = vec_mul(contact.normal, corr)

    if a_state.inv_mass > 0.0:
        a_state.pos = vec_sub(a_state.pos, vec_mul(correction, a_state.inv_mass))
    if b_state.inv_mass > 0.0:
        b_state.pos = vec_add(b_state.pos, vec_mul(correction, b_state.inv_mass))

    return corr
