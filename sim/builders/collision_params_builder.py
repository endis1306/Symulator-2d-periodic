from typing import Any, Dict

from sim.systems.collisions.types import CollisionParams


def build_collision_params(obj_def: Dict[str, Any]) -> CollisionParams:
    """Buduje CollisionParams z definicji obiektu (domyślnie tryb 'destroy')."""
    c_def = obj_def.get("collision")
    if c_def is None:
        return CollisionParams()
    if not isinstance(c_def, dict):
        raise TypeError("Sekcja 'collision' musi być słownikiem (dict).")

    allowed_keys = {"mode", "restitution", "friction"}
    unknown_keys = set(c_def.keys()) - allowed_keys
    if unknown_keys:
        raise ValueError(
            f"Nieznane klucze w sekcji 'collision': {sorted(unknown_keys)} "
            f"(dozwolone: {sorted(allowed_keys)})."
        )

    mode = c_def.get("mode", "destroy")
    if mode not in ("destroy", "bounce"):
        raise ValueError(f"Nieznany tryb kolizji '{mode}' (dozwolone: 'destroy', 'bounce').")

    try:
        restitution = float(c_def.get("restitution", 0.0))
        friction = float(c_def.get("friction", 0.0))
    except (ValueError, TypeError) as e:
        raise TypeError(f"Błąd konwersji typu w sekcji 'collision': {e}") from e

    if not (0.0 <= restitution <= 1.0):
        raise ValueError(f"Współczynnik 'restitution' musi być w przedziale [0, 1], otrzymano {restitution}.")
    if friction < 0.0:
        raise ValueError(f"Współczynnik 'friction' nie może być ujemny, otrzymano {friction}.")

    return CollisionParams(mode=mode, restitution=restitution, friction=friction)
