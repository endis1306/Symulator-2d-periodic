# AGENTS.md: reguły dla agentów (drone-sim-2d)

## Źródło prawdy

Zmiany dotyczące kolizji, odbić i sprężystości realizuj zgodnie z `docs/ODBICIA_PROJEKT.md`.
Jeśli kod jest sprzeczny z tym dokumentem albo dokument jest niejasny, **zatrzymaj się i zapytaj**, zamiast zgadywać.
Przed pracą przeczytaj sekcję 0 (decyzje) oraz sekcje związane ze swoim zadaniem (patrz „Podział prac").

## Zasady nienaruszalne

1. Domyślny tryb kolizji to `destroy`. Scenariusz referencyjny `scenarios/seek_complex_scene/` musi dawać identyczny log (`.log.jsonl`) jak przed zmianami.
2. Testy: `PYTHONPATH=. pytest -q tests`. Wszystkie 19 istniejących testów muszą przechodzić po każdej zmianie. Nie osłabiaj ani nie usuwaj istniejących testów.
3. Moduły w `sim/systems/collisions/` są czyste: bez importu `World` i `SimObject`.
4. Pozycję i prędkość zapisuj **przez przypisanie nowego `VecM`**, nigdy przez mutację w miejscu (`pos[0] += ...`). `Circle.moved()` zwraca ten sam obiekt co `positionXY`, więc mutacja zostawia nieaktualny `Box`. `omega` i prędkość zmieniaj tylko dla obiektów nie-statycznych (`inv_mass > 0`).
5. Nie zmieniaj formatu krotki zwracanej przez `moved()` (używają jej sensory i replayer). Dla części wypukłych użyj osobnej metody `Polygon.convex_parts_moved()`.
6. Tryb `bounce` nie niszczy ani nie usuwa obiektów. Początkowe nakładanie obiektów `bounce` daje tylko `RuntimeWarning`.
7. Zdarzenia kolizji w logu wyłącznie jako pole `"collision_events"` **wewnątrz** rekordu klatki z `World.serialize()`, nigdy jako osobna linia JSONL (`replay.py` traktuje każdą linię jako klatkę). Pole pomijaj, gdy jest puste.
8. `to_spec_dict()` dodaje klucz `collision` tylko gdy `mode != "destroy"`, żeby `serialize_init()` pasował do logu referencyjnego.

## Podział prac i własność plików

Każdy plik ma jednego właściciela. Nie edytuj plików innego workera.

| Worker | Własne pliki | Sekcje dokumentu |
|---|---|---|
| A: kontakty | `sim/systems/collisions/material.py`, `contact.py` + testy | 2.1, 3.1 |
| B: impuls | `impulse.py`, `correction.py` + testy | 3.2, 3.4 |
| C: granica | `boundary.py` + testy | 3.7 |
| D: konfiguracja | `DSL/*`, `sim/builders/*`, `sim/core/sim_object.py`, `sim/core/body_params.py` | 4, 5 (API kolizji klatki) |
| E: niewypukłe | `convex.py`, `sim/geometry/*` (tylko `Polygon`) + testy | 3.3 |
| F: integrator (po A–E) | `resolver.py`, `sim/core/world.py`, `scenarios/bounce_*` | 3.5, 3.6, 5 |

Kontrakt danych (`CollisionParams`, `Contact`, `BodyState`, `CollisionInfo`) tworzy koordynator w szkielecie pakietu przed startem workerów. Nie zmieniaj tych definicji bez uzgodnienia na tablicy.

## Definicja ukończenia

- nowe testy dla własnego zakresu (sekcja 6 dokumentu) przechodzą,
- 19 istniejących testów przechodzi,
- log referencyjny scenariusza `seek_complex_scene` bez zmian,
- brak zmian w plikach innych workerów.
