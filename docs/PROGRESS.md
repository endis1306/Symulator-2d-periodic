# Postęp: odbicia (aktualizowany po każdej fali)
- Gałąź / ostatni commit: `symulator-odbicia` / `9cbb696`
- Fale ukończone: `0, 1, 2, 3` (PR 1–6: `material.py`, `contact.py`, `impulse.py`, `correction.py`, `boundary.py`, konfiguracja/buildery/API na `SimObject`, `resolver.py`, integracja w `World`, scenariusze `bounce_two_balls`, `ball_in_box` i `bounce_many_objects`, `convex.py` + `Polygon.convex_parts_moved()` + integracja w `contact.py`; PR 6 w commicie `9cbb696`)
- W toku: brak (Fala 3 zweryfikowana przez `verifier-2`)
- Do zrobienia: ewentualne PR 7–8 poza obecnym zakresem
- Testy: `83 passed` (`PYTHONPATH=. python -m pytest -q tests`), log referencyjny `seek_complex_scene` bez zmian: tak
- Znane problemy i decyzje do podjęcia: brak
