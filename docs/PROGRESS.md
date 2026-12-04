# Postęp: odbicia (aktualizowany po każdej fali)
- Gałąź / ostatni commit: `symulator-odbicia` / `78a6e18`
- Fale ukończone: `0, 1, 2` (PR 1–5: `material.py`, `contact.py`, `impulse.py`, `correction.py`, `boundary.py`, konfiguracja/buildery/API na `SimObject`, `resolver.py`, integracja w `World`, scenariusze `bounce_two_balls` i `ball_in_box`, testy integracyjne; commity `69c09a7`, `99d3079`, `a90fc6b`, `c9068a0`, `2ad44fc`, `c9b5067`, `78a6e18`)
- W toku: brak (Fala 2 zweryfikowana przez `verifier`)
- Do zrobienia: Fala 3 — PR 6 (`convex`: rozkład wielokątów niewypukłych), ewentualnie PR 7–8 (tarcie, sub-stepping, `TorusBoundary`), weryfikacja końcowa
- Testy: `71 passed` (`PYTHONPATH=. python -m pytest -q tests`), log referencyjny `seek_complex_scene` bez zmian: tak
- Znane problemy i decyzje do podjęcia: brak
