# Postęp: odbicia (aktualizowany po każdej fali)
- Gałąź / ostatni commit: `symulator-odbicia` / `2ad44fc`
- Fale ukończone: `0, 1` (PR 1–3 + `boundary.py` z PR 5; commity `69c09a7`, `99d3079`, `a90fc6b`, `c9068a0`, `2ad44fc`)
- W toku: `integrator` — Fala 2 (`resolver.py`, `sim/core/world.py`, `scenarios/bounce_*`)
- Do zrobienia: PR 4–5 (integracja z `World`), PR 6 (Fala 3: `convex`), weryfikacja końcowa
- Testy: `59 passed` (`PYTHONPATH=. pytest -q tests`), log referencyjny `seek_complex_scene` bez zmian: tak
- Znane problemy i decyzje do podjęcia: brak
