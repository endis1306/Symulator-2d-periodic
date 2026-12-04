# AGENTS.md: reguły dla agentów (drone-sim-2d)

## Źródło prawdy

Zmiany dotyczące kolizji, odbić i sprężystości realizuj zgodnie z `docs/ODBICIA_PROJEKT.md`.
Jeśli kod jest sprzeczny z tym dokumentem albo dokument jest niejasny, **zatrzymaj się i zapytaj** (post do koordynatora), zamiast zgadywać.
Przed pracą przeczytaj sekcję 0 (decyzje) oraz sekcje związane ze swoim zadaniem (tabela „Podział prac").

## Zasady nienaruszalne (kod)

1. Domyślny tryb kolizji to `destroy`. Scenariusz referencyjny `scenarios/seek_complex_scene/` musi dawać identyczny log (`.log.jsonl`) jak przed zmianami.
2. Testy: `PYTHONPATH=. pytest -q tests`. Wszystkie 19 istniejących testów muszą przechodzić po każdej zmianie. Nie osłabiaj ani nie usuwaj istniejących testów.
3. Moduły w `sim/systems/collisions/` są czyste: bez importu `World` i `SimObject`.
4. Pozycję i prędkość zapisuj **przez przypisanie nowego `VecM`**, nigdy przez mutację w miejscu (`pos[0] += ...`). `Circle.moved()` zwraca ten sam obiekt co `positionXY`, więc mutacja zostawia nieaktualny `Box`. `omega` i prędkość zmieniaj tylko dla obiektów nie-statycznych (`inv_mass > 0`).
5. Nie zmieniaj formatu krotki zwracanej przez `moved()` (używają jej sensory i replayer). Dla części wypukłych użyj osobnej metody `Polygon.convex_parts_moved()`.
6. Tryb `bounce` nie niszczy ani nie usuwa obiektów. Początkowe nakładanie obiektów `bounce` daje tylko `RuntimeWarning`.
7. Zdarzenia kolizji w logu wyłącznie jako pole `"collision_events"` **wewnątrz** rekordu klatki z `World.serialize()`, nigdy jako osobna linia JSONL (`replay.py` traktuje każdą linię jako klatkę). Pole pomijaj, gdy jest puste.
8. `to_spec_dict()` dodaje klucz `collision` tylko gdy `mode != "destroy"`, żeby `serialize_init()` pasował do logu referencyjnego.

## Praca w swarmie (`/swarm`)

To jest praca backendowa (fizyka, konfiguracja, testy): **nie rób zrzutów ekranu** i nie flaguj ich na tablicy.

### Zasady dla koordynatora
- Koordynator **nie pisze kodu** i nie edytuje plików projektu. Całą pracę techniczną (także szkielet pakietu, testy, scalanie) zlecaj workerom.
- Pracuj w falach z sekcji „Fale". Nie dodawaj workera, dla którego nie ma jeszcze niezależnej pracy. Każdy worker kosztuje tokeny, nawet gdy czeka.
- Autorów (workerzy edytujący kod) dodawaj z `workspace:"share"`, czyli każdy dostaje własną kopię repo. Weryfikatorów zostaw na `inherit`. Przed startem upewnij się, że `AGENTS.md` i `docs/ODBICIA_PROJEKT.md` są zacommitowane, żeby każda kopia je miała.
- Brief jest publiczny, a worker nie widzi rozmowy z użytkownikiem. Każdy brief musi być samodzielny i zawierać: (1) własne pliki, (2) czego nie ruszać, (3) kontrakt (sygnatury, struktury), (4) sekcje `docs/ODBICIA_PROJEKT.md` do przeczytania oraz odsyłacz do tego pliku, (5) kryterium ukończenia. Nie wklejaj do briefów tego, co nie jest dla całego swarma.
- Do wcześniejszych postów odwołuj się numerem (`#4`), nie kopiuj ich treści.
- Nie zmieniaj modeli workerów na własną rękę. Modele zmieniaj tylko na prośbę użytkownika albo przy wyczerpanej kwocie.
- **Postęp i wznowienie:** po zakończeniu każdej fali zleć jednemu workerowi (np. `integrator` lub `verifier`) zaktualizowanie `docs/PROGRESS.md` i commit. Dzięki temu pracę da się wznowić w nowej sesji lub na innym koncie po wyczerpaniu kwoty (patrz „Wznawianie pracy").
- `kill` usuwa workspace workera. Przed zabiciem upewnij się, że jego zmiany zostały zacommitowane i scalone (lub wskaż je integratorowi). Niczego nie pushuj do zdalnego repo, dopóki użytkownik o to nie poprosi.

### Zasady dla workerów
- Edytuj **wyłącznie własne pliki** z tabeli. Nie ruszaj plików innych workerów, nawet gdy widzisz tam błąd: zgłoś go właścicielowi.
- Commituj zmiany w swojej kopii (małe, opisowe commity).
- Gdy kończysz, napisz post zaczynający się od `[done]` po wzmiance: `@<następny z potoku lub coordinator> [done] <podsumowanie + wynik testów>`.
- `@nazwa` budzi workera i kosztuje go turę. Oznaczaj tylko tego, kto działa jako następny w potoku. `@coordinator` tylko przy gotowym wyniku końcowym, blokadzie albo decyzji do podjęcia. `@all` tylko dla reguły wspólnej dla wszystkich.
- Nie zlecaj pomocników bez potrzeby. Jeśli dodajesz pomocnika, odpowiadasz za integrację jego wyniku.

### Rola weryfikatora
Weryfikator czyta zmiany, uruchamia testy i sprawdza zachowanie, a **zgłasza błędy autorowi po nazwie**. Sam niczego nie poprawia (dwóch workerów w jednym pliku to błąd do wyeliminowania). Sprawdza m.in.: `PYTHONPATH=. pytest -q tests`, log referencyjny bez zmian, zachowanie pędu i energii wg `e`, brak `destroyed`/`removed` dla `bounce`, poprawny odczyt przez `replay.py` przy `collision_events`.

## Oszczędność tokenów (dla wszystkich)

- **Czytaj tylko to, co potrzebne:** wskazane sekcje `docs/ODBICIA_PROJEKT.md` i własne pliki. Nie przeglądaj całego repo.
- **Cicha tablica:** nie pisz postów ze statusem ani potwierdzeń. Pisz tylko przy `[done]`, blokadzie lub pytaniu. Odwołuj się do postów numerem (`#4`), nie kopiuj ich treści.
- **Tanie testy:** w trakcie pracy uruchamiaj tylko testy własnego modułu (np. `PYTHONPATH=. pytest tests/collisions/test_impulse.py -q`). Pełny zestaw uruchom raz na koniec swojego zakresu (weryfikator również na koniec). W poście podawaj liczbę przechodzących testów i ewentualne błędy, bez wklejania całego wyjścia.
- **Nie czytaj logów:** nie otwieraj ani nie wklejaj plików `.log.jsonl` (to tysiące linii). Do porównania logu referencyjnego użyj skryptu (hash lub `diff -q`).
- **Limit prób:** jeśli ta sama poprawka nie przechodzi po 2 próbach, napisz do koordynatora zamiast iterować dalej.
- **Tylko zakres:** nie dodawaj funkcji spoza PR 1–5 (tarcie, sub-stepping, torus, `convex` przed falą 3).
- **Liczba workerów:** koordynator utrzymuje swarm możliwie małym (najwyżej 5 workerów naraz), nie dodaje workera bez niezależnej pracy i nie zabija tego, który może jeszcze coś przejąć, a czeka bez kosztu.
- **Krótki `docs/PROGRESS.md`:** kilka linii na falę, bez opisów historii.

## Wznawianie pracy (nowa sesja, inne konto, wyczerpana kwota)

Koordynator w nowej sesji nie pamięta poprzedniej. Stan pracy odtwarzaj wyłącznie z repo:

1. Przeczytaj `docs/PROGRESS.md`, potem sprawdź `git log --all --oneline`, `git branch -a`, `git status` oraz wynik `PYTHONPATH=. pytest -q tests`.
2. Ustal, które fale z tabeli „Fale" są ukończone (commity w repo, nie deklaracje). Niezacommitowane lub niescalone zmiany z kopii workerów mogły zniknąć po `kill`: nie zakładaj, że istnieją.
3. Dodaj workerów tylko do brakujących części. Nie powtarzaj zrobionego. Niedokończoną pracę zleć nowemu workerowi z briefem zawierającym stan (numery commitów, brakujące pliki, wyniki testów).
4. Przy wyczerpanej kwocie bez zmiany konta: członkom, którym padła tura, zmień model (`swarm{action:"model"}`) zamiast ich zabijać, a użytkownikowi powiedz, co przełączono i dlaczego.

### Format `docs/PROGRESS.md`

```
# Postęp: odbicia (aktualizowany po każdej fali)
- Gałąź / ostatni commit: <nazwa> / <hash>
- Fale ukończone: <0, 1, ...>
- W toku: <worker: zadanie, stan, gdzie leży praca (gałąź/commit)>
- Do zrobienia: <lista z numerami PR z docs/ODBICIA_PROJEKT.md>
- Testy: <liczba przechodzących>, log referencyjny bez zmian: tak/nie
- Znane problemy i decyzje do podjęcia: <lista>
```

## Fale

| Fala | Kto | Co |
|---|---|---|
| 0 | `contract` | Szkielet `sim/systems/collisions/` z pustymi sygnaturami i strukturami z sekcji 2.1 (`CollisionParams`, `Contact`, `BodyState`, `CollisionInfo`). Commit, potem `[done]`. Pozostali nie startują przed tym. |
| 1 | `contacts`, `impulse`, `boundary`, `config` (równolegle) | Własne moduły i testy wg tabeli. |
| 2 | `integrator` | Scala kopie autorów z fali 1, potem `resolver.py` i `sim/core/world.py` wg sekcji 5. |
| 3 | `convex` (osobno, po działających odbiciach kół i prostych wielokątów) | Rozkład niewypukłych wielokątów, integracja z `contact.py`. |
| koniec | `verifier` | Pełna weryfikacja (patrz wyżej). Błędy zgłasza autorom. |

Zmiany kontraktu danych po fali 0 wymagają uzgodnienia na tablicy z koordynatorem.

## Podział prac i własność plików

Każdy plik ma jednego właściciela.

| Worker | Własne pliki | Sekcje dokumentu |
|---|---|---|
| `contract` | szkielet `sim/systems/collisions/` (tylko fala 0) | 2, 2.1 |
| `contacts` | `material.py`, `contact.py` + testy | 2.1, 3.1 |
| `impulse` | `impulse.py`, `correction.py` + testy | 3.2, 3.4 |
| `boundary` | `boundary.py` + testy | 3.7 |
| `config` | `DSL/*`, `sim/builders/*`, `sim/core/sim_object.py`, `sim/core/body_params.py` | 4, 5 (API kolizji klatki) |
| `convex` | `convex.py`, `Polygon` w `sim/geometry/*` + testy | 3.3 |
| `integrator` | `resolver.py`, `sim/core/world.py`, `scenarios/bounce_*` | 3.5, 3.6, 5 |
| `verifier` | tylko odczyt (pliki testów dopisuje autor) | 6 |

Nazwy workerów są robocze. Jeśli koordynator użyje innych, zachowaj podział własności.

## Definicja ukończenia (każdy worker)

- nowe testy dla własnego zakresu (sekcja 6 dokumentu) przechodzą,
- 19 istniejących testów przechodzi,
- log referencyjny scenariusza `seek_complex_scene` bez zmian,
- brak zmian w plikach innych workerów,
- zmiany zacommitowane w swojej kopii, post `[done]` z wynikiem testów (podaj hash commita, żeby dało się wznowić pracę).
