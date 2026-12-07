# Plan napraw (drone-sim-2d)

Dokument roboczy (np. `docs/NAPRAWA.md`), kontynuacja `ODBICIA_PROJEKT.md`. Obejmuje punkty **5–17** z przeglądu kodu (numeracja z sekcji szczegółowych, tej z promptami). Punkty 1–4 (Box sektora, static `destroy`, zerowy wektor zamiaru, DSL) są poza tym plikiem.

Stan kodu, którego dotyczy analiza: gałąź `symulator-odbicia`, commit `9cbb696`, 83 testy. Analiza powstała z lektury kodu, **niczego nie uruchamiano**. Oznaczenia:

- **[LEKTURA]**: wynika wprost z kodu, nie uruchamiano.
- **[POMIAR]**: wymaga eksperymentu/benchmarku przed decyzją.

---

## 0. Jak czytać dokument

### 0.1 Skala ocen wariantów

Gdzie jest więcej niż jedno rozsądne rozwiązanie, wypisano warianty z oceną **1–5** dla atrybutów `[wydajność, pamięć, złożoność kodu, poprawność, dopasowanie do architektury]`.

**5 zawsze oznacza „najlepiej”**:

| Atrybut | 5 oznacza | 1 oznacza |
|---|---|---|
| Wydajność | najszybciej | najwolniej |
| Pamięć | najmniej pamięci/alokacji | najwięcej |
| Złożoność kodu | najprostszy kod (mało zmian) | bardzo skomplikowany |
| Poprawność | w pełni poprawne, odporne na przypadki brzegowe | ryzyko błędów/regresji |
| Architektura | w pełni zgodne z zasadami projektu (czyste moduły, jednokierunkowe zależności, log referencyjny bez zmian) | łamie zasady |

Oceny są moje i orientacyjne, a każdy wiersz ma uzasadnienie. Pole `Decyzja: [ ]` zostawiłem do wypełnienia.

### 0.2 Wspólny nagłówek promptów

Dołączaj na początku każdego promptu:

```
Kontekst: repo drone-sim-2d (Python ≥3.10), gałąź symulator-odbicia.
Zasady nienaruszalne: (a) `PYTHONPATH=. pytest -q tests` ma nadal dawać wszystkie
testy zielone (obecnie 83); (b) log referencyjny scenariusza seek_complex_scene i
test_start_of_run_matches_reference_log nie mogą się zmienić; (c) domyślny tryb
kolizji = "destroy" i jego ścieżka ma działać jak dotąd; (d) moduły
sim/systems/collisions/{convex,contact}.py nie mogą zawierać nawet w komentarzach
napisów "World" ani "SimObject" (pilnuje tego test_convex_and_contact_modules_are_pure);
(e) korekcje pozycji/prędkości obiektów zapisuj przez przypisanie NOWEGO VecM;
(f) komentarze i komunikaty po polsku; (g) do każdej zmiany dodaj test
regresyjny, który bez poprawki by padał; (h) wykonaj TYLKO wybrany wariant,
nie dokładaj zmian spoza zakresu; (i) geometria: styk (brzeg) NIE jest kolizją
ani „wewnątrz”; kolizja ⇔ głębokość przenikania > eps (eps = 1e-9); wariant
otwarty/domknięty dokładnie wg tabeli w sekcji A1 (jedyny dozwolony wyjątek od
(c) to przypadki styku). Granica świata (is_outside) jest
domknięta, a bounce bez boundary poza światem jest niszczony (sekcja A2). Na końcu pokaż wynik pytest.
```

### 0.3 Spis

| # | Temat | Kategoria | Waga | Wymaga decyzji? |
|---|---|---|---|---|
| 5 | `restore_from_state` niepełny | poprawność | średnia | tak |
| 6 | Orientacja wielokąta (CCW) | poprawność | niska–średnia | tak |
| 7 | Ear clipping / Hertel–Mehlhorn | poprawność/wydajność | niska | tak |
| 8 | Zdarzenia kolizji bez impulsu, tolerancja ściany, duplikat `apply` | poprawność | niska–średnia | tak |
| 9 | Kruchość `collision_helpers.py` | poprawność | niska | częściowo |
| 10 | Niespójności walidacji i drobne błędy | poprawność | niska | częściowo |
| 11 | `importlib` z konfiguracji | bezpieczeństwo | niska–średnia | tak |
| 12 | Widoki logiki N² na krok | wydajność | wysoka | tak |
| 13 | `Sensor.scan` | wydajność | średnia | tak |
| 14 | `point_in_poly`, detekcja `destroy` | wydajność | średnia | tak |
| 15 | Ścieżka `bounce` w `World`/solverze | wydajność/pamięć | średnia | tak |
| 16 | Mikro-wydajność (logger, rotor, silniki) | wydajność | niska | częściowo |
| 17 | Cykle referencji, `drop()` | zasoby | średnia | tak |
| A1 | Reguła otwarta/domknięta per funkcja (D1, D2) | poprawność | wysoka | zatwierdzone; wybór API (A1) |
| A2 | `Boundary.is_outside` (D5), `bounce` bez `boundary` | poprawność/architektura | średnia | zatwierdzone |
| A3 | Początek układu ściśle wewnątrz, wirniki na brzegu (D3, D4) | poprawność | średnia | zatwierdzone |

### 0.4 Zgodność z równoległością i GPU

Ocena z lektury kodu, bez pomiarów. Przy każdej zmianie (także nowej) ma być linia **GPU/równoległość**.

- **Równoległe światy na CPU** (osobny proces na świat): większość zmian jest neutralna. Świat należy budować wewnątrz procesu, bo domknięcia i lambdy logiki nie dają się serializować przez `pickle`.
- **GPU**: wymaga stanu w tablicach, np. `(światy, obiekty, 2)`, stałych rozmiarów z dopełnieniem i masek zamiast `if`, list i obiektów. Rdzeń fizyki, kolizji i sensorów trzeba będzie napisać od nowa; obecny kod posłuży jako wzorzec do testów.
- **float32**: `eps = 1e-9` nie działa przy współrzędnych rzędu 100 (krok liczby to ok. 7.6e-6). Tolerancja musi zależeć od typu i skali albo trzeba liczyć w float64.
- **Solver**: sekwencyjne impulsy z sortowaniem kontaktów nie przenoszą się wprost na GPU (potrzebny Jacobi lub kolorowanie grafu), a wyniki będą inne. Żaden punkt tego nie obejmuje.
- Port GPU porównywać z CPU z tolerancją, nie bit w bit.

---

## A. Zatwierdzone decyzje projektowe i wynikające z nich zadania

Sekcja dopisana po Twoich decyzjach. Zadania A1–A3 wyprzedzają punkty 9, 13, 14 i 6 (patrz sekcja 18).

### A0. Decyzje (zatwierdzone)

| ID | Decyzja |
|---|---|
| D1 | Styk (brzeg) nie wlicza się do obiektu. Kolizja ⇔ głębokość przenikania > `eps`. Punkt jest „wewnątrz” ⇔ jego odległość od brzegu > `eps`. Jedna stała `eps = 1e-9` w projekcie. |
| D2 | Reguła otwarta/domknięta jest przypisana **per funkcja** (tabela w A1). |
| D3 | Wirniki mogą leżeć na brzegu kształtu obiektu (montaż: reguła domknięta). |
| D4 | Początek układu wielokąta musi leżeć ściśle we wnętrzu. Na brzegu → `ValueError`. |
| D5 | Granica świata: decyzję „poza światem” podejmuje `Boundary.is_outside(box)`; reguła domknięta (styk = w świecie). Przyszły `TorusBoundary` zwróci zawsze `False`. |

Zmiana zasady (c) z nagłówka 0.2: ścieżka `destroy` ma działać jak dotąd **poza przypadkami styku**. Log referencyjny (pełne 3500 kroków, zniszczenie w kroku 3002) ma pozostać bez zmian.

---

### A1. Reguła otwarta/domknięta per funkcja

**GPU/równoległość:** częściowo zgodne. Reguły `<`/`<=` łatwo zapisać jako maski. Ryzyko: stała `GEOM_EPS = 1e-9` w float32; trzymać ją w jednym miejscu i pozwolić zależeć od typu.

**Pliki:** `sim/utils/collision_helpers.py`, `sim/systems/collisions/contact.py`, `sim/systems/collisions/boundary.py`, `sim/geometry/shape.py`, `sim/systems/engines/engines_control.py`.

#### Tabela reguł [LEKTURA]

| Funkcja (plik) | Reguła | Uwagi |
|---|---|---|
| `point_in_poly` (`collision_helpers`) | **dwie wersje**: `_open` (brzeg = na zewnątrz), `_closed` (brzeg = wewnątrz, dzisiejsze zachowanie) | Jedna funkcja klasyfikująca (zewnątrz/brzeg/wnętrze), obie wersje to cienkie nakładki (patrz 14a). |
| `point_in_circle` | **dwie wersje**: `_open` (`d < r − eps`), `_closed` (`d <= r + eps`) | |
| `circle_circle_collision` | otwarta: `d < r1 + r2 − eps` | Dziś `<= r1 + r2 + eps`. |
| `circle_polygon_collision` | otwarta: środek w `point_in_poly_open` **lub** `dist < r − eps` | Środek na krawędzi daje `dist = 0 < r − eps`, więc kolizja zachodzi poprawnie. |
| `polygon_polygon_collision` | otwarta | Zmiana semantyki, patrz 14b. |
| `shapes_collide` | otwarta (przez powyższe) | |
| `compute_contact*`, `_contact_circle_circle`, SAT (`contact.py`) | otwarta: `depth <= eps` → `None` | Dziś `depth <= 0`. |
| `_contact_circle_polygon`, gałąź „środek wewnątrz” | **domknięta** (`point_in_poly_closed`) | Środek koła na krawędzi ma dostać normalną tej krawędzi, a nie arbitralne `(1, 0)`. |
| `_pick_poly_contact_point` | **domknięta** | Wierzchołki podparcia leżące na brzegu drugiego kształtu mają się liczyć. |
| `WallBoundary.wall_contacts` | otwarta: `depth > eps` | Patrz 8b. |
| `Boundary.is_outside` | domknięta | Wyjątek od D1, patrz A2. |
| `ray_intersect_aabb/circle/polygon` (trafienie) | domknięta (`-eps <= u <= 1 + eps`) | Promień ma trafiać w powierzchnię, także w wspólny wierzchołek krawędzi. |
| `ray_intersect_polygon`, test „początek wewnątrz” | **domknięta** | Sensor leżący na powierzchni nie widzi tego obiektu, tak jak dla koła (`t0 > eps` odrzuca trafienie w t ≈ 0). Spójne zachowanie koło/wielokąt. |
| `segments_intersect` (walidacja samoprzecięć w `Polygon`, `check_vertices_on_nonadjacent_edges`) | domknięta | Wierzchołek leżący na innej krawędzi ma być odrzucony. |
| `Box.intersects` (broad-phase) | domknięta | Filtr zachowawczy, ma przepuszczać więcej niż test dokładny. |
| `point_in_local_shape` (montaż wirnika, `EnginesControl.sync`) | **domknięta** (D3) | Woła wersje `_closed`. |
| `Polygon`, krok 3 walidacji (początek układu) | **otwarta** (D4) | Woła `point_in_poly_open`. Patrz A3. |
| `_point_on_segment` | prymityw domknięty (klasyfikator „na brzegu”) | Jego `eps` wyznacza grubość pasa „brzeg”; patrz 9.3. |

#### Do wykonania

- [ ] Jedna stała `GEOM_EPS = 1e-9` w `collision_helpers.py`, używana przez funkcje z tabeli (moduły `contact.py` już importują z tego pliku).
- [ ] Funkcja klasyfikująca punkt względem wielokąta/koła; wersje `_open` i `_closed` jako nakładki.
- [ ] Migracja **wszystkich** wywołań `point_in_poly`/`point_in_circle` (miejsca: `contact.py` ×2, `collision_helpers.py` (`circle_polygon_collision`, `polygon_polygon_collision`, `ray_intersect_polygon`, `point_in_local_shape`, `point_in_shape`), `shape.py` (krok 3), `engines_control.py` przez `point_in_local_shape`).
- [ ] `circle_circle_collision`, `circle_polygon_collision`, `polygon_polygon_collision` (14b), `compute_contact*`: próg `eps` po stronie przenikania.
- [ ] Testy dla **każdej** funkcji z tabeli: styk → wynik zgodny z regułą, przenikanie 2e-9 → przeciwny wynik, skala geometrii ×1000.
- [ ] Porównanie pełnego logu `seek_complex_scene` (3500 kroków) przed i po.
- [ ] Zaznaczyć, że solver zostawia przenikanie do `slop = 1e-3` (> `eps`), więc ciała w spoczynku nadal mają „kolizję” (powiązane z punktem 8).

#### Warianty A1: API

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. Dwie jawne nazwy (`_open`/`_closed`), stara nazwa usunięta, wszystkie wywołania zmigrowane | 5 | 5 | 3 | 5 | 5 | Każde wywołanie jawnie wybiera regułę. Wymaga migracji, ale kompilator/testy wychwycą pominięte miejsca (`ImportError`). |
| B. Stara nazwa = domknięta (alias), nowa `_open` | 5 | 5 | 5 | 3 | 3 | Najmniej zmian, ale stara nazwa cicho zachowuje inne znaczenie, łatwo użyć niewłaściwej. |
| C. Jedna funkcja z parametrem `boundary_inclusive: bool` | 4 | 5 | 4 | 4 | 3 | Mniej funkcji, ale łatwo pomylić wartość domyślną. |

**Decyzja A1:** `[A]`

#### Prompt

```
[nagłówek 0.2]
Zadanie: zaimplementuj regułę otwarta/domknięta per funkcja wg tabeli w sekcji A1
dokumentu NAPRAWA.md (decyzje D1, D2). API: wariant <A|B|C>.
Jedna stała GEOM_EPS = 1e-9 w sim/utils/collision_helpers.py. Najpierw napisz testy
(styk, przenikanie 2e-9, skala ×1000) dla każdej funkcji z tabeli, potem zmień
kod. Zmigruj wszystkie wywołania point_in_poly/point_in_circle (contact.py,
collision_helpers.py, shape.py, engines_control.py przez point_in_local_shape).
NIE zmieniaj: ray_intersect_* (domknięte), segments_intersect, Box.intersects,
_point_on_segment, point_in_local_shape (domknięta, D3).
Na końcu: uruchom pełną symulację seek_complex_scene (3500 kroków) przed i po
zmianie i porównaj logi (zniszczenie w kroku 3002 musi pozostać). Jeśli log się
różni, zatrzymaj się i opisz różnicę.
```

---

### A2. `Boundary.is_outside` (D5) i `bounce` bez `boundary`

**GPU/równoległość:** zgodne. `is_outside` to cztery porównania, a `protected` to maska logiczna. Domknięta reguła bez `eps` nie dodaje problemu tolerancji.

**Pliki:** `sim/systems/collisions/boundary.py`, `sim/core/world.py`.

#### Decyzje

- Granica świata jest **domknięta**: obiekt na granicy (także stykający się z nią z zewnątrz) jest nadal w świecie, tak jak dotąd. To świadomy wyjątek od D1.
- Poza światem ⇔ `not world_box.intersects(box)`, bez `eps`.
- Obiekt `bounce` bez `boundary`, który wyleci poza świat, jest niszczony.
- A2b: zamknięte. Z `boundary` i bez niej obowiązuje ta sama reguła.

#### Stan w kodzie [LEKTURA]

Warunek `not self.world_box.intersects(...)` występuje w `World` cztery razy. W `next_state`, w gałęzi z `bounce`, obiekty `bounce` są pomijane także przy `boundary is None`, więc mogą wylecieć i być dalej symulowane. Na starcie taki obiekt poza światem jest niszczony.

#### Do wykonania

- [ ] Dodać `is_outside(box: Box) -> bool` do protokołu `Boundary`.
- [ ] `WallBoundary.is_outside`: `return not self.world_box.intersects(box)`.
- [ ] `World._is_outside(box)`: gdy `boundary is not None` → `boundary.is_outside(box)`, inaczej `not self.world_box.intersects(box)`.
- [ ] Zastąpić cztery wystąpienia warunku wywołaniem `_is_outside`.
- [ ] W `next_state`, w gałęzi z `bounce`:

```python
protected = obj1.static or (
    obj1.collisionParams.mode == "bounce" and self.boundary is not None
)
if not protected and self._is_outside(s1[-1]):
    destroy_events.append((1, obj1, None))
```

- [ ] Przyszły `TorusBoundary.is_outside` → zawsze `False` (zapisać w dokumentacji protokołu).

#### Testy

- [ ] Obiekt stykający się z granicą z zewnątrz → żyje.
- [ ] Obiekt `destroy` cały poza światem o 1e-6 → zniszczony.
- [ ] Bardzo mały obiekt wewnątrz świata → żyje.
- [ ] `bounce` bez `boundary` wylatuje w trakcie symulacji → zniszczony.
- [ ] `bounce` z `boundary` poza światem → nie jest niszczony.
- [ ] `static` poza światem → nie jest niszczony.

#### Prompt

```
[nagłówek 0.2]
Zadanie: wykonaj sekcję A2 dokumentu NAPRAWA_PROJEKT.md. Granica świata jest
domknięta (styk = w świecie, bez eps). Dodaj Boundary.is_outside i
World._is_outside, zastąp cztery wystąpienia `not self.world_box.intersects(...)`.
W gałęzi bounce next_state niszcz obiekt bounce poza światem, gdy boundary is None.
Dodaj testy z sekcji A2. Log referencyjny seek_complex_scene bez zmian.
```

---

### A3. Początek układu ściśle wewnątrz; wirniki na brzegu (D3, D4)

**GPU/równoległość:** neutralne. Walidacja działa tylko przy budowie świata, na CPU.

**Pliki:** `sim/geometry/shape.py`, `sim/systems/engines/engines_control.py`, `tests/test_collisions_convex.py`.

#### Do wykonania

- [ ] `Polygon._validate_and_ensure_ccw`, krok 3: użyć `point_in_poly_open`; komunikat: „Początek układu (0,0) musi leżeć we wnętrzu wielokąta (nie na krawędzi).”
- [ ] `EnginesControl.sync`: pozostaje wariant domknięty (D3), tylko jawnie przez `_closed` (A1).
- [ ] **Migracja istniejących testów.** W `tests/test_collisions_convex.py` kształty L mają początek układu w **wierzchołku** (punkt `(0,0)` jest na liście punktów obu kształtów), więc po D4 padną przy konstrukcji `Polygon`. Dotyczy testów `test_nonconvex_polygon_vs_nonconvex_polygon` (`l_shape`, `l_shape_2`, także `poly_a2/poly_b2`) i `test_resolve_collisions_disjoint_concave_polygons_without_collision_parts`. Receptura (geometria w świecie pozostaje identyczna, więc wartości oczekiwane się nie zmieniają):
  - `l_shape`: punkty `+ (1, 1)`, pozycja obiektu `− (1, 1)`;
  - `l_shape_2`: punkty `− (1, 1)`, pozycja obiektu `+ (1, 1)`.
  Po przesunięciu `(0,0)` leży ściśle we wnętrzu obu (w testach `theta = 0`). Pozycje w `BodyState` zaktualizować spójnie.
- [ ] Sprawdzić pozostałe `Polygon(...)` w testach i scenariuszach pod kątem początku układu na brzegu. Z lektury: `SEEKER_A_POINTS`, kwadraty `[-1,1]²` i prostokąt przeszkody w `test_collisions_integration.py` mają początek wewnątrz. Nie widziałem plików scenariuszy (`*.simdsl/json`), więc trzeba je sprawdzić skryptem.
- [ ] Test: wielokąt z `(0,0)` w wierzchołku i na środku krawędzi → `ValueError`; wirnik na końcu ramienia (na brzegu) → `sync` przechodzi.

**Korekta do punktu 6.** D4 eliminuje przypadek `cross = 0`, gdy początek leży **na odcinku** p0–p1, ale nie przypadek „na przedłużeniu prostej, poza odcinkiem” (wielokąt niewypukły). Zmiana na `signed_area` w punkcie 6 nadal jest potrzebna.

#### Prompt

```
[nagłówek 0.2]
Zadanie: (1) w Polygon._validate_and_ensure_ccw (sim/geometry/shape.py) krok 3:
użyj point_in_poly_open; początek układu na krawędzi lub wierzchołku → ValueError
z polskim komunikatem. (2) EnginesControl.sync zostaje z regułą domkniętą (wirnik
na brzegu kształtu dozwolony) — upewnij się, że woła wersje _closed. (3) Zmigruj
testy w tests/test_collisions_convex.py, które budują Polygon z (0,0) w
wierzchołku (test_nonconvex_polygon_vs_nonconvex_polygon,
test_resolve_collisions_disjoint_concave_polygons_without_collision_parts):
l_shape: punkty +(1,1), pozycja -(1,1); l_shape_2: punkty -(1,1), pozycja +(1,1).
Wartości oczekiwane bez zmian. (4) Przeskanuj scenariusze scenarios/**/*.simdsl|json
skryptem pod kątem wielokątów z (0,0) na brzegu i raportuj. Nowe testy: (0,0) w
wierzchołku/na krawędzi → ValueError; wirnik na brzegu kształtu → sync OK.
```

---

## 5. `restore_from_state` odtwarza stan niepełny

**GPU/równoległość:** wariant B pomaga, jeśli stan jest płaski (łatwy zbiorczy reset wielu światów). A neutralny, C i D nie pomagają.

**Pliki:** `sim/core/world.py`, `sim/core/sim_object.py`, `sim/systems/engines/engines_control.py`, `sim/systems/engines/rotor.py`.

### Stan w kodzie [LEKTURA]

`restore_from_state` odtwarza `positionXY`, `velocityXY`, `theta`, `omega` i flagi `static/destroyed/removed`. **Korekta względem mojego wcześniejszego przeglądu:** `accelerationXY`, `alpha` i `Logic._state["intention_vector"]` są wyłącznie *wyjściami* (fizyka liczy je od nowa z sił w każdym kroku), więc ich brak nie psuje trajektorii. Stan, który faktycznie wpływa na następny krok, a nie jest odtwarzany:

| Element | Gdzie | W logu klatki? |
|---|---|---|
| `Rotor.rotor_omega` | wirniki | tak (`engines[].rotor_omega`) |
| `_ml_state`: `u_thrust`, `u_yaw`, `u_yaw_filtered`, `vel_side_filtered`, `prev_vel_err` | `EnginesControl` | tak (`middle_level_control`) |
| `_ml_state["prev_omega"]` | `EnginesControl` | **nie** (`get_middle_level_control_state` go pomija) |
| `_ml_state["mode"]` | `EnginesControl` | tak, ale nie wpływa na dynamikę |

Dodatkowo `restore_from_state` kończy się `check_and_destroy_initial_collisions()`, które na klatce będącej już wynikiem symulacji może ponownie zniszczyć obiekty i zdublować zdarzenia `destroy`.

Dla scenariusza referencyjnego dron ma silniki, więc brak `rotor_omega`/filtrów oznacza skok sterowania po restore.

### Do wykonania

- [ ] Ustalić źródło prawdy do odtwarzania (wariant poniżej).
- [ ] Odtwarzać `rotor_omega` i `_ml_state` (w tym `prev_omega`).
- [ ] Dodać parametr `recheck_collisions: bool` (domyślnie zachować dotychczasowe zachowanie lub `False`, patrz decyzja 5b).
- [ ] Test równoważności: 300 kroków ciągłych vs 150 + restore + 150 (pozycje, prędkości, `theta`, `omega`, tolerancja 1e-9) dla obiektu z silnikami.

### Warianty 5a: skąd brać stan

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. Pola opcjonalne w logu klatki (flaga, np. `log_full_state`) + restore z nich | 4 | 3 | 3 | 4 | 4 | Log rośnie tylko przy fladze, referencyjny bez zmian. Restore z logu dokładny, ale format logu to kontrakt z replayerem. |
| B. Snapshot w pamięci: `World.snapshot()` / `World.restore_snapshot(s)` (metody `get_dynamic_state/set_dynamic_state` na `EnginesControl`, `Rotor`, `SimObject`), bez JSON | 5 | 3 | 3 | 5 | 4 | Najszybsze i dokładne, najlepsze pod `reset` w RL. Nie dotyka logu. Wymaga nowego API składowych. |
| C. Odtwarzanie z istniejących pól logu (`rotor_omega`, `middle_level_control`), `prev_omega := omega` | 5 | 5 | 5 | 2 | 4 | Zero zmian formatu, ale nie bit-w-bit (błąd `domega` w jednym kroku). |
| D. Tylko dokumentacja („restore przybliżony”) | 5 | 5 | 5 | 1 | 3 | Nic nie naprawia. |

Połączenie B (RL, dokładne) z C (wznowienie z pliku logu, przybliżone) jest możliwe, ale podwaja powierzchnię API.

**Decyzja 5a:** `[B]`

### Warianty 5b: `check_and_destroy_initial_collisions` w restore

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. Parametr `recheck_collisions=False` (domyślnie wyłączone) | 5 | 5 | 5 | 4 | 4 | Zmiana domyślnego zachowania, ale zgodna z intencją (klatka po symulacji jest już spójna). |
| B. Parametr, domyślnie `True` (zgodność wsteczna) | 5 | 5 | 5 | 3 | 5 | Nie zmienia nic, kto zna problem, ustawia `False`. |
| C. Usunąć wywołanie całkiem | 5 | 5 | 5 | 3 | 3 | Zepsuje restore do klatki startowej z nakładaniem (świeży świat). |

**Decyzja 5b:** `[B]`

### Prompt

```
[nagłówek 0.2]
Zadanie: napraw World.restore_from_state (sim/core/world.py).
Wariant 5a: <A|B|C|D>. Wariant 5b: <A|B|C>.
Stan wpływający na następny krok i niezapisywany dziś: Rotor.rotor_omega oraz
EnginesControl._ml_state (u_thrust, u_yaw, u_yaw_filtered, vel_side_filtered,
prev_vel_err, prev_omega). accelerationXY, alpha i intention_vector to wyjścia
(liczone od nowa) — nie odtwarzaj ich. Nie zmieniaj domyślnego formatu logu
referencyjnego (nowe pola tylko pod flagą). Test: 300 kroków ciągłych vs
150 + restore + 150 daje te same pozycje/prędkości/theta/omega (1e-9) dla obiektu
z silnikami; restore na klatce po zniszczeniach nie duplikuje zdarzeń.
```

---

## 6. Orientacja wielokąta wyznaczana wachlarzem od (0,0)

**GPU/równoległość:** pomaga (A): wsadowy SAT wymaga jednej orientacji. Koszt tylko przy budowie.

**Plik:** `sim/geometry/shape.py` (`Polygon._validate_and_ensure_ccw`).

### Stan w kodzie [LEKTURA]

Krok 4 liczy `cross(p0 − O, p1 − O)` względem początku układu i odwraca listę, gdy wynik jest ujemny. To jest poprawny test orientacji tylko wtedy, gdy trójkąt (O, p0, p1) ma ten sam znak co całość. Dla wielokąta niewypukłego, w którym (0,0) leży poza jądrem, pierwsza krawędź może mieć znak przeciwny. Gdy (0,0) leży na prostej przez p0–p1, wynik to 0 i lista nie jest odwracana nawet przy CW. Po decyzji D4 (sekcja A3) początek układu nie może leżeć na krawędzi, więc znika tylko przypadek „na odcinku p0–p1”. Przypadek „na przedłużeniu prostej, poza odcinkiem” (wielokąt niewypukły) zostaje, więc zmiana na `signed_area` nadal jest potrzebna. Skutek: `points` w CW, a konsumenci `moved()` zakładający CCW (`_contact_circle_polygon` przy środku koła wewnątrz wielokąta, ścieżka zapasowa `[shape]` w `_get_collision_parts`) dostają odwróconą normalną. `decompose_convex` sam normalizuje orientację, więc ścieżka części jest bezpieczna. Dla `seeker_A`/`seeker_B` (krzyże symetryczne względem (0,0)) problem się nie ujawnia. Wymaga reprodukcji testem [POMIAR].

### Do wykonania

- [ ] Wyznaczać orientację z `signed_area` (już zaimportowane z `convex.py` w innych miejscach, zero nowych zależności).
- [ ] Zdecydować, co z polem ≈ 0 (zdegenerowany wielokąt).
- [ ] Test: wielokąt niewypukły zawierający (0,0) poza jądrem, w kolejności CW i CCW, daje `signed_area > 0` i poprawną normalną kontaktu koło–wielokąt.
- [ ] Sprawdzić, że kolejność punktów `seeker_A/B` się nie zmienia (log referencyjny).

### Warianty

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. Zawsze `signed_area`; gdy < 0 → `reverse()`; pole ≈ 0 → `ValueError` | 5 | 5 | 5 | 5 | 5 | Standardowe i jednoznaczne. Jednorazowy koszt w konstruktorze. |
| B. Zostawić wachlarz, dodać asercję zgodności z `signed_area` (rzuca, gdy się różnią) | 5 | 5 | 4 | 3 | 4 | Odrzuca poprawne kształty, które dziś działają. |
| C. Wymagać CCW od użytkownika i rzucać błąd dla CW (bez odwracania) | 5 | 5 | 5 | 4 | 2 | Ryzyko złamania istniejących scenariuszy w CW; zmiana kontraktu. |

**Decyzja:** `[A]`

### Prompt

```
[nagłówek 0.2]
Zadanie: w Polygon._validate_and_ensure_ccw (sim/geometry/shape.py) wariant <A|B|C>.
Orientację wyznaczaj z signed_area (sim/systems/collisions/convex.py), nie z
wachlarza od (0,0). Dla |pole| <= eps rzuć ValueError. Test: wielokąt niewypukły
z (0,0) poza jądrem, wejście CW i CCW → po konstrukcji signed_area(points) > 0;
koło ze środkiem wewnątrz takiego wielokąta daje poprawną normalną w
_contact_circle_polygon (porównaj z wersją wypukłą). Kolejność punktów seeker_A/B
bez zmian.
```

---

## 7. Ear clipping i Hertel–Mehlhorn

**GPU/równoległość:** 7a-A pomaga: mniej zdegenerowanych części to mniej dopełniania tablic. 7b neutralne, bo rozkład liczony jest raz na CPU.

**Plik:** `sim/systems/collisions/convex.py`.

### Stan w kodzie [LEKTURA] + hipotezy [POMIAR]

1. W przebiegu nieścisłym (`strict=False`) akceptowane są uszy z `cr ≈ 0`. Mogą powstać trójkąty o zerowym polu. `is_convex` zwraca `False` dla pola ≤ eps, więc takiego trójkąta nie da się scalić i zostaje jako część zerowej szerokości. W SAT daje to oś o zerowej długości krawędzi (pomijana przez `elen > _EPS`), więc skutek jest prawdopodobnie nieszkodliwy. Wymaga reprodukcji.
2. `Polygon` odrzuca współliniowe *kolejne* wierzchołki, ale nie wierzchołek leżący na przekątnej innego fragmentu (stąd przebieg nieścisły).
3. `_merge_hertel_mehlhorn` po każdym scaleniu zaczyna skan od początku. Koszt rośnie wielomianowo z liczbą wierzchołków. Dla ~20 wierzchołków nieistotne; ograniczenia na liczbę wierzchołków nie ma.

To pozycja o niskim priorytecie; rozkład liczony jest raz w konstruktorze.

### Do wykonania

- [ ] Odtworzyć testem wielokąt wymuszający `strict=False` i sprawdzić, czy powstają części zerowego pola.
- [ ] Zdecydować, co robić z takimi częściami.
- [ ] Zdecydować, czy optymalizować `_merge_hertel_mehlhorn`.
- [ ] Test „grzebień” 60 wierzchołków: suma pól części = pole wielokąta, wszystkie części wypukłe, czas < 1 s.

### Warianty 7a: zdegenerowane części

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. Odfiltrować trójkąty \|pole\| ≤ eps po triangulacji i usunąć współliniowe wierzchołki części po scaleniu | 4 | 4 | 4 | 5 | 5 | Lokalna zmiana w `convex.py`, suma pól zachowana. |
| B. Tylko przebieg ścisły; przy braku ucha rzucać `ValueError` | 5 | 5 | 5 | 3 | 4 |  |
| C. Biblioteka (`mapbox_earcut`/`shapely`) | 4 | 3 | 4 | 4 | 2 | Nowa zależność, inne zachowanie numeryczne, inny kod do testów. |
| D. Nic (gdy test pokaże brak skutków) | 5 | 5 | 5 | 3 | 5 | Uzasadnione tylko po pomiarze. |

**Decyzja 7a:** `[ ]`

### Warianty 7b: skan scalania

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. Mapa krawędź → część, scalanie bez restartu | 5 | 4 | 2 | 4 | 5 | Najszybsze, najwięcej kodu i ryzyka błędów indeksów. |
| B. Restart, ale po `break` wracać do indeksu ostatniego scalenia | 4 | 5 | 4 | 4 | 5 | Mała zmiana, część zysku. |
| C. Zostawić (limit liczby wierzchołków w walidacji) | 3 | 5 | 5 | 4 | 4 | Wystarczy, jeśli kształty to dziesiątki wierzchołków. |

**Decyzja 7b:** `[ ]`

### Prompt

```
[nagłówek 0.2]
Zadanie: sim/systems/collisions/convex.py. Najpierw napisz test odtwarzający
wielokąt wymuszający strict=False (wierzchołek na przekątnej) i sprawdź, czy
powstają części o zerowym polu; wynik opisz. Potem wykonaj 7a: <A|B|C|D>
i 7b: <A|B|C>. Zachowaj: suma pól części == pole wielokąta (rel=1e-9),
każda część wypukła i CCW, kolejność części dla seeker_A bez zmian (test
test_collisions_convex.py). Test „grzebień” 60 wierzchołków < 1 s.
Moduł nie może zawierać napisów "World"/"SimObject".
```

---

## 8. Zdarzenia kolizji bez impulsu, tolerancja ściany, duplikat `apply`

**GPU/równoległość:** 8a-C to redukcja `max` po iteracjach, da się zwektoryzować. 8b-B lepsze dla float32, o ile próg uwzględni typ. 8c-A i B zostawiają jedną ścieżkę do przeniesienia.

**Pliki:** `sim/systems/collisions/resolver.py`, `boundary.py`, `tests/test_collisions_boundary.py`.

### Stan w kodzie

- [LEKTURA] `pair_acc`/`wall_acc` powstają dla każdego kontaktu, także gdy `resolve_contact` zwrócił 0 (ciała się rozchodzą, próg `v_rest`, korekcja tylko pozycyjna). Każdy taki kontakt trafia do `per_object` i `collision_events`.
- [LEKTURA] `WallBoundary.wall_contacts` używa ścisłego `<`/`>` bez tolerancji. Po korekcji (`slop=0`, `percent=1`) pozycja z dokładnością do zaokrągleń leży na ścianie, więc `cx − r < minx` może być prawdziwe o ~1e-16.
- [POMIAR] Czy `ball_in_box` po wygaszeniu prędkości zgłasza `has_collided()==True` co klatkę. Jeśli tak, `has_collided()` jest dla RL szumem (kara za kolizję w każdym kroku). Test `test_ball_in_box_thousand_steps` wymaga tylko `wall_hits > 0`, więc tego nie wychwyci.
- [LEKTURA] `WallBoundary.apply` duplikuje logikę solvera (impuls + korekcja) i jest używane tylko w `tests/test_collisions_boundary.py` oraz nie jest wołane z `World`.

### Do wykonania

- [ ] Eksperyment: `ball_in_box`, ile klatek z `has_collided()` po 500. kroku.
- [ ] Wybrać kryterium „zdarzenia kolizji” (8a).
- [ ] Dodać tolerancję do `wall_contacts` (8b).
- [ ] Rozstrzygnąć los `WallBoundary.apply` (8c).

### Warianty 8a: kiedy rejestrować zdarzenie

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. Bez zmian | 5 | 4 | 5 | 2 | 5 | Szum przy spoczynku. |
| B. Tylko gdy suma impulsu > 0 | 5 | 5 | 5 | 3 | 5 | Ucisk w spoczynku nie jest „kolizją”, ale pomija kontakt z głębokim przenikaniem bez impulsu (np. rozchodzące się, nadal nachodzące ciała). |
| C. Impuls > 0 **lub** głębokość > `slop` w którejkolwiek iteracji | 5 | 5 | 4 | 4 | 5 | Łapie realne kontakty, odfiltrowuje spoczynek na granicy. Wymaga trzymania maksymalnej głębokości w akumulatorze. |
| D. Zostawić wszystkie i dodać do `CollisionInfo` pole `resting: bool` (domyślnie `False`) | 4 | 4 | 3 | 4 | 3 | Nic nie ginie, konsument filtruje sam. Zmiana typu `CollisionInfo` (frozen dataclass, używany w testach przez `==`). |

**Decyzja 8a:** `[ ]`

### Warianty 8b: tolerancja ściany

Kierunek zatwierdzony (D1): kontakt ⇔ `depth > eps`. Wariant C (ścisłe `<` bez tolerancji) odpada. Do wyboru zostaje stała vs względna.

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. Stała `depth > 1e-9` w `wall_contacts` | 5 | 5 | 5 | 4 | 5 | Prosto; nie skaluje się przy dużych światach. |
| B. Tolerancja względna: `1e-9 * max(1, rozmiar świata)` | 5 | 5 | 4 | 5 | 4 | Odporna na skalę; wymaga znania rozmiaru (jest w `world_box`). |
| C. Brak (zostaje ścisłe `<`) | 5 | 5 | 5 | 2 | 5 | Szum możliwy. |

**Decyzja 8b:** `[ ]`

### Warianty 8c: `WallBoundary.apply`

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. Usunąć, przepisać testy `test_collisions_boundary.py` na `resolve_collisions` | 5 | 5 | 3 | 5 | 5 | Jedna ścieżka prawdy; praca nad testami (kilkanaście). |
| B. Zostawić `apply` jako cienką nakładkę wołającą wspólną funkcję z solvera | 5 | 5 | 3 | 5 | 4 | Zachowuje API protokołu `Boundary` (przyszły `TorusBoundary`). |
| C. Zostawić duplikat, dopisać komentarz | 5 | 5 | 5 | 2 | 2 | Dwie ścieżki mogą się rozjechać. |

Uwaga: protokół `Boundary` deklaruje `apply`; przy A trzeba go usunąć także z protokołu i z planu torusa w `ODBICIA_PROJEKT.md`.

**Decyzja 8c:** `[ ]`

### Prompt

```
[nagłówek 0.2]
Zadanie: sim/systems/collisions/{resolver,boundary}.py. Najpierw eksperyment:
scenariusz ball_in_box, po 500. kroku policz klatki z has_collided()==True i
wypisz wynik. Potem: 8a wariant <A|B|C|D>, 8b <A|B|C>, 8c <A|B|C>.
Nie zmieniaj semantyki test_bounce_two_balls_* (pęd, energia wg e) ani
test_ball_in_box_thousand_steps. Test regresyjny: obiekt spoczywający przy ścianie
(v=0) przez 100 klatek nie zgłasza kolizji (zgodnie z wybranym kryterium).
```

---

## 9. Kruchość `collision_helpers.py`

**GPU/równoległość:** jawna obsługa równoległego promienia pomaga (maska zamiast NaN). 9.3-A (odległość geometryczna) łatwiej skalować do float32. Importy neutralne.

**Plik:** `sim/utils/collision_helpers.py`.

### Stan w kodzie [LEKTURA]

1. Plik używa `Tuple`, `Any` i `math`, ale importuje je pośrednio przez `from sim.vectors.vec2d import *` (bez `__all__` eksportowane są też `math`, `Tuple`, `Any`). Zmiana importów w `vec2d.py` zepsuje moduł.
2. `ray_intersect_aabb`: gdy `|d| ≤ eps`, `inv = inf`, a `(box.min − o) * inf` daje NaN dla `box.min == o` (0·inf). `min/max` z NaN zależą od kolejności argumentów, więc wynik bywa przypadkowy.
3. `_point_on_segment` używa bezwzględnego eps na nienormalizowanym iloczynie wektorowym; zachowanie zależy od długości odcinka i skali świata. Funkcja jest używana w `point_in_poly` (więc w ścieżce `destroy`) i w walidacji `Polygon`.

### Do wykonania

- [ ] 9.1 Jawne importy (bez wariantów).
- [ ] 9.2 Jawna obsługa równoległości w `ray_intersect_aabb`.
- [ ] 9.3 Zdecydować o tolerancji w `_point_on_segment`.
- [ ] Testy: promień z początkiem na krawędzi boxa i `dx=0`; skalowanie geometrii ×1000 daje te same wyniki logiczne.

### Warianty 9.3

Po A1 `_point_on_segment` jest prymitywem domkniętym (klasyfikator „na brzegu”), a jego `eps` wyznacza grubość pasa brzegowego, który wersja `_open` traktuje jako „nie wewnątrz”. Dlatego wariant A (tolerancja jako odległość geometryczna) jest bardziej uzasadniony niż przed D1. Wybór nadal Twój.

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. Dzielić iloczyn wektorowy przez \|b−a\| (odległość punktu od prostej w jednostkach długości) | 4 | 5 | 4 | 5 | 4 | Tolerancja = odległość geometryczna. Zmienia wynik dla bardzo długich/krótkich odcinków względem dziś. |
| B. Tolerancja względna skalowana długością odcinka (`eps * max(1, len²)`) | 4 | 5 | 4 | 4 | 4 | Zbliżone do A, mniej intuicyjne. |
| C. Zostawić | 5 | 5 | 5 | 2 | 5 | Brak ryzyka regresji. |

Ryzyko: `point_in_poly` jest w ścieżce `destroy`. Zmiana eps może przesunąć granicę „na krawędzi = wewnątrz” o ułamki 1e-9. Log referencyjny (3002 kroki) prawdopodobnie bez zmian, ale test porównuje tylko 150 kroków, więc warto porównać cały log [POMIAR].

**Decyzja 9.3:** `[ ]`

### Prompt

```
[nagłówek 0.2]
Zadanie: posprzątaj sim/utils/collision_helpers.py: (1) zamień `import *` na
jawne importy (math, Tuple, Any, Vec, vec_sub, vec_cross, vec_dot, vec_len,
to_vec2); (2) w ray_intersect_aabb obsłuż równoległość jawnie (|d|<=eps: gdy o
poza [min,max] → None, w przeciwnym razie pomiń slab) zamiast mnożenia przez inf;
(3) _point_on_segment: wariant <A|B|C>. Testy: promień z początkiem na krawędzi
boxa i dx=0; geometria ×1000 daje te same wyniki logiczne. Dodatkowo uruchom pełną
symulację seek_complex_scene (3500 kroków) przed i po zmianie i porównaj logi.
```

---

## 10. Niespójności walidacji i drobne błędy

**GPU/równoległość:** neutralne. 10c: zapis zdarzeń powinien dać się wyłączyć, bo to praca po stronie CPU.

**Pliki:** `sim/systems/sensors/sensor.py`, `sim/utils/views.py`, `sim/systems/logic/logic_loader.py`, `DSL/configs.py`, `DSL/dsl_to_validated_json.py`, `dsl_to_json.py`, `sim/builders/build_world.py`.

### Podpunkty

| ID | Problem [LEKTURA] | Rozwiązanie jednoznaczne? |
|---|---|---|
| 10.1 | `Sensor.sync`: drugi test sprawdza `get_object_id` zamiast `get_object_positionXY` (komunikat też błędny) | tak |
| 10.2 | `make_simobject_view` czyta `bodyParams.drag_lin`, a atrybut nie istnieje (jest `drag_lin_forward/side`), więc `None` | tak |
| 10.3 | `logic_loader`: komunikat „2 argumenty”, kod wymaga 3 (`so_view, sos_view, params`) | tak |
| 10.4 | `RotorConfig.tau_motor gt=0`, a `Rotor` i test dopuszczają 0 | tak (relaksacja configu; zaostrzenie domeny złamałoby `test_rotor_thrust`) |
| 10.5 | `SensorConfig.fov gt=0`, a `RadialSector` i test dopuszczają 0 | tak (relaksacja configu → `ge=0`) |
| 10.6 | `SensorConfig.category` wymagane, builder traktuje jako opcjonalne | wariant (10a) |
| 10.7 | Brak `extra="forbid"` poza `CollisionConfig`/`BoundaryConfig` | wariant (10b) |
| 10.8 | `log_collision_events` niedostępne z konfiguracji | wariant (10c) |
| 10.9 | `convert_dsl_to_json` rzuca `SystemExit` z funkcji bibliotecznej | wariant (10d) |

### Warianty 10a: `SensorConfig.category`

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. `Optional[str] = None` | 5 | 5 | 5 | 5 | 5 | Zgodne z `Sensor`/`build_sensor`. |
| B. Zostawić wymagane (i wymusić w builderze) | 5 | 5 | 4 | 3 | 3 | Zmienia kontrakt builderów i testów. |

**Decyzja 10a:** `[ ]`

### Warianty 10b: `extra="forbid"`

Uwaga: **DSL dopisuje klucz `type`** do elementów `engines`/`sensors` (`normalize_call` zwraca `{"type": ..., ...}`), a `RotorConfig`/`SensorConfig` nie mają pola `type`. Dziś pydantic po cichu je gubi. `extra="forbid"` wprost na tych modelach **złamałoby konwersję DSL → JSON** (`seek_complex_scene`).

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. `forbid` wszędzie + `model_validator(mode="before")` usuwający `type` z rotorów/sensorów | 5 | 5 | 3 | 5 | 4 | Pełna ochrona przed literówkami. Wymaga ostrożności przy `LogicConfig` i `ShapeBase` (`__call__`). |
| B. `forbid` tylko na `SimObjectConfig`, `WorldConfig`, `BodyParamsConfig` | 5 | 5 | 4 | 4 | 4 | Chroni najczęstsze literówki (klucze obiektu), omija pułapkę `type`. |
| C. Ostrzeżenie zamiast błędu (`warnings.warn` w walidatorze `before`) | 5 | 5 | 3 | 3 | 3 | Nie psuje starych plików, ale łatwo przeoczyć. |
| D. Nic | 5 | 5 | 5 | 2 | 5 | Literówka w kluczu jest po cichu ignorowana. |

W każdym wariancie `seek_complex_scene.json` musi się odtworzyć bit-w-bit (`test_simdsl_matches_json`).

**Decyzja 10b:** `[ ]`

### Warianty 10c: `log_collision_events` z configu

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. `log_collision_events: bool = False` w `WorldConfig` (JSON dostaje klucz tylko gdy `True`) | 5 | 5 | 4 | 5 | 5 | Zachowuje `exclude_none` i referencyjny JSON, jeśli domyślnie `None` zamiast `False`. Uwaga: `False` pojawi się w `model_dump` i złamie `test_simdsl_matches_json`, więc użyć `Optional[bool] = None`. |
| B. Tylko argument funkcji `build_world(cfg, log_collision_events=...)` | 5 | 5 | 5 | 4 | 3 | Bez zmian DSL, ale ustawienie nie mieszka w scenariuszu. |

**Decyzja 10c:** `[ ]`

### Warianty 10d: `SystemExit`

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. Własny wyjątek (`ConfigValidationError`) w bibliotece; `SystemExit` tylko w `dsl_to_json.py` | 5 | 5 | 4 | 5 | 5 | Funkcję da się testować i wołać z innych skryptów. |
| B. Przepuścić `pydantic.ValidationError` bez opakowania | 5 | 5 | 5 | 4 | 4 | Najprościej; traci się polski komunikat. |
| C. Zostawić | 5 | 5 | 5 | 2 | 2 | Test musi łapać `SystemExit`. |

**Decyzja 10d:** `[ ]`

### Prompt

```
[nagłówek 0.2]
Zadanie: wykonaj poprawki 10.1–10.5 jak opisano (Sensor.sync sprawdza
get_object_positionXY; views: drag_lin_forward/drag_lin_side zamiast drag_lin;
komunikat logic_loader zgodny z 3 argumentami pozycyjnymi; DSL/configs.py:
RotorConfig.tau_motor ge=0, SensorConfig.fov ge=0). Dodatkowo: 10a <A|B>,
10b <A|B|C|D>, 10c <A|B>, 10d <A|B|C>.
UWAGA do 10b: DSL dopisuje klucz "type" do elementów engines/sensors
(normalize_call), a RotorConfig/SensorConfig nie mają pola type — forbid na nich
wymaga wcześniejszego usunięcia "type". LogicConfig i ShapeBase mają walidatory
before (params "płaskie", "__call__"): nie złam ich.
Test_simdsl_matches_json i test_scenarios_simdsl_match_json muszą dawać identyczny
JSON. Dodaj test dla każdego punktu (np. literówka w kluczu obiektu → błąd).
```

---

## 11. Ładowanie kodu z konfiguracji

**GPU/równoległość:** allowlista neutralna. Funkcja `custom` wołana osobno dla obiektu blokuje GPU; polityka będzie potrzebować interfejsu wsadowego.

**Plik:** `sim/systems/logic/logic_loader.py`.

### Stan w kodzie [LEKTURA]

`importlib.import_module(params["logic_module"])` na dowolnej nazwie z JSON-a. Wczytanie cudzego scenariusza wykonuje dowolny moduł z `sys.path` (kod modułu uruchamia się przy imporcie). README mówi, że `custom` to miejsce na polityki uczone, więc rozwiązanie nie może ich blokować (w repo jest pakiet `sim/plugins/`).

### Do wykonania

- [ ] Wybrać mechanizm ograniczenia.
- [ ] Zapewnić, że `seek_complex_scene` (`sim.systems.logic.my_module`) nadal działa.
- [ ] Test: moduł spoza listy (np. `os`) odrzucony **przed** importem.
- [ ] Opis w README.

### Warianty

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. Allowlista prefiksów (domyślnie `sim.systems.logic`, `sim.plugins`; rozszerzalna zmienną środowiskową) | 5 | 5 | 5 | 4 | 4 | Mała zmiana. Prefiks sprawdzać jako `==` lub `startswith(prefix + ".")`, inaczej `sim.systems.logic_evil` przejdzie. |
| B. Rejestr funkcji (dekorator `@register_logic("nazwa")`, w configu `logic_function = "nazwa"`) | 5 | 5 | 2 | 5 | 3 | Najczystsze, ale zmienia format scenariuszy i DSL; trzeba nadal skądś zaimportować moduł z rejestracją. |
| C. Tylko ostrzeżenie w README | 5 | 5 | 5 | 1 | 5 | Nic nie chroni. |
| D. Wczytywanie wyłącznie ze ścieżki plików w katalogu projektu (bez importu po nazwie) | 5 | 5 | 3 | 3 | 2 | Odchodzi od konwencji pakietów. |

Ważne ograniczenie: allowlista chroni przed *nazwą* modułu, a nie przed kodem w dozwolonym pakiecie. Nie jest to piaskownica.

**Decyzja:** `[ ]`

### Prompt

```
[nagłówek 0.2]
Zadanie: sim/systems/logic/logic_loader.py, wariant <A|B|C|D>.
Dla A: domyślne prefiksy ["sim.systems.logic", "sim.plugins"], rozszerzalne
zmienną środowiskową SIM_LOGIC_ALLOWED_PREFIXES (rozdzielona przecinkami).
Dopasowanie: nazwa == prefiks lub zaczyna się od prefiks + "." (nie goły
startswith). Sprawdzenie PRZED importlib.import_module. Komunikat po polsku.
Testy: "os" odrzucone przed importem (monkeypatch importlib, asercja że nie
wołany); "sim.systems.logic.my_module" działa; "sim.systems.logic_evil" odrzucone.
Opisz w README, jak rozszerzyć listę (np. dla polityki PPO).
```

---

## 12. Widoki logiki N² na krok

**GPU/równoległość:** A pomaga koncepcyjnie (jeden snapshot na krok). Leniwe widoki (C) i słownik z 12b to optymalizacje CPU, które przy GPU zastąpi tablica obserwacji.

**Pliki:** `sim/systems/logic/logic_functions.py`, `sim/utils/views.py`, `sim/systems/logic/logic.py`, `sim/core/world.py`.

### Stan w kodzie [LEKTURA]

Wrappery z `build_seek_control_logic` i `build_custom_logic` przy każdym wywołaniu robią `make_simobjs_logic_views(simobjs)`, czyli widok **każdego** żywego obiektu. Każdy widok woła `process_sensor_scans_for_logic` → `get_sensors_data()` (słowniki, kąty sektora, krotki). Dla N obiektów to N² widoków na krok, a przy `seek_control` sensory nie są nawet czytane. Dodatkowo `seek_control_logic` szuka celu liniowo (`next(...)`).

Snapshot jest identyczny dla wszystkich obiektów w fazie logiki: w `compute_next_logic_state` zmieniają się tylko wirniki i filtry (nie pozycje, prędkości, skany), a widok ich nie zawiera. Wspólny widok na krok nie zmienia więc log referencyjny.

### Do wykonania

- [ ] Zbudować widoki raz na krok.
- [ ] Zdecydować o leniwych sensorach.
- [ ] Zdecydować o indeksie `id → widok`.
- [ ] Benchmark `tools/bench_logic.py`: N = 2, 10, 50.

### Warianty 12a: jak dostarczyć wspólne widoki

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. `World` buduje listę widoków raz i przekazuje: `Logic.step(simobjs, views=None)`; wrappery biorą widok właściciela z listy po id (`views=None` → stare zachowanie) | 5 | 4 | 3 | 5 | 4 | Jawny przepływ danych, zgodny wstecz. Zmiana sygnatur `step` i wrapperów. |
| B. Cache widoków w module `views.py` kluczowany `state_index` świata | 5 | 4 | 4 | 3 | 2 | Ukryty stan globalny; ryzyko nieaktualnych danych przy `restore`/wielu światach. |
| C. Tylko lenistwo: `SimObjectLogicView.sensors` liczone przy pierwszym dostępie (N² widoków zostaje, ale tanie) | 3 | 4 | 4 | 5 | 4 | Najmniejsza zmiana; złożoność nadal kwadratowa, ale z małą stałą. |
| D. A + C | 5 | 4 | 3 | 5 | 4 | Najlepszy efekt. |

Uwaga do C: `SimObjectLogicView` jest `frozen=True`, więc lenistwo wymaga `functools.cached_property` na zwykłej klasie/`__slots__` lub osobnego obiektu-„lazy”. Zmienia to typ widoku (też używany w `my_module.py`).

**Decyzja 12a:** `[ ]`

### Warianty 12b: wyszukiwanie celu

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. Zostawić `next(...)` | 3 | 5 | 5 | 5 | 5 | O(N) na obiekt; po 12a to jedyny koszt kwadratowy, mały dla małego N. |
| B. Słownik `id → widok` budowany razem z widokami (przekazywany w kontekście) | 5 | 4 | 3 | 5 | 3 | Dla `custom` i tak dostają listę; trzeba rozszerzyć kontrakt logiki. |

**Decyzja 12b:** `[ ]`

### Prompt

```
[nagłówek 0.2]
Zadanie: usuń koszt N² w logice. Wariant 12a: <A|B|C|D>, 12b: <A|B>.
Dla A/D: World.compute_next_logic_state buduje widoki RAZ przed pętlą i przekazuje
do Logic.step(simobjs, views=None); wrappery w
sim/systems/logic/logic_functions.py biorą widok właściciela z listy po id;
views=None → zachowanie jak dziś. Kontrakt custom (fn(so_view, sos_view, params),
3 argumenty pozycyjne) bez zmian. Dla C/D: sensory w SimObjectLogicView liczone
leniwie (frozen dataclass → rozwiąż jawnie). Snapshot sprzed fizyki kroku, więc log
referencyjny bez zmian. Dodaj tools/bench_logic.py (N=2,10,50) i podaj czasy
przed/po. Test: wynik dla N=10 identyczny ze starą ścieżką (pozycje po 100 krokach).
```

---

## 13. `Sensor.scan`

**GPU/równoległość:** A i B przyspieszają CPU; wczesne odrzucanie na GPU staje się maską. C (numpy) jest najbliżej GPU, ale wymaga stałych rozmiarów. D neutralne lub gorsze.

**Pliki:** `sim/systems/sensors/sensor.py`, `sim/utils/collision_helpers.py`.

### Stan w kodzie [LEKTURA]

Dla każdego promienia × każdego kandydata woła się `ray_intersect_moved_object`, a dla wielokąta `ray_intersect_polygon` za każdym razem wykonuje `point_in_poly(origin, poly)` (podwójna pętla z `to_vec2` i `_point_on_segment`). Wynik zależy tylko od (początek promienia, wielokąt), czyli jest taki sam dla wszystkich promieni sensora. Dodatkowo `moved_obj[:-1]` alokuje krotkę na każdego kandydata. Filtr kandydatów to tylko przecięcie boxów (zależne od poprawności `Box.from_radial_sector`, punkt 1).

Semantyka do zachowania: sensor wewnątrz wielokąta/koła nie widzi go (`None`). Po A1 test „początek wewnątrz” w raycaście pozostaje **domknięty** (sensor leżący na powierzchni obiektu go nie widzi, spójnie z kołem).

### Do wykonania

- [ ] Policzyć raz na kandydata „początek wewnątrz”.
- [ ] Opcjonalnie odrzucać kandydatów dystansem.
- [ ] Usunąć alokację `moved_obj[:-1]`.
- [ ] Test równoważności ze starą implementacją na losowych scenach (seed).
- [ ] Benchmark: 5 dronów × sensor 64 promienie × 20 wielokątów.

### Warianty

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. Cache „początek wewnątrz” per kandydat w obrębie `scan`; `ray_intersect_polygon(..., skip_inside_check=False)` | 4 | 5 | 4 | 5 | 5 | Najmniejsza zmiana, API wstecznie zgodne. |
| B. A + wczesne odrzucenie kandydata po dystansie (środek boxa vs `max_range` + półprzekątna) | 5 | 5 | 3 | 5 | 5 | Dodatkowy zysk przy wielu obiektach daleko; jedna dodatkowa gałąź. |
| C. Wektoryzacja (numpy) po wszystkich promieniach | 5 | 4 | 1 | 4 | 2 | Nowa zależność (numpy nie jest w `requirements.txt`), duży przepis. Warto dopiero po pomiarze. |
| D. Wykrywanie wewnątrz raz na krok w `World` (per obiekt × sensor) i przekazanie do `scan` | 4 | 4 | 2 | 4 | 2 | Miesza odpowiedzialności `World` i sensora. |

**Decyzja:** `[ ]`

### Prompt

```
[nagłówek 0.2]
Zadanie: zoptymalizuj Sensor.scan i ray_intersect_polygon, wariant <A|B|C|D>.
Wyniki identyczne z dotychczasowymi: najpierw zapisz starą implementację w teście
jako referencję i porównaj na losowych scenach (seed ustalony; koła, wielokąty
wypukłe i niewypukłe, sensor wewnątrz obiektu, na granicy świata). Zachowaj
semantykę: sensor wewnątrz kształtu go nie widzi. Nie twórz krotek moved_obj[:-1].
Istniejące tests/test_sensor_scan.py zielone. Dodaj tools/bench_sensor.py
(5 dronów × 64 promienie × 20 wielokątów), podaj czasy przed/po.
```

---

## 14. `point_in_poly` i detekcja `destroy`

**GPU/równoległość:** 14a-A i B to optymalizacje CPU, do przepisania na GPU. 14b-B (części wypukłe i SAT) jest wyraźnie lepsze: jeden algorytm i tablice z dopełnieniem. 14b-D utrwala rozgałęziony kod.

**Plik:** `sim/utils/collision_helpers.py`.

### Stan w kodzie [LEKTURA]

`point_in_poly` wykonuje dwie pętle po wierzchołkach, w obu `to_vec2(poly[i])` dwa razy na wierzchołek, a w pierwszej dodatkowo `_point_on_segment` (`vec_sub`, `vec_cross`, alokacje krotek). To gorąca ścieżka: `contact`, `circle_polygon_collision`, `polygon_polygon_collision`, `Sensor` (punkt 13), walidacja `Polygon`. `polygon_polygon_collision` wykonuje O(n·m) testów `segments_intersect` bez odrzucania par krawędzi po AABB. Dla `seeker` (20 wierzchołków) jedna para wielokątów to ~400 testów odcinków po przejściu testu boxów.

Semantyka po A1: dwie wersje, `point_in_poly_closed` (brzeg = wewnątrz, dotychczasowe zachowanie) i `point_in_poly_open` (brzeg = na zewnątrz); tolerancja `eps` na odcinku, winding number.

### Do wykonania

- [ ] Jedna pętla na skalarach, bez alokacji.
- [ ] Wczesne odrzucanie przez bounding box wielokąta (wariant).
- [ ] Odrzucanie par krawędzi w `polygon_polygon_collision`.
- [ ] Test równoważności na 10 000 losowych par względem starej implementacji.
- [ ] Benchmark przed/po.

### Warianty 14a: `point_in_poly`

Po A1 obie wersje (`_open`/`_closed`) mają współdzielić jedną implementację klasyfikującą punkt (zewnątrz/brzeg/wnętrze) w jednym przebiegu. Wariant A poniżej dotyczy właśnie tej funkcji.

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. Jedna pętla skalarna (test „na odcinku” + winding w jednym przebiegu) | 4 | 5 | 4 | 5 | 5 | Bez zmiany API i wyników. |
| B. A + przyjmować opcjonalny gotowy `Box` wielokąta i odrzucać punkty spoza | 5 | 5 | 3 | 5 | 4 | Zysk dla większości wywołań (punkt daleko); zmiana sygnatury (parametr opcjonalny). |
| C. numpy | 5 | 3 | 2 | 4 | 2 | Nowa zależność, narzut dla małych wielokątów (20 wierzchołków) prawdopodobnie przekroczy zysk [POMIAR]. |

**Decyzja 14a:** `[ ]`

### Warianty 14b: `polygon_polygon_collision`

Po A1 funkcja musi mieć semantykę otwartą (styk ≠ kolizja). Wariant A (odrzucanie par krawędzi po AABB) sam tego nie zapewnia, bo opiera się na domkniętym `segments_intersect` i teście pierwszego wierzchołka. Kształty dzielące krawędź (współliniowe nakładanie) dają wtedy wynik zależny od przypadku. Dlatego wariant A odpada jako samodzielny, a dodano wariant D.

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. Odrzucanie par krawędzi po AABB krawędzi | 4 | 5 | 4 | 5 | 5 | Lokalna zmiana. |
| B. Dla `destroy` użyć rozkładu na części wypukłe + SAT (jak `bounce`) | 5 | 4 | 2 | 4 | 3 | Zmienia ścieżkę `destroy` na zupełnie inną implementację, więc ryzyko rozjechania się wyniku z logiem referencyjnym (zniszczenie w kroku 3002). Łamie zasadę (c). |
| C. Zostawić | 2 | 5 | 5 | 1 | 5 | Wydajność bez zmian, ale semantyka domknięta, sprzeczna z D1. |
| D. Zostawić algorytm krawędź–krawędź, ale z „właściwym przecięciem” (bez styku końców) i testem wnętrza `_open` dla punktu wewnętrznego każdej krawędzi (np. środka), zamiast wierzchołka 0 | 3 | 5 | 3 | 3 | 4 | Niewielka zmiana kodu, nadal kruche dla kształtów dzielących krawędzie. |

Uwaga do B po A1: przestaje „łamać (c)”, bo zasada (c) ma wyjątek dla styku, ale nadal wymaga porównania pełnego logu. Wymaga przekazania części wypukłych do `shapes_collide` (zmiana sygnatury), więc warto połączyć z 15.1 (cache części).

**Decyzja 14b:** `[ ]`

### Prompt

```
[nagłówek 0.2]
Zadanie: sim/utils/collision_helpers.py. Wariant 14a: <A|B|C>, 14b: <A|B|C>.
Zachowaj semantykę point_in_poly: punkt na brzegu (tolerancja eps) = wewnątrz,
winding number dla reszty. Przed zmianą zapisz starą implementację w teście jako
referencję i sprawdź równoważność na 10 000 losowych par (punkt, wielokąt),
w tym punkty na wierzchołkach i krawędziach, oraz na parach wielokątów.
Dodaj tools/bench_collisions.py (przed/po). Pełna symulacja seek_complex_scene
(3500 kroków) przed i po daje identyczny log (zniszczenie w kroku 3002).
Nie zmieniaj zachowania ścieżki destroy.
```

---

## 15. Ścieżka `bounce` w `World.next_state` i solverze

**GPU/równoległość:** cache (15.1) i zbiór „brudnych” ciał (15.3-B) są tylko dla CPU. Przy małym N pełne O(n²) (15.2-A) najlepiej pasuje do GPU; sweep-and-prune i siatka są trudniejsze.

**Pliki:** `sim/core/world.py`, `sim/core/sim_object.py`, `sim/systems/collisions/resolver.py`.

### Stan w kodzie [LEKTURA]

1. Co krok dla każdego obiektu `bounce`/static powstają nowe `BodyState` i `SolverBody`, a `obj.shape.convex_parts_moved()` jest liczone od zera (transformacja wszystkich części). Dla obiektów statycznych wynik nigdy się nie zmienia. Dla kół `collision_parts=None`.
2. Pętla par w `World` jest O(n²) i tworzy `Box(...)` na każdą parę, także dla `offsets == [(0,0)]`. Te same testy powtarza `_collect_candidate_pairs` w solverze.
3. W solverze od 2. iteracji `_collect_candidate_pairs` skanuje wszystkie pary ponownie (3 dodatkowe przebiegi O(n²) przy `iterations=4`).
4. `boundary.wall_contacts` jest wołane wielokrotnie dla tego samego ciała (raz do listy, drugi raz „odświeżenie” dla każdego kontaktu).
5. `_translate_moved_shape` przy każdej korekcji alokuje nowe listy punktów/krawędzi/`Box`.

Wniosek ogólny: dla docelowego zastosowania (kilka–kilkanaście agentów w RL) O(n²) z niską stałą jest prawdopodobnie akceptowalne. Zanim cokolwiek z 15.2–15.3 zostanie wdrożone, potrzebny jest pomiar [POMIAR].

Ograniczenia: test `test_resolver_uses_precomputed_parts_and_updates_transforms` zabrania wołania `decompose_convex` w trakcie kroku. Kolejność par musi pozostać deterministyczna i ta sama co dziś. Docelowy `TorusBoundary` wymaga `pair_offsets`, więc broad-phase musi go uwzględniać.

### Do wykonania

- [ ] Benchmark `tools/bench_bounce.py`: N = 10, 50, 200 kół w pudle, 1000 kroków, czas + `tracemalloc` (przed zmianą).
- [ ] 15.1 cache części wypukłych.
- [ ] 15.2 broad-phase.
- [ ] 15.3 odświeżanie kandydatów w solverze.
- [ ] 15.4 drobne alokacje (`Box` przy `(0,0)`, `wall_contacts`).

### Warianty 15.1: części wypukłe

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. Cache w `SimObject` kluczowany `(pozycja, theta)` (jak `_cached_moved`) | 4 | 3 | 4 | 5 | 4 | Spójne z istniejącym cache. Dla statycznych liczone raz. |
| B. Cache tylko dla `static` (liczone raz po `sync`) | 4 | 4 | 5 | 4 | 4 | Najprostsze; `static` można zmienić przez `make_static()`, więc trzeba unieważnić. Obiekty dynamiczne liczone dalej co krok. |
| C. Trzymać części lokalne w solverze i transformować leniwie tylko dla par po broad-phase | 5 | 4 | 2 | 4 | 3 | Największy zysk dla wielu obiektów, ale solver zaczyna znać transformacje. |
| D. Nic | 2 | 5 | 5 | 5 | 5 | Do czasu pomiaru. |

**Decyzja 15.1:** `[ ]`

### Warianty 15.2: broad-phase

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. Zostawić O(n²) | 2 | 5 | 5 | 5 | 5 | Dla małego N najlepsze. |
| B. Sweep-and-prune po osi X (posortowana lista boxów) | 4 | 4 | 3 | 4 | 3 | Dobre dla N ≳ 30. Dla torusa wymaga dublowania krawędzi. |
| C. Siatka jednorodna (spatial hash) | 5 | 3 | 2 | 4 | 2 | Najlepsza skalowalność; komplikuje torus (zawijanie komórek) i determinizm kolejności. |
| D. B/C włączane dopiero od progu N | 4 | 4 | 2 | 4 | 3 | Dwie ścieżki do utrzymania i testowania. |

Kolejność par po zmianie musi dalej być `(i, j)` rosnąco (test determinizmu: te same zdarzenia).

**Decyzja 15.2:** `[ ]`

### Warianty 15.3: odświeżanie kandydatów między iteracjami

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. Zostawić pełny skan | 2 | 5 | 5 | 5 | 5 | Test `three_circles_refreshes_candidates` przechodzi. |
| B. Zbiór „brudnych” ciał (przesuniętych korekcją); odświeżać pary tylko z udziałem brudnych | 4 | 4 | 3 | 4 | 5 | Zmniejsza koszt iteracji 2–4; ryzyko pominięcia pary przy błędzie w zbiorze. |
| C. Zmniejszyć `iterations` (np. do 2) | 4 | 5 | 5 | 2 | 4 | Wpływa na stabilność stosów ciał. |

**Decyzja 15.3:** `[ ]`

### Prompt

```
[nagłówek 0.2]
Zadanie: ścieżka bounce (sim/core/world.py, sim/core/sim_object.py,
sim/systems/collisions/resolver.py). KROK 0: napisz tools/bench_bounce.py
(N=10,50,200 kół w pudle z WallBoundary, 1000 kroków, czas i tracemalloc),
zapisz wyniki PRZED zmianą w komentarzu/outputs. KROK 1: wykonaj wyłącznie:
15.1 wariant <A|B|C|D>, 15.2 <A|B|C|D>, 15.3 <A|B|C>, oraz drobne: nie twórz
Box dla offsets==[(0.0,0.0)], wall_contacts liczone raz na ciało na iterację.
Ograniczenia: test_resolver_uses_precomputed_parts_and_updates_transforms
(decompose_convex nie może być wołane w trakcie kroku); kolejność par i zdarzeń
deterministyczna, identyczna jak dziś; pair_offsets musi pozostać w ścieżce
(przyszły TorusBoundary); moduły convex/contact bez "World"/"SimObject".
Wyniki fizyki identyczne (testy test_collisions_*). Pokaż czasy i alokacje
przed/po.
```

---

## 16. Mikro-wydajność

**GPU/równoległość:** 16.2-A (czysta funkcja rotora) łatwo zwektoryzować. Logger to wejście/wyjście CPU, w treningu wyłączać. 16.3 neutralne.

**Pliki:** `sim/utils/logger.py`, `sim/builders/logger_builder.py`, `sim/systems/engines/rotor.py`, `sim/systems/engines/engines_control.py`.

### 16.1 Logger [LEKTURA]

Plik otwierany z `buffering=1` (buforowanie liniowe) **i** jawny `flush()` po każdym wpisie. Podwójne wymuszanie zapisu na krok.

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. Usunąć jawny `flush()`, zostawić `buffering=1` | 4 | 5 | 5 | 4 | 5 | Zapis i tak następuje przy `\n`. Zysk niewielki. |
| B. Buforowanie blokowe + `flush` co K kroków (parametr, domyślnie 1) + `flush` w `close()` | 5 | 4 | 3 | 3 | 4 | Największy zysk; przy awarii procesu giną ostatnie klatki. `Logger.__post_init__` nie wymaga zmian, ale builder musi zmienić `buffering`. |
| C. Zostawić | 2 | 5 | 5 | 5 | 5 | Przy `iterations=3500` koszt prawdopodobnie pomijalny [POMIAR]. |

**Decyzja 16.1:** `[ ]`

### 16.2 Rotor [LEKTURA]

W `get_engines_state` na jeden wirnik: `get_thrust_direction` (sin/cos), `get_force_vector` (sin/cos), `get_torque` → `get_global_position` (sin/cos) + `get_force_vector` (sin/cos): cztery pary trygonometrii. `get_thrust_and_torque` w każdym kroku fizyki: trzy pary.

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. Jedna metoda wewnętrzna zwracająca `(pozycja, kierunek, ciąg, siła, moment)` z jednym sin/cos; istniejące gettery z niej korzystają | 4 | 5 | 4 | 5 | 5 | Brak stanu pamięci podręcznej, brak ryzyka nieaktualności. |
| B. Cache w obrębie kroku, unieważniany w `update/clear/sync` | 5 | 4 | 2 | 3 | 3 | `theta` i pozycja obiektu zmieniają się w fizyce poza rotorem, więc unieważnianie jest kruche. |
| C. Zostawić | 2 | 5 | 5 | 5 | 5 | Do czasu pomiaru. |

**Decyzja 16.2:** `[ ]`

### 16.3 `EnginesControl.update` bez silników [LEKTURA, wymaga weryfikacji]

Dla obiektu bez wirników (np. cel) pełny regulator średniego poziomu jest liczony co krok bez efektu na siły. **Ale** jego `_ml_state` trafia do logu (`middle_level_control` w `to_state_dict` dla każdego obiektu), więc wcześniejszy `return` mógłby zmienić zapisane wartości. W gałęzi „brak zamiaru” wartości prawdopodobnie zostają zerowe i `mode="idle"`, ale to trzeba sprawdzić porównaniem logu [POMIAR].

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. `if not self.engines: return` na początku `update` | 5 | 5 | 5 | 3 | 4 | Tylko jeśli log referencyjny pozostaje identyczny. |
| B. Zostawić | 3 | 5 | 5 | 5 | 5 | Brak ryzyka. |

**Decyzja 16.3:** `[ ]`

### Prompt

```
[nagłówek 0.2]
Zadanie: mikro-optymalizacje. 16.1 wariant <A|B|C> (sim/utils/logger.py,
sim/builders/logger_builder.py), 16.2 wariant <A|B|C> (sim/systems/engines/rotor.py),
16.3 wariant <A|B> (EnginesControl.update). Najpierw benchmark (tools/bench_micro.py):
3500 kroków seek_complex_scene, czas całkowity i udział logowania/rotorów
(cProfile). Dla 16.3: przed zmianą wygeneruj log referencyjny i po zmianie porównaj
bajt w bajt (klucz middle_level_control dla obiektów bez silników musi być
identyczny); jeśli różni się — NIE wprowadzaj zmiany i opisz różnicę.
Dla 16.1 B: flush w close() obowiązkowy, test że po close() plik zawiera
wszystkie klatki.
```

---

## 17. Cykle referencji i niewołane `drop()`

**GPU/równoległość:** neutralne dla procesów równoległych. Wariant C (stan przekazywany w wywołaniu) jest najbliżej stanu w tablicach; A to rozwiązanie przejściowe.

**Pliki:** `sim/core/sim_object.py`, `sim/core/world.py`, `sim/geometry/shape.py`, `sim/systems/sensors/sensor.py`, `sim/systems/sensors/sensors_control.py`, `sim/systems/engines/*`, `sim/systems/logic/logic.py`, `sim/systems/physics/physics.py`, `simulator.py`.

### Stan w kodzie [LEKTURA]

Składowe trzymają siebie nawzajem przez bound methods i pola (`physics.simobj`, `logic.simobj`, `shape.get_sync_object_*`, `sensor.get_*`, `rotor.get_object_*`, domknięcia z `_bind` i `Logic.func`). Metody `drop()` istnieją tylko w `Physics`, `Logic`, `EnginesControl` (nie woła `Rotor.drop`), `Rotor` i `SensorsControl` (czyści listę sensorów, więc obiekt po `drop` jest bezużyteczny). Brak `drop` w `Shape` i `Sensor`. Nikt ich nie woła.

Konsekwencja: świat jest zwalniany dopiero przez cykliczny GC. CPython sobie z tym radzi, więc to nie jest wyciek, tylko opóźnione zwalnianie i wyższy szczyt pamięci przy wielu `reset` w RL [POMIAR]. Zniszczone obiekty zostają w `simobjs` do końca świata celowo (logowane w `serialize`).

### Do wykonania

- [ ] Zmierzyć: 200 × (build_world + 50 kroków) z `tracemalloc` i bez `World.close()`; zanotować szczyt i przyrost.
- [ ] Wybrać strategię (poniżej).
- [ ] Jeśli A: dopisać brakujące `drop()`, `World.close()`, wołanie w `simulator.run_simulation` (`finally`).

### Warianty

| Wariant | Wyd. | Pam. | Złoż. | Popr. | Arch. | Uzasadnienie |
|---|---|---|---|---|---|---|
| A. Jawny cykl życia: `SimObject.drop()`, `World.close()` (+ context manager), `Shape.drop`, `Sensor.drop`, `EnginesControl.drop` woła `Rotor.drop` | 4 | 4 | 3 | 4 | 4 | Zgodne z istniejącymi metodami `drop`. Wymaga dyscypliny wołania; po `close()` obiekty nieużywalne. |
| B. Słabe referencje (`weakref.WeakMethod`/`weakref.ref(simobj)`) w miejsce bound methods | 3 | 5 | 1 | 3 | 2 | Zrywa cykle automatycznie, ale dotyka wielu klas i gorącej ścieżki (wywołanie przez weakref). |
| C. Przekazywać `simobj` w wywołaniu zamiast go przechowywać (bez pól zwrotnych) | 4 | 5 | 1 | 4 | 1 | Najczystsze, ale zmienia wszystkie interfejsy `sync`/getterów. Poza zakresem tej naprawy. |
| D. Zostawić GC; w pętli `reset` RL wołać `gc.collect()` co N resetów | 3 | 3 | 5 | 4 | 4 | Prawie zero kodu; opóźnia, nie usuwa przyczyny. Wystarczy, jeśli pomiar pokaże brak problemu. |
| E. A + D | 4 | 4 | 3 | 4 | 4 | Zapas bezpieczeństwa przy treningu. |

Uwaga do testów: żądanie „weakref martwy bez `gc.collect()`” jest bardzo wymagające (wymaga zerwania **wszystkich** cykli, także domknięć w `_bind`). Alternatywa: test sprawdza, że po `close()` kluczowe pola (`physics.simobj`, `logic.simobj`, `shape.get_sync_object_*`, `sensor.get_*`) są `None`.

**Decyzja:** `[ ]`

### Prompt

```
[nagłówek 0.2]
Zadanie: cykl życia zasobów, wariant <A|B|C|D|E>.
KROK 0: zmierz 200 × (build_world scenariusza + 50 kroków) z tracemalloc, bez
close; zapisz szczyt pamięci i przyrost między iteracją 50 a 200.
KROK 1 (dla A/E): SimObject.drop() woła drop() składowych (Physics, Logic,
EnginesControl → również Rotor.drop, SensorsControl); dopisz Shape.drop
(zeruje get_sync_object_*) i Sensor.drop (zeruje get_* i cache); World.close() +
__enter__/__exit__ czyści id_to_obj, alive_objects, pending_removal_ids,
_frame_collision_events; simulator.run_simulation woła close() w finally.
Zniszczone obiekty NIE są usuwane z simobjs w trakcie symulacji (logowane).
Testy: po close() pola zwrotne są None; scenariusz referencyjny działa po
zmianie bez różnic w logu; pętla 200× z tracemalloc — przyrost 50→200 mniejszy niż
przed zmianą (podaj liczby). Nie używaj gc.collect() w teście do „naprawienia”
wyniku.
```

---

## 18. Zależności między punktami i kolejność

| Punkt | Dotyka tych samych plików co | Uwaga |
|---|---|---|
| 8 | 15 (`resolver.py`) | Najpierw 8, potem 15; 15 może zmienić miejsca, w których rejestrowane są zdarzenia. |
| 9 | 13, 14 (`collision_helpers.py`) | Kolejność 9 → 14 → 13. |
| 13 | 14 | Sensor korzysta z `point_in_poly`. |
| 12 | 10 (`views.py`) | Najpierw 10.2 (poprawka `drag_lin`), potem 12. |
| 5 | 16 (`engines_control.py`, `rotor.py`) | Jeśli 5 doda `get/set_dynamic_state`, zrobić to przed 16.2. |
| 17 | 5, 12, 15 | Na końcu, bo dodaje `drop` do klas zmienianych wcześniej. |
| 6 | 7 | Niezależne, ale oba w geometrii wielokąta; testy `test_collisions_convex.py`. |
| A1 | 9, 13, 14 (`collision_helpers.py`), 8b (`boundary.py`) | Kolejność: 9 → A1 → 14 → 13. A1 zmienia semantykę funkcji, które 13 i 14 optymalizują. |
| A2 | 15 (`world.py`), 8 | A2 przed 15, żeby nie zmieniać czterech wystąpień dwukrotnie. |
| A3 | 6, 7 (`shape.py`, `test_collisions_convex.py`) | A3 przed 6. Migracja testów L-kształtnych jest wspólna. |

Proponowane grupy PR-ów (małe, osobno weryfikowalne):

| PR | Zakres | Zmienia zachowanie symulacji? |
|---|---|---|
| N0 | A3, A2 | tak (początek układu na brzegu, `bounce` bez `boundary`) |
| N1 | 9, 10 (jednoznaczne podpunkty) | nie |
| N1b | A1 | tylko przypadki styku |
| N2 | 6, 7 | nie (powinno) |
| N3 | 8 | tylko `bounce` (zdarzenia) |
| N4 | 14, 13 | nie (wyniki identyczne) |
| N5 | 12 | nie |
| N6 | 15, 16 | nie (wyniki identyczne) |
| N7 | 5 | tylko restore |
| N8 | 11, 17 | nie |

Kryterium akceptacji każdego PR-a: 83 testy zielone + nowe testy + log referencyjny `seek_complex_scene` bez zmian (dla zmian wydajnościowych dodatkowo: pomiar przed/po).

---

## 19. Tabela decyzji do wypełnienia

| Punkt | Pytanie | Moja wstępna sugestia (nieobowiązująca) | Twoja decyzja |
|---|---|---|---|
| 5a | źródło stanu przy restore | B (snapshot w pamięci) dla RL | |
| 5b | recheck kolizji w restore | A (domyślnie wyłączone) | |
| 6 | orientacja wielokąta | A | |
| 7a | zdegenerowane części | najpierw test, potem A lub D | |
| 7b | skan scalania | C | |
| 8a | kryterium zdarzenia | C | |
| 8b | tolerancja ściany | B | |
| 8c | `WallBoundary.apply` | B | |
| 9.3 | tolerancja `_point_on_segment` | C do czasu pomiaru logu, potem A | |
| 10a | `category` | A | |
| 10b | `extra="forbid"` | B, ewentualnie A | |
| 10c | `log_collision_events` w configu | A (`Optional[bool]`) | |
| 10d | `SystemExit` | A | |
| 11 | ograniczenie modułów logiki | A (z `sim.plugins`) | |
| 12a | widoki logiki | D | |
| 12b | szukanie celu | A | |
| 13 | `Sensor.scan` | B | |
| 14a | `point_in_poly` | A | |
| 14b | `polygon_polygon_collision` | A nie wystarcza po A1: wybierz B lub D | |
| 15.1 | części wypukłe | B (static) lub A po pomiarze | |
| 15.2 | broad-phase | A do czasu pomiaru N | |
| 15.3 | odświeżanie kandydatów | A do czasu pomiaru | |
| 16.1 | logger | A | |
| 16.2 | rotor | A | |
| 16.3 | `update` bez silników | B, chyba że log się nie zmienia | |
| 17 | cykl życia | E po pomiarze | |
| A1 | API reguły otwarta/domknięta | A | |
| A2b | granica bez sekcji `boundary` | | zamknięte: reguła domknięta w obu przypadkach |
| D1–D5 | decyzje projektowe | | zatwierdzone |

---

## 20. Ograniczenia tej analizy

- Kod nie był uruchamiany, więc punkty oznaczone [POMIAR] i hipotezy o skutkach (np. 7, 8, 14b, 16.3) wymagają eksperymentu jako pierwszego kroku w danym zadaniu (prompty to uwzględniają).
- Oceny wariantów są szacunkami z lektury kodu, a nie wynikami pomiarów.
- Punkty 1–4 z przeglądu (Box sektora, static `destroy`, zerowy zamiar, DSL) nie są tu rozpisane.
- Sekcja A (D1–D5) wynika z Twoich decyzji. Konsekwencje dla istniejących testów (kształty L z początkiem układu w wierzchołku) policzono z lektury, a nie z uruchomienia. Nie widziałem plików scenariuszy, więc nie wiem, czy któryś wielokąt lub wirnik leży na brzegu.
