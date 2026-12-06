# Projekt: odbicia i sprężystość obiektów (drone-sim-2d)

Dokument roboczy do wgrania do repozytorium (np. `docs/ODBICIA_PROJEKT.md`). Opisuje, gdzie w obecnym kodzie wpiąć odbicia i współczynnik sprężystości, jak podzielić to na moduły, jakie są ryzyka oraz zawiera plan wdrożenia, prompty i dane kontekstowe do kolejnych sesji projektowych.

Stan kodu: gałąź `symulator-odbicia`, commit `181e6ce`, repo `endis1306/Symulator-2d-periodic`. Testy: 19 przechodzi (`PYTHONPATH=. pytest -q tests`). Wszystkie twierdzenia poniżej zweryfikowano na kodzie (klon repo + eksperymenty); punkty oznaczone **[ZWERYFIKOWANE]** sprawdzono skryptem.

---

## 0. Decyzje projektowe (zatwierdzone)

1. **Tryb `bounce` nigdy nie niszczy ani nie usuwa obiektu w kolizjach.** Obiekty w tym trybie tylko odbijają się od siebie (i od obiektów statycznych). Gdy zdefiniowano `boundary` (np. `WallBoundary`), nie podlegają też niszczeniu za wyjście poza `world_box`. *Wyjątek:* przy braku sekcji `boundary` obiekty `bounce` znajdujące się przy inicjalizacji poza `world_box` są niszczone.
2. **Granice świata:** na razie „ściana" o sprężystości 0 (składowa normalna prędkości jest wygaszana). Docelowo świat będzie **toroidalny** (brak odbić od granic, obiekty „przechodzą" na drugą stronę), więc granicę projektujemy jako wymienną strategię (sekcja 3.7).
3. **Początkowe nakładanie się obiektów `bounce`:** tylko ostrzeżenie (bez impulsu, bez niszczenia).
4. **Para mieszana:** obiekt `destroy` zostaje zniszczony przez kontakt z dowolnym obiektem (jak dziś), a partner `bounce` nie jest ani niszczony, ani nie dostaje impulsu od takiej pary.
5. **Logowanie zdarzeń kolizji (opcjonalne):** zdarzenia kolizji (`id`, punkt, impuls) mogą być dopisywane jako opcjonalne pole **wewnątrz istniejącego rekordu klatki** w `World.serialize()` (np. `"collision_events"`), nigdy jako osobna linia JSONL. `replay.py` czyta z klatki wyłącznie `"state_index"`, `"time"` i `"objects"` (a linię bez `"objects"` traktuje jako pustą klatkę), dzięki czemu pole wewnątrz klatki nie zaburza odczytów replayera.
6. **Informacja o kolizji w bieżącej klatce na obiekcie (dla `pettingzoo` i funkcji nagrody):** każdy `SimObject` udostępnia przez funkcję/metodę podstawowe dane o kolizjach, które zaszły **wyłącznie w aktualnej klatce** (czy wystąpiła kolizja, z kim/ze ścianą, punkt, normalna, impuls). Dane te są zerowane na początku każdego kroku (`next_state()`) i nie przechodzą do kolejnych klatek.

---

## 1. Jak to działa teraz (mapa kodu)

| Miejsce | Co robi dziś |
|---|---|
| `sim/core/world.py` → `World.next_state()` (l. 215–265) | 1) `logic` → `physics_next_state` dla żywych obiektów, 2) lista `moved` (obiekt + kształt), 3) parami `shapes_collide(s1, s2)` (tylko tak/nie, l. 242) oraz test `world_box.intersects`, 4) zdarzenia sortowane (para przed ścianą, `reverse=True`), dla trafień `obj.on_collision(other)`, 5) `pending_removal_ids`, `rebuild_alive_objects`, `compute_perception`. |
| `sim/core/world.py` → `check_and_destroy_initial_collisions()` (l. 158–200) | Ta sama pętla dla stanu początkowego (wołana z `simulator.py` i `restore_from_state`). |
| `sim/core/sim_object.py` → `on_collision(self, other)` (l. 314) | Zawsze `self.destroy()` (zeruje prędkości, wyłącza silniki i sensory). **Główny punkt zaczepienia.** |
| `sim/core/sim_object.py` → `physics_next_state` (l. 308) | Dla obiektu statycznego zwraca `True` (nie jest zniszczony), więc **statyczne trafiają do `moved`**. |
| `sim/utils/collision_helpers.py` → `shapes_collide` (l. 159) | Test boolowski: koło–koło, koło–wielokąt, wielokąt–wielokąt (przecięcie krawędzi + punkt w wielokącie). **Brak normalnej, głębokości i punktu kontaktu**. |
| `sim/systems/physics/physics.py` | Semi-implicit Euler, opór anizotropowy. Nie zna kolizji. Każdy krok **tworzy nowe** `VecM` dla pozycji i prędkości. |
| `sim/core/body_params.py` (frozen dataclass) | `mass`, `I`, `drag_*`. Brak materiału. |
| `DSL/configs.py` (`BodyParamsConfig`, `SimObjectConfig`) | Walidacja (pydantic). Brak sekcji kolizji. |
| `DSL/dsl_to_dict.py` | Gramatyka ma ogólne `block_stmt`, więc nowy blok `collision { ... }` przejdzie bez zmian gramatyki (trafi do `res["collision"]` jako dict). |
| `DSL/dsl_to_validated_json.py` | Zapisuje `config.model_dump()`. |
| `sim/builders/*` | `build_body_params`, `build_simobject` budują obiekty ze słownika JSON. |
| `world_box` + `World` | Obiekt całkowicie poza obszarem jest niszczony (`world_box.intersects`). Brak odbicia od ścian. |
| `sim/utils/views.py`, `replayer/*` | Czytają z logu pozycje, prędkości, `destroyed`; nowe pola kolizji nie są im potrzebne. |

Kształty po `moved()`:
- koło: `("circle", pos(VecM), r, Box)`
- wielokąt: `("polygon", points(list Vec), edges(list (Vec,Vec)), Box)`; punkty lokalne CCW, muszą zawierać (0,0).

Konwencje: `VecM` = mutowalna lista `[x, y]` (stan obiektu), `Vec` = krotka (obliczenia). Środek obrotu i środek masy = `positionXY`. `static=True` zeruje prędkości i wyłącza napęd.

### 1.1 Spostrzeżenia ważne dla projektu

1. **Wielokąty w scenariuszu referencyjnym są niewypukłe. [ZWERYFIKOWANE]** `seeker_A` i `seeker_B` mają kształt krzyżowy (w kodzie: ok. 17 wierzchołków, zmiana znaku iloczynu wektorowego). Samo SAT dla całych kształtów da więc **błędne** wyniki. `Polygon` waliduje samoprzecięcia i współliniowość, ale nie wypukłość. Potrzebny jest rozkład na części wypukłe (patrz 3.3).
2. `moved` zawiera też obiekty statyczne, więc pary static–static trzeba pomijać (oszczędność i brak sensu fizycznego).
3. **Aliasing kształtu koła. [ZWERYFIKOWANE]** `Circle.moved()` zwraca *ten sam* obiekt `VecM` co `positionXY`. Mutacja pozycji w miejscu (`pos[0] += dx`) zmienia pozycję w starej krotce `moved`, ale jej `Box` zostaje nieaktualny (eksperyment: stary `minx = 77.0`, nowy `82.0`, ta sama referencja). **Zasada: korekcję pozycji zawsze robić przez przypisanie nowego `VecM`** (`obj.positionXY = vec_addM(...)`), tak jak robi to fizyka, a kształty po korekcji pobierać ponownie z `to_moved_shape()`.
4. `to_moved_shape()` ma cache po `(pozycja, theta)`. Po korekcji pozycji cache sam się unieważni, ale lista `moved` w `next_state` trzyma stare kształty. Po rozwiązaniu kolizji trzeba je odświeżyć.
5. **Nieznane klucze są po cichu gubione. [ZWERYFIKOWANE]** `SimObjectConfig` nie ma `extra="forbid"`: `collision` w wejściu znika z `model_dump()`. Sekcję trzeba dodać do modelu pydantic, inaczej DSL → JSON ją wytnie bez ostrzeżenia.
6. **Pułapka testów regresyjnych.** `test_simdsl_matches_json` porównuje `model_dump()` z zatwierdzonym JSON-em. Nowe pole z wartością domyślną pojawi się w dumpie i test padnie. Analogicznie `test_start_of_run_matches_reference_log` porównuje `serialize_init()` z logiem, więc `to_spec_dict()` nie może dodawać nowych kluczy dla obiektów w trybie domyślnym (patrz 5).
7. `BodyParamsConfig` wymaga `drag_lin_* > 0`, co utrudnia opisywanie przeszkód statycznych (sama klasa `BodyParams` dopuszcza 0). Do poluzowania na `ge=0`.
8. Scenariusz referencyjny (`seek_complex_scene`: `moving_target` + dwa `seeker`, brak obiektów statycznych) kończy się zniszczeniem w kroku 3002 (`moving_target` i `seeker_A`). Test sprawdza tylko pierwsze 150 kroków, więc zmiana trybu kolizji nie zepsuje go, o ile **domyślny tryb pozostaje `destroy`**.
9. `moved` jest obliczane po integracji, więc w momencie wykrycia kolizji obiekty już się przenikają. Przy `dt = 0.01` i prędkościach rzędu jednostek/s tunelowanie jest mało prawdopodobne dla obecnych rozmiarów (koło r = 3), ale cienkie ściany lub szybkie obiekty mogą przeskoczyć (patrz ryzyka).

---

## 2. Architektura modułowa (propozycja)

Nowy pakiet `sim/systems/collisions/`. Każda funkcja czysta (bez dostępu do `World`), żeby dało się ją testować osobno.

```
sim/systems/collisions/
  __init__.py
  material.py    # CollisionParams (mode, restitution, [friction]) + mix_restitution()
  contact.py     # Contact + compute_contact(moved_a, moved_b) -> Optional[Contact]
  convex.py      # rozkład wielokąta na części wypukłe (lokalnie), SAT dla wypukłych
  impulse.py     # resolve_contact(a_state, b_state, contact, e) -> nowe v, omega
  correction.py  # korekcja pozycji (rozsunięcie wg głębokości)
  boundary.py    # Boundary: WallBoundary (e=0), później TorusBoundary
  resolver.py    # orkiestracja: lista par -> kontakty -> impuls -> korekcja
```

Zależności jednokierunkowe: `resolver` → (`contact`, `impulse`, `correction`, `boundary`, `material`) → `convex`. Moduły nie importują `World` ani `SimObject`; wymieniają się prostymi strukturami (`BodyState`: `pos, vel, omega, inv_mass, inv_I`).

### 2.1 Struktury danych

```python
@dataclass(frozen=True)
class CollisionParams:
    mode: Literal["destroy", "bounce"] = "destroy"
    restitution: float = 0.0          # 0 <= e <= 1
    friction: float = 0.0             # etap późniejszy (Coulomb)

@dataclass(frozen=True)
class Contact:
    normal: Vec        # jednostkowa, od A do B
    depth: float       # > 0 gdy przenikanie
    point: Vec         # punkt kontaktu w układzie świata

@dataclass
class BodyState:
    pos: Vec; vel: Vec; omega: float
    inv_mass: float    # 0.0 dla static
    inv_I: float       # 0.0 dla static

@dataclass(frozen=True)
class CollisionInfo:
    other_id: Optional[str]   # id partnera lub None dla granicy (Boundary)
    kind: Literal["object", "boundary"]
    point: Optional[Vec]      # punkt kontaktu (dla bounce; opcjonalnie dla destroy)
    normal: Optional[Vec]     # jednostkowa normalna od tego obiektu na zewnątrz / do partnera
    impulse: float            # wartość impulsu normalnego (0.0 dla destroy / bez impulsu)
```

---

## 3. Algorytmy

### 3.1 Kontakty

Konwencja: normalna `n` wskazuje od A do B; `depth > 0` oznacza przenikanie.

- **koło–koło:** `d = |pB - pA|`, `n = (pB - pA)/d`, `depth = rA + rB - d`, punkt = `pA + n*(rA - depth/2)`. Przy `d ≈ 0` przyjąć `n` = kierunek względnej prędkości lub (1,0).
- **koło–wielokąt (wypukły):** najbliższy punkt na krawędziach (`dist_point_segment` już istnieje, trzeba tylko zwracać punkt, nie dystans). Środek koła wewnątrz wielokąta: wybrać krawędź o najmniejszej głębokości i odwrócić normalną.
- **wielokąt–wielokąt (wypukłe):** SAT po normalnych krawędzi obu figur; oś o minimalnym nakładaniu daje `n` i `depth`. Punkt kontaktu: wierzchołek jednej figury najgłębiej wewnątrz drugiej (dla jednego punktu wystarczy; rozszerzenie do 2 punktów jest opcjonalne).
- Szybkie odrzucenie: `Box.intersects` (już jest) przed każdym SAT.

### 3.2 Impuls (z uwzględnieniem obrotu)

Dla kontaktu z `n`, ramion `rA = p - posA`, `rB = p - posB`, `cross2(r, n) = r.x*n.y - r.y*n.x`:

```
vA_c = vA + omegaA * perp(rA)      # perp(r) = (-r.y, r.x)
vB_c = vB + omegaB * perp(rB)
vn   = dot(vB_c - vA_c, n)
jeśli vn > 0: obiekty już się rozchodzą -> pomiń

j = -(1 + e) * vn / ( invMA + invMB + cross2(rA,n)^2*invIA + cross2(rB,n)^2*invIB )

vA -= j * invMA * n          ; omegaA -= j * invIA * cross2(rA, n)
vB += j * invMB * n          ; omegaB += j * invIB * cross2(rB, n)
```

Obiekt statyczny: `inv_mass = inv_I = 0` (zachowuje się jak nieskończona masa). **Uwaga:** `SimObject` nie ma pola „masa statyczna", więc przeliczenie `inv_mass` robi warstwa pośrednia (`resolver`), nie `BodyParams`.

Próg spoczynku: gdy `|vn| < v_rest` (np. 0.05 jedn./s), ustawić `e = 0`, żeby uniknąć drgań przy kontakcie ciągłym. Wartość konfigurowalna.

### 3.3 Wielokąty niewypukłe

Warianty:

| Wariant | Zalety | Wady |
|---|---|---|
| **A. Rozkład na części wypukłe** (ear clipping + łączenie Hertela–Mehlhorna), liczony raz w konstruktorze `Polygon` w układzie lokalnym | Dokładny, zgodny z aktualnym kształtem; SAT zostaje prosty | Dodatkowy kod; więcej par do testu |
| B. Otoczka wypukła | Trywialny | Zmienia kształt kolizji względem kształtu rysowanego i sensorów; krzyż dostaje „wypełnione" wcięcia |
| C. Zakaz niewypukłych w trybie `bounce` | Najprostszy | Wyklucza scenariusz referencyjny |

**Rekomendacja: A**, z osobną metodą `Polygon.convex_parts_moved()` zamiast zmiany krotki `moved()` (sensory i replayer nadal korzystają z jej obecnego formatu). W trybie `destroy` nic się nie zmienia (stary `shapes_collide` działa dla niewypukłych, bo opiera się na przecięciu krawędzi i punkcie w wielokącie). Dla pary obiektów wybieramy kontakt o największej głębokości spośród par części.

### 3.4 Korekcja pozycji

Po impulsie rozsunąć obiekty wzdłuż `n`:

```
corr = max(depth - slop, 0) / (invMA + invMB) * percent     # slop ~ 1e-3, percent ~ 0.8
posA -= corr * invMA * n ; posB += corr * invMB * n
```

Korekcję pozycji zapisywać **przez przypisanie nowego `VecM`** (patrz 1.1 pkt 3). Analogicznie zapisywać prędkość przez przypisanie nowego `VecM` dla `velocityXY` oraz aktualizować `omega` — **wyłącznie dla obiektów nie-statycznych (`inv_mass > 0`)**. Obiekty statyczne się nie ruszają (`invMass = 0`).

### 3.5 Kolejność i stabilność

1. Zbierz pary z listy `moved` (pomiń static–static, pomiń już zniszczone).
2. Policz kontakty (w tym kontakty ze ścianą z `WallBoundary`, aby uniknąć problemu „wciskania w ścianę” przy kontakcie wielokrotnym); posortuj deterministycznie (głębokość malejąco, potem indeksy).
3. Iteruj 4 razy po liście kontaktów (sequential impulses + kontakty ścienne `Boundary` w ramach pętli iteracji); po każdej korekcji odśwież kształty.
4. Wykonaj `on_collision` tylko dla obiektów w trybie `destroy`.

Determinizm: kolejność par wynika z indeksów w `moved` (jak dziś), bez losowości.

### 3.6 Tabela decyzji dla par trybów

| A \ B | `destroy` | `bounce` | static |
|---|---|---|---|
| `destroy` | oba zniszczone (jak dziś) | A zniszczony; B bez zmian i bez impulsu (p. 0.4) | A zniszczony |
| `bounce` | j.w. | impuls + korekcja, `e = mix(eA, eB)`; **nikt nie jest niszczony** | impuls + korekcja |

Mieszanie sprężystości: `e = min(eA, eB)` (domyślnie), alternatywy: iloczyn lub średnia. Konfigurowalne globalnie, nie per obiekt. Obiekt `bounce` nigdy nie trafia na listę `pending_removal_ids`.

### 3.7 Granice świata: ściany teraz, torus później

Dziś obiekt jest niszczony dopiero gdy `world_box` go **całkowicie** nie przecina. Dla `bounce` to zachowanie wyłączamy (zasada p. 0.1). Granicę wyodrębniamy jako strategię `Boundary` (moduł `boundary.py`), żeby przejście na torus nie wymagało zmian w `World` ani w impulsach.

```python
class Boundary(Protocol):
    def apply(self, bodies) -> None: ...          # po integracji i kolizjach
    def pair_offsets(self, box_a, box_b) -> list[Vec]: ...  # przesunięcia obrazów do testu par
```

**Etap 1: `WallBoundary(restitution=0.0)`**
- koło: kontakt gdy `x - r < minx` itd., normalna wzdłuż osi, `depth` = wcięcie;
- wielokąt: najgłębszy wierzchołek względem ściany (nie `Box`, bo `Box` daje przedwczesny kontakt dla obróconego kształtu);
- `e = 0`: wygaszamy składową normalną prędkości skierowaną w ścianę (`vn < 0` → `vn = 0`), składowa styczna bez zmian; pozycję cofamy o `depth` przez przypisanie nowego `VecM`;
- `pair_offsets` zwraca `[(0, 0)]`;
- tryb `destroy`: stara reguła (zniszczenie, gdy obiekt całkowicie poza obszarem).

**Etap 2 (przyszłość): `TorusBoundary`**
- `apply`: zawinięcie pozycji `x mod W`, `y mod H` (przypisanie nowego `VecM`); **bez odbić i bez niszczenia**;
- `pair_offsets`: dla każdej pary zwraca przesunięcia obrazów `(±W, 0)`, `(0, ±H)`, `(±W, ±H)` potrzebne, gdy `Box` obiektu przy krawędzi nachodzi na drugą stronę (zwykle 1–4 przesunięcia, nie 9); kontakt liczymy dla `B` przesuniętego o `offset`, a normalna, głębokość i impuls są identyczne jak w świecie płaskim (dlatego `compute_contact` i `resolve_contact` pozostają czyste i nie wiedzą o granicy);
- walidacja: każdy obiekt musi mieć rozmiar mniejszy niż pół świata w obu osiach (inaczej para ma więcej niż jeden kontakt);
- skutki uboczne do zaplanowania osobno: sensory (promienie przez szew), `logic` (`seek_control` musi liczyć najkrótszy wektor na torusie), replayer (rysowanie obrazu obiektu po obu stronach szwu), `Box` świata (`world_box` dalej `[0,W)×[0,H)`).

**Config świata** (z myślą o obu etapach):

```
world {
  boundary { type: "walls"; restitution: 0.0; }   # później: type: "torus";
}
```

Brak sekcji `boundary` = przy inicjalizacji i w trakcie symulacji obiekty `destroy` giną poza `world_box` jak dziś, a obiekty `bounce` również giną, jeśli przy inicjalizacji znajdują się poza `world_box` (scenariusz referencyjny pozostaje bez zmian).

---

## 4. Konfiguracja i DSL

Przykład (DSL):

```
object "ball" {
  ...
  collision {
    mode: "bounce";
    restitution: 0.8;
  }
}
```

Zmiany:

1. `DSL/configs.py`: `CollisionConfig(mode: Literal["destroy","bounce"]="destroy", restitution: float = Field(0.0, ge=0, le=1), friction: float = Field(0.0, ge=0))`; w `SimObjectConfig`: `collision: Optional[CollisionConfig] = None`. Ustawić `extra="forbid"` przynajmniej dla `CollisionConfig`, żeby literówki nie były cicho ignorowane. **Uwaga:** samo dodanie `friction` do `CollisionConfig` i przekazanie go przez builder do `CollisionParams` nie oznacza jeszcze obsługi tarcia przez silnik fizyczny — faktyczny impuls styczny (Coulomb) jest wdrażany dopiero w PR 7 (w etapie 1 pole jest akceptowane i przekazywane, ale nieużywane w `impulse.py`).
2. **Regresja:** `DSL/dsl_to_validated_json.py` i `test_simdsl_matches_json` wołają `model_dump()`. Dwie opcje, obie spójne z testami: (a) przełączyć oba miejsca na `model_dump(exclude_none=True)` (JSON referencyjny bez zmian), albo (b) raz zregenerować `seek_complex_scene.json`. **Rekomendacja: (a)**.
3. `BodyParamsConfig`: poluzować `drag_lin_*` do `ge=0` (przeszkody statyczne bez oporu).
4. `sim/builders/`: nowy `collision_params_builder.py` + przekazanie `collisionParams` do `SimObject` (pole z wartością domyślną `CollisionParams()` = `destroy`).
5. `SimObject.to_spec_dict()`: dodawać klucz `collision` **tylko gdy `mode != "destroy"`**, żeby `serialize_init()` dla scenariusza referencyjnego pozostał identyczny z logiem.
6. Parametr świata: `boundary: { type: "walls" | "torus", restitution }` (`WorldConfig`, `Optional`, `exclude_none`); w etapie 1 obsługiwane tylko `walls` z `restitution = 0`, walidator odrzuca `torus` z czytelnym komunikatem „jeszcze niezaimplementowane".

---

## 5. Integracja z `World`

Minimalna ingerencja w `next_state()` i `check_and_destroy_initial_collisions()`:

```
moved = [...]                                     # jak dziś
pairs = broad_phase(moved)                        # Box.intersects, bez static-static
events = narrow_phase(pairs)                      # shapes_collide (destroy) / compute_contact (bounce)
resolver.resolve(events, world_box)               # impulsy + korekcja tylko dla bounce
for obj w trybie destroy: obj.on_collision(...)   # stara ścieżka
```

Zasady:
- gdy żaden obiekt nie ma `mode = "bounce"`, wykonuje się dokładnie dotychczasowa ścieżka (ten sam kod, ten sam log);
- `check_and_destroy_initial_collisions()`:
  - dla par, w których **obie** strony są w trybie `bounce`: tylko ostrzeżenie (`warnings.warn(..., RuntimeWarning)` z id obiektów, raz na parę), bez impulsu i bez niszczenia;
  - dla par mieszanych `destroy`–`bounce`: stosuje się tabelę z 3.6 (`destroy` ginie, `bounce` pozostaje nienaruszony, bez ostrzeżenia);
  - obiekty `bounce` przy zdefiniowanym `boundary` nie są niszczone za wyjście poza `world_box`; **przy braku sekcji `boundary` obiekty `bounce` znajdujące się przy inicjalizacji poza `world_box` również giną** (jak `destroy`). Dla obiektów `destroy` zostaje stara logika;
- `Boundary` jest zintegrowane z pętlą iteracji solvera (aby uniknąć problemu „wciskania w ścianę” przy kontakcie wielokrotnym), a `World` zna tylko interfejs `Boundary`;
- zapis korekcji z solvera: dla obiektów nie-statycznych (`inv_mass > 0`) przypisywać nowe `VecM` zarówno dla `positionXY`, jak i dla `velocityXY` oraz aktualizować `omega` (obiektów `static` nie modyfikować);
- po rozwiązaniu kolizji `rebuild_alive_objects()` i `compute_perception()` jak dziś (sensory widzą już poprawione pozycje);
- **informacja o kolizji w aktualnej klatce (`SimObject`):**
  - na samym początku `World.next_state()` (przed detekcją kolizji) wywołać `obj.clear_frame_collisions()` dla wszystkich obiektów — dane z poprzedniej klatki **nigdy** nie są zapamiętywane na kolejne klatki;
  - podczas rozwiązywania kolizji (`bounce`, `destroy` oraz kontaktów z `Boundary`) zapisywać w `SimObject` zdarzenia z bieżącej klatki (`record_collision(CollisionInfo(...))`); dla pary mieszanej `destroy`–`bounce` zdarzenie dostaje tylko obiekt `destroy` (partner `bounce` nie miał fizycznego kontaktu/impulsu);
  - `SimObject` udostępnia proste funkcje odczytu dla interfejsu `pettingzoo` i funkcji nagrody: `has_collided() -> bool` oraz `get_collisions() -> list[CollisionInfo]` (zwracające dane wyłącznie z aktualnej klatki);
- **opcjonalne logowanie zdarzeń kolizji (`.log.jsonl`):**
  - zdarzenia z bieżącej klatki (`id` obiektów / `"boundary"`, punkt kontaktu, impuls) mogą być zapisywane jako opcjonalne pole **wewnątrz słownika klatki** zwracanego przez `World.serialize()` (np. `"collision_events": [...]`, pomijane gdy puste lub wyłączone, aby nie zmieniać logu referencyjnego);
  - **zakaz** dopisywania osobnych linii JSONL poza rekordem klatki: `SimReplayerPy._preprocess_frames()` w `replay.py` traktuje każdą linię po `world_init` jako kolejną klatkę (a linię bez klucza `"objects"` jako pustą klatkę), natomiast nieznane klucze wewnątrz rekordu klatki są bezpiecznie ignorowane.

---

## 6. Plan testów

Jednostkowe (moduły czyste):

| Test | Oczekiwanie |
|---|---|
| koło–koło, czołowo, równe masy, `e=1` | wymiana prędkości |
| to samo, `e=0` | wspólna prędkość = średnia (pęd zachowany) |
| to samo, `e=0.5` | energia po = `e²` × energia przed w układzie środka masy |
| koło o `e=1` w nieruchomą ścianę (`inv_mass=0`) | odwrócenie składowej normalnej, styczna bez zmian |
| uderzenie poza osią w wielokąt | znak `omega` zgodny z `cross2(r, n)` |
| `vn > 0` (rozchodzenie) | brak impulsu |
| SAT: dwa kwadraty, nakładanie 0.3 | `depth=0.3`, `n` zgodna z osią |
| rozkład krzyża z `seeker_A` | suma pól części = pole wielokąta; każda część wypukła |
| niewypukły–koło w „wcięciu" krzyża | brak fałszywego kontaktu |
| korekcja pozycji | po korekcji `depth <= slop` |
| aliasing | po korekcji `to_moved_shape()` ma aktualny `Box` |

Integracyjne:
- `test_scenario_seek_complex.py` bez zmian i zielony (domyślny tryb `destroy`);
- scenariusz minimalny `bounce_two_balls` (dwa koła, jedna oś): pęd zachowany ±1e-9, energia wg `e`;
- piłka w pudle (`world_box`, ściana `e=0`), tysiąc kroków: pozycja zawsze w obrębie świata, prędkość normalna do ściany wygaszona.
- `check_and_destroy_initial_collisions` dla pary `bounce` na starcie: wywołuje `RuntimeWarning`, nie zmienia prędkości, nic nie niszczy (`pytest.warns`);
- obiekt `bounce` wypchnięty poza `world_box` nie jest niszczony ani usuwany (`destroyed`/`removed` = False przez cały przebieg);
- ściana `e = 0`: koło lecące w ścianę traci składową normalną, styczna bez zmian, pozycja po korekcji w obrębie świata;
- para `destroy`–`bounce`: `destroy` zniszczony, `bounce` bez zmiany prędkości i bez flagi `destroyed`; `has_collided()` = `True` tylko dla `destroy` (`bounce` bez kolizji);
- informacja o kolizji w klatce (`SimObject.has_collided()`, `get_collisions()`): w klatce ze zderzeniem (obiekt–obiekt oraz obiekt–ściana) zwraca dane kolizji (`other_id`, `kind`, `point`, `impulse`), a w kolejnej klatce bez kolizji jest pusta (`has_collided() == False`, `get_collisions() == []`);
- logowanie zdarzeń kolizji w `World.serialize()`: pole `"collision_events"` pojawia się w rekordzie klatki tylko przy włączonym logowaniu / wystąpieniu kolizji, nie psuje `replay.py` (klatka zachowuje `"state_index"`, `"time"`, `"objects"`), a domyślny log referencyjny pozostaje identyczny;
- (przyszłość, torus) obiekt przy krawędzi zderza się z obiektem po drugiej stronie szwu z tym samym impulsem co w świecie płaskim.

---

## 7. Ryzyka i pytania otwarte

1. **Tunelowanie:** brak CCD. Mitygacja: ograniczenie `v_max·dt < min(r)` w walidacji scenariusza lub podział kroku (sub-stepping) w późniejszym etapie.
2. **Drgania w spoczynku:** próg `v_rest`, `slop`, `percent`. Dostroić na testach z „piłką leżącą na ścianie".
3. **Niewypukłe wielokąty:** koszt rozkładu i liczba par; cache w `Polygon`.
4. **Rozstrzygnięte decyzje:** para mieszana `destroy`–`bounce` (p. 0.4), sprężystość ściany, ostrzeganie przy początkowym nakładaniu `bounce`, opcjonalne logowanie zdarzeń wewnątrz rekordu klatki (p. 0.5) oraz API kolizji z bieżącej klatki na `SimObject` (p. 0.6) zostały zatwierdzone.
5. **Tarcie:** poza pierwszym etapem; wymaga impulsu stycznego i ograniczenia Coulomba `|jt| <= mu*j`.
6. **Logowanie zdarzeń kolizji:** opcjonalny event wewnątrz rekordu klatki (`id`, punkt, impuls) w `World.serialize()` — bez osobnych linii JSONL, żeby `replay.py` nie widział pustych klatek. Replayer nie wymaga zmian.
7. **Torus:** brak odbić od granic, ale kontakty przez szew wymagają obrazów (3.7), a `seek_control`, sensory i replayer muszą znać topologię. Zaplanować jako osobny projekt.
8. **Interakcja z logiką sterującą** (`seek_control`): po odbiciu prędkość się zmienia gwałtownie, więc regulatory mogą wymagać strojenia. Poza zakresem tego projektu.

---

## 8. Plan wdrożenia (małe PR-y)

| PR | Zakres                                                                                                                                                              | Zmienia zachowanie symulacji? |
|---|---------------------------------------------------------------------------------------------------------------------------------------------------------------------|---|
| 1 | `material.py`, `contact.py` (koło–koło, koło–wypukły, SAT) + testy jednostkowe                                                                                      | nie |
| 2 | `impulse.py`, `correction.py` + testy                                                                                                                               | nie |
| 3 | `CollisionConfig`, builder, `exclude_none`, `to_spec_dict` warunkowo, poluzowanie `drag_lin_*`                                                                      | nie (domyślnie `destroy`) |
| 4 | `resolver.py` + integracja w `World`, bieżące dane kolizji na `SimObject` (`has_collided`/`get_collisions`) + opcjonalne `"collision_events"` w `World.serialize()` | tylko dla `bounce` (API kolizji też dla `destroy`, bez zmiany logu domyślnego) |
| 5 | `boundary.py` (`Boundary`, `WallBoundary` z `e = 0`), `boundary` w configu świata                                                                                   | tylko dla `bounce` |
| 6 | `convex.py`: rozkład niewypukłych                                                                                                                                   | tylko dla `bounce` |
| 7 | tarcie (Nie wykonywać), logowanie zdarzeń(Nie wykonywać), sub-stepping (Nie wykonywać)                                                                              | tylko dla `bounce` |
| 8 (przyszłość) | `TorusBoundary`, `pair_offsets`, dostosowanie sensorów, logiki i replayera                                                                                          | tak, osobny projekt |

Kryterium akceptacji każdego PR-a: 19 istniejących testów zielone + nowe testy danego modułu.

---

## 9. Prompty do kolejnych sesji

**Sesja A (PR 1–2, moduły czyste):**
> Zaimplementuj `sim/systems/collisions/{material,contact,impulse,correction}.py` zgodnie z sekcjami 2–3 dokumentu `docs/ODBICIA_PROJEKT.md`. Funkcje czyste, bez importu `World`/`SimObject`. Dodaj testy z sekcji 6 (jednostkowe). Nie zmieniaj istniejących plików. Uruchom `PYTHONPATH=. pytest -q tests` i pokaż wynik.

**Sesja B (PR 3, konfiguracja):**
> Dodaj `CollisionConfig` i pole `collision` według sekcji 4. Zadbaj o `exclude_none` w `dsl_to_validated_json.py` i w `test_simdsl_matches_json`, `to_spec_dict()` bez nowego klucza dla trybu `destroy`, poluzowanie `drag_lin_*` do `ge=0`. Wszystkie 19 testów ma przechodzić bez zmiany `seek_complex_scene.json` i logu referencyjnego.

**Sesja C (PR 4–5, integracja):**
> Podłącz `resolver` do `World.next_state()` i `check_and_destroy_initial_collisions()` według sekcji 5. Gdy żaden obiekt nie jest w trybie `bounce`, kod ma wykonać dokładnie starą ścieżkę. Pamiętaj o zasadzie z 1.1 pkt 3 i 3.4 (korekcja `positionXY` i `velocityXY` przez nowe `VecM` oraz aktualizacja `omega` wyłącznie dla `inv_mass > 0`, odświeżenie kształtów). Obiekty `bounce` przy zdefiniowanym `boundary` nie są niszczone ani usuwane (przy braku `boundary` giną na starcie za `world_box`); początkowe nakładanie `bounce`–`bounce` tylko ostrzega (`RuntimeWarning`), a `destroy`–`bounce` stosuje tabelę z 3.6. Granicę zrób jako strategię `Boundary` (`WallBoundary`, `e=0`) wpięte w iteracje solvera (brak „wciskania w ścianę”), tak by później dało się dodać `TorusBoundary` bez zmian w `World`. Dodaj na `SimObject` metody odczytu kolizji wyłącznie z bieżącej klatki (`has_collided()`, `get_collisions()`, zerowane na początku `next_state()` dla `pettingzoo` i funkcji nagrody) oraz opcjonalne `"collision_events"` wewnątrz rekordu klatki w `World.serialize()` (bez osobnych linii JSONL, żeby nie zaburzyć `replay.py`). Dodaj scenariusze `bounce_two_balls` i `ball_in_box`.

**Sesja D (PR 6, niewypukłe):**
> Zaimplementuj rozkład wielokąta na części wypukłe (ear clipping + Hertel–Mehlhorn) w `convex.py`, z cache w `Polygon` i metodą `convex_parts_moved()`. Nie zmieniaj formatu krotki `moved()`. Przetestuj na krzyżu z `seeker_A`.

---

## 10. Dane kontekstowe do wklejania

- Repo: `https://github.com/endis1306/Symulator-2d-periodic`, gałąź `symulator-odbicia`, commit `181e6ce`.
- Uruchamianie testów: `PYTHONPATH=. pytest -q tests` (wymaga `pydantic`, `lark`, `tqdm`, `pytest`).
- Scenariusz referencyjny: `scenarios/seek_complex_scene/` (`.simdsl`, `.json`, `.log.jsonl`); `delta_t = 0.01`, 3500 iteracji, świat 100×80, obiekty: `moving_target` (koło r=3, m=6), `seeker_A` (wielokąt niewypukły, m=3), `seeker_B` (wielokąt niewypukły, m=1); brak obiektów statycznych; zniszczenie w kroku 3002.
- Format `moved()`: koło `("circle", pos, r, Box)`, wielokąt `("polygon", points, edges, Box)`.
- Kluczowe punkty zaczepienia: `sim/core/world.py` l. 158 i 215, `sim/core/sim_object.py` l. 308 i 314, `sim/utils/collision_helpers.py` l. 159, `DSL/configs.py` (`SimObjectConfig`, `BodyParamsConfig`).
- Decyzje: `bounce` nie niszczy/nie usuwa; ściany `e = 0` (docelowo torus); nakładanie `bounce` na starcie = ostrzeżenie; para mieszana `destroy`–`bounce` = `destroy` ginie, `bounce` bez zmian i bez impulsu; opcjonalne eventy kolizji tylko wewnątrz rekordu klatki `World.serialize()` (bez osobnych linii JSONL); bieżące kolizje na `SimObject` zerowane co klatkę (`has_collided()`, `get_collisions()`).
- Zasady nienaruszalne: domyślny tryb = `destroy`; log i testy regresyjne bez zmian; moduły kolizji czyste; korekcja pozycji przez przypisanie nowego `VecM`.
