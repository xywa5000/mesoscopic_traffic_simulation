# Kontrakt danych wejściowych i wyjściowych (Python ↔ C++)

Dokument definiuje format plików wymienianych pomiędzy warstwą przygotowania danych (Python w `scripts/data_prep/`) a silnikiem symulacyjnym C++20 (`meso_sim`), a także obowiązkowe reguły walidacji i naprawy grafu przed startem symulacji.

---

## 1. Wejście 1: Graf sieci symulacyjnej (`*_simulation_network.json`)

Źródłem jest plik generowany przez `scripts/data_prep/build_simulation_graph.py` (np. `data/processed/wroclaw_simulation_network.json`).

### 1.1. Struktura węzła (`nodes[]`)

| Pole | Wymagane | Typ | Opis / wykorzystanie w C++ |
| --- | --- | --- | --- |
| `id` | Tak | `string` | Unikalny identyfikator tekstowy (`INT_*`, `CENTROID_*`, `ENTRY_*`), mapowany przy starcie na gęsty indeks `NodeId` (`uint32_t`). |
| `type` | Tak | `string` | Jedno z: `centroid`, `external_entry`, `signalized_intersection`, `priority_intersection`, `merge_diverge` (oraz fallback `intersection`). |
| `has_traffic_lights` | Tak | `bool` | Czy węzeł ma sygnalizację świetlną. |
| `incoming_edge_ids` | Tak | `string[]` | Lista krawędzi wchodzących. |
| `outgoing_edge_ids` | Tak | `string[]` | Lista krawędzi wychodzących. |
| `topology_clockwise` | Tak | `string[]` | Kolejność kątowa wszystkich krawędzi incydentnych zgodnie z ruchem wskazówek zegara (do wyznaczania relacji skrętnych i macierzy kolizji). |
| `_incident_bearings` | Tak | `map<string, double>` | Azymuty $[0^\circ, 360^\circ)$ krawędzi przy węźle — wykorzystywane do klasyfikacji manewru (`left`, `through`, `right`, `u_turn`). |
| `layer` | Nie | `int` | Warstwa wysokościowa (np. wiadukt/tunel). |
| `coords` | Nie | `[lon, lat]` | Współrzędne geograficzne do logów i wizualizacji. |
| `map_id` | Nie | `string` | Krótki identyfikator dla centroidów i wlotów (`C1..Cn`, `E1..Em`). |

### 1.2. Struktura krawędzi (`edges[]`)

| Pole | Wymagane | Typ | Opis / wykorzystanie w C++ |
| --- | --- | --- | --- |
| `id` | Tak | `string` | Unikalny identyfikator krawędzi, mapowany na `EdgeId` (`uint32_t`). |
| `from_node` | Tak | `string` | ID węzła początkowego. |
| `to_node` | Tak | `string` | ID węzła końcowego. |
| `highway` | Tak | `string` | Klasa funkcjonalna drogi (`motorway`, `trunk`, `primary`, `secondary`, `tertiary`, `connector`, itp.) — używana do priorytetów i domyślnych przepustowości. |
| `speed_limit_kmh` | Tak | `number` | Prędkość maksymalna $[\text{km/h}]$, przeliczana na $v_{\text{free}} = \text{speed\_limit\_kmh} / 3.6\ [\text{m/s}]$. |
| `total_length_m` | Tak | `number` | Całkowita długość krawędzi $[\text{m}]$. |
| `part_a.length_m` | Tak | `number` | Długość segmentu `Part A` $[\text{m}]$. |
| `part_a.lanes_count` | Tak | `int` | Liczba pasów `Part A` ($\ge 1$). |
| `part_b.length_m` | Tak | `number` | Długość segmentu `Part B` $[\text{m}]$ ($> 0$). |
| `part_b.lanes_count` | Tak | `int` | Liczba pasów `Part B` ($\ge 1$). |
| `part_b.lane_turns` | Tak | `string[]` | Tagi dozwolonych skrętów per pas (np. `"left"`, `"through"`, `"right"`, `"through;right"`, `"none"`). |
| `name`, `coords` | Nie | `string`, `list` | Metadane opisowe / geometria do logów i eksportu map. |

---

## 2. Parsowanie, naprawa i walidacja grafu przed startem

Zanim wystartuje pętla symulacji oraz przed wyliczeniem jakiejkolwiek trasy `path`, loader sieci w C++ **musi** wykonać etap przygotowania i walidacji grafu:

### 2.1. Rozwiązywanie tagów `lane_turns` i `"none"`
* Każdy token z `part_b.lane_turns` jest parsowany na zbiór kierunków (`left`, `through`, `right`, `slight_left`, `slight_right`, `reverse`).
* **Obsługa `"none"` oraz niespójności OSM:**
  * Tag `"none"` lub pusty wpis oznacza brak jawnej restrykcji — na etapie parsowania taki pas dostaje automatycznie domyślny zestaw relacji lub pełen dostęp do istniejących wyjść z węzła.
  * Dla każdej pary `(krawędź_wejściowa e, krawędź_wyjściowa e_next)` w węźle `to_node` na podstawie `_incident_bearings` wyznaczany jest kąt skrętu i klasyfikacja manewru.
  * Jeśli z grafu wynika, że relacja `(e -> e_next)` jest legalnym ruchem w węźle (nie jest zakazanym zawracaniem i nie wchodzi w tranzyt przez centroid), a w `part_b.lane_turns` **żaden pas** nie pasuje do jej kierunku (np. 1-pasowa droga z domyślnym `["through"]` kończąca się zakrętem w lewo/prawo na skrzyżowaniu typu T), parser automatycznie przypisuje tę relację do odpowiedniego skrajnego pasa w `Part B`, tak aby graf nie zawierał zablokowanych ścieżek.
* Wynikiem tego etapu jest gotowa tablica przeglądowa: dla każdej dozwolonej pary `(e, e_next)` znamy niepusty wektor indeksów pasów w `Part B(e)`.

### 2.2. Walidacja topologiczna przed startem symulacji
Loader sprawdza następujące niezmienniki i raportuje błędy/ostrzeżenia w logu startowym:
1. **Brak brakujących referencji:** wszystkie `from_node`, `to_node`, `incoming_edge_ids`, `outgoing_edge_ids`, `topology_clockwise` muszą wskazywać istniejące obiekty.
2. **Spójność parametrów fizycznych:** `speed_limit_kmh > 0`, `lanes_count >= 1`, `length_m >= 0` (dla `Part B`: `length_m > 0`). Wyliczenie `capacity_per_lane = max(1, floor(length_m / effective_vehicle_length_m))`.
3. **Weryfikacja źródeł i celów (`centroid` i `external_entry`):**
   * Wykrycie węzłów źródłowych/docelowych o zerowym stopniu wejściowym (`in_degree == 0`, np. jednokierunkowy wlot `E18`) lub zerowym stopniu wyjściowym (`out_degree == 0`).
   * Węzeł z `out_degree == 0` nie może generować pojazdów (`source`); węzeł z `in_degree == 0` nie może być celem (`target`).
   * Ostrzeżenie walidatora, jeśli `external_entry` ma `in_degree > 1` lub `out_degree > 1` (np. przypadek podpiętego łącznika osiedlowego do wlotu zewnętrznego jak w `E9`/`E17`).
4. **Osiągalność w grafie:** Dla aktywnych par `(source, target)` (lub przynajmniej z każdego `source` do zbioru osiągalnych `target`) ścieżka musi istnieć bez przechodzenia przez pośrednie węzły `centroid`. Niedostępne cele są wykluczane z puli losowania `target` dla danego `source`, a sytuacja jest logowana.

---

## 3. Wejście 2: Popyt i konfiguracja scenariusza

### 3.1. Plik popytu (`traffic_generation_template.[json|yaml]` + docelowo prawdopodobieństwa podróży)
* Zawiera sekcje `external_entries` oraz `internal_centroids` z polami `sim_node_id`, `map_id` oraz `input_vehicles_per_hour`.
* **Rozszerzenie docelowe (`TODO`):** przypisanie rozkładu prawdopodobieństwa wyboru celu (`target_distribution` lub macierz OD) dla każdej pary lub waga atrakcyjności per węzeł docelowy. Do czasu jego wprowadzenia szablon może korzystać z domyślnej wagi proporcjonalnej (np. równomiernej po osiągalnych celach lub ważonej popytem węzła).

### 3.2. Konfiguracja uruchomienia symulacji (`scenario_config.yaml|json`)

Parametry przekazywane do `meso_sim <config>`:
* `network_path`: ścieżka do grafu sieci (`*_simulation_network.json`),
* `demand_path`: ścieżka do pliku popytu,
* `delta_t_sec`: krok czasowy symulacji $[\text{s}]$ (np. `0.1`, `0.5`, `1.0`, `2.0`),
* `duration_sec`: czas trwania symulacji $[\text{s}]$ (oraz opcjonalnie `warmup_sec`),
* `seed`: ziarno generatora liczb losowych (`uint64_t`) dla pełnej deterministyczności,
* `routing_algorithm`: identyfikator algorytmu wyznaczania `path` (np. `"dijkstra"`, `"astar"`),
* `vehicle_length_m`: efektywna długość pojazdu do obliczania pojemności (domyślnie np. `7.0`),
* `saturation_flow_per_lane_vph`: domyślna przepustowość nasycenia na pas (np. `1800` poj./h/pas, z możliwością nadpisania per klasa `highway`),
* `priority_split`: proporcja priorytetu na skrzyżowaniach bez sygnalizacji (np. `0.75` / `0.25`) oraz `history_window_n` (liczba ostatnich przejazdów $N$),
* `output`: katalog wyjściowy, interwał agregacji natężeń (`aggregation_interval_sec`, np. `60` lub `300`), włączenie logów szczegółowych pojazdów.

---

## 4. Wyjście: Logi i metryki (`data/outputs/`)

Każde uruchomienie silnika zapisuje zestaw plików wynikowych:

1. **Podsumowanie globalne (`summary.json`):**
   * Liczba wygenerowanych pojazdów, liczba obsłużonych (`arrived`), liczba pozostałych w sieci na koniec symulacji.
   * Średni rzeczywisty czas przejazdu ($\bar{T}_{\text{real}}$), średni teoretyczny czas swobodny ($\bar{T}_{\text{theoretical}}$), średnie opóźnienie, całkowity czas w sieci.
   * Metadane uruchomienia (`seed`, `delta_t_sec`, `routing_algorithm`, czas wykonania CPU).
2. **Logi zdarzeń pojazdów (`vehicle_events.csv` lub `.jsonl`):**
   * Zdarzenia cyklu życia: `SPAWN` (`timestamp`, `vehicle_id`, `source`, `target`, `t_theoretical`),
   * `MOVE` (`timestamp`, `vehicle_id`, `from_segment`, `to_segment`, `edge_id`, `lane_idx`),
   * `ARRIVAL` (`timestamp`, `vehicle_id`, `source`, `target`, `t_spawn`, `t_real`, `t_theoretical`).
3. **Natężenia ruchu na krawędziach (`edge_metrics.csv`):**
   * Wiersze per `(timestamp_bucket, edge_id)`: liczba pojazdów, które opuściły krawędź w danym oknie (natężenie chwilowe / przeliczone na poj./h), średnia zajętość `Part A` i `Part B`, średni czas przejazdu krawędzi.
