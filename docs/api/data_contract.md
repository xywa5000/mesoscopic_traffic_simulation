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

### 3.1. Plik popytu (`traffic_generation_template.[json|yaml]`)
* Zawiera sekcje `external_entries` oraz `internal_centroids` z polami `sim_node_id`, `map_id`, `input_vehicles_per_hour` (generacja), `absorption_vehicles_per_hour` (absorpcja) oraz metadanymi przestrzennymi (`coordinates`, `distance_from_rynek_km`, `internal_road_length_km`, `highway_type`).
* **Opcjonalne pole celu:** `target_weight` ($\ge 0$, domyślnie wyliczane z wielkości kwartału / klasy drogi lub przyjmowane jako `1.0` w razie braku), wykorzystywane przez model grawitacyjny lub ważony wybór celu.
* **Opcjonalna sekcja `explicit_od_matrix`:** lista par `{source, target, vehicles_per_hour}` dla trybu jawnej macierzy OD.

### 3.2. Konfiguracja uruchomienia symulacji (`scenario_config.yaml` / `.json`)

Silnik przyjmuje ścieżkę do pliku konfiguracyjnego jako argument CLI (`meso_sim <config_file.yaml|json>`). Konfiguracja jest podzielona na sekcje logiczne:

| Sekcja / Klucz | Typ | Domyślna wartość | Jednostka / Zakres | Opis |
| --- | --- | --- | --- | --- |
| `inputs.network_path` | `string` | *(wymagane)* | ścieżka | Ścieżka do grafu sieci (`*_simulation_network.json`). |
| `inputs.demand_path` | `string` | *(wymagane)* | ścieżka | Ścieżka do pliku popytu / szablonu generacji. |
| `inputs.closures` | `list` | `[]` | opcjonalne | Lista czasowych lub stałych wyłączeń krawędzi/węzłów dla testów zakłóceń. |
| `simulation.delta_t_sec` | `double` | `1.0` | $\text{s},\ (0, 10]$ | Krok czasowy symulacji $\Delta t$ (np. `0.1`, `0.5`, `1.0`, `2.0`). |
| `simulation.duration_sec` | `double` | `3600.0` | $\text{s},\ > 0$ | Całkowity czas trwania symulacji. |
| `simulation.warmup_sec` | `double` | `0.0` | $\text{s},\ \ge 0$ | Okres rozgrzewki wyłączony ze statystyk końcowych (musi być $< \text{duration\_sec}$). |
| `simulation.seed` | `uint64` | `42` | $\ge 0$ | Ziarno generatora `std::mt19937_64` dla pełnej powtarzalności. |
| `physics.effective_vehicle_length_m` | `double` | `7.0` | $\text{m},\ > 0$ | Efektywna długość pojazdu używana do wyliczania pojemności `Part A` i `Part B`. |
| `physics.min_lane_capacity` | `int` | `1` | $\text{poj.},\ \ge 1$ | Minimalna liczba pojazdów mieszcząca się na jednym pasie krótkiej krawędzi. |
| `physics.default_saturation_flow_vph` | `double` | `1800.0` | $\text{poj./h/pas}$ | Domyślna przepustowość nasycenia pasa (do zasilania akumulatora). |
| `physics.saturation_flow_by_highway` | `map` | `{}` | $\text{poj./h/pas}$ | Opcjonalne nadpisanie przepustowości dla klas `highway` (np. `motorway: 2100`). |
| `physics.accumulator_max_cap` | `double` | `1.0` | $\text{poj.},\ \ge 1.0$ | Bazowy limit górny akumulatora na wolnym pasie / zielonym (efektywnie $\max(\text{cap}, q_{\text{sat}}\cdot\Delta t)$, brak kumulacji na pustej drodze). |
| `demand_distribution.mode` | `string` | `"gravity"` | `"gravity"`, `"weighted"`, `"uniform_reachable"`, `"explicit_matrix"` | Zasada wyznaczania rozkładu celów $P(j \mid i)$. |
| `demand_distribution.alpha` | `double` | `1.0` | $\ge 0$ | Wykładnik wagi atrakcyjności celu $W_j^{\alpha}$. |
| `demand_distribution.beta` | `double` | `1.2` | $\ge 0$ | Wykładnik tłumienia odległością $d_{ij}^{\beta}$. |
| `demand_distribution.min_distance_km` | `double` | `1.5` | $\text{km},\ > 0$ | Minimalna odległość odniesienia tłumiąca mikro-podróże między sąsiednimi kwartałami. |
| `demand_distribution.category_multipliers` | `map` | `{1.0, 0.25, 0.35, 1.0}` | $\ge 0$ | Mnożniki dla par: `external_to_internal`, `external_to_external`, `internal_to_external`, `internal_to_internal`. |
| `demand_distribution.center_attraction_bias` | `double` | `1.0` | $> 0$ | Premia ($>1.0$ dla szczytu porannego) lub osłabienie ($<1.0$) dla celów bliżej centrum (`distance_from_rynek_km`). |
| `demand_distribution.od_overrides` | `list` | `[]` | `{from, to, share}` | Jawne nadpisania udziału ruchu (`0..1`) dla wybranych relacji `source -> target`. |
| `demand_profile.generation_mode` | `string` | `"poisson"` | `"poisson"`, `"deterministic"` | Sposób realizacji napływu pojazdów w kroku $\Delta t$. |
| `demand_profile.default_segments` | `list` | `[constant 1.0]` | pokrywa `[0, duration_sec]` | Sekwencja przedziałów czasowych definiująca mnożnik $m(t)$. |
| `demand_profile.external_segments` | `list` | *(opcjonalne)* | pokrywa `[0, duration_sec]` | Osobny profil dla `external_entries` (nadpisuje `default_segments`). |
| `demand_profile.internal_segments` | `list` | *(opcjonalne)* | pokrywa `[0, duration_sec]` | Osobny profil dla `internal_centroids` (nadpisuje `default_segments`). |
| `routing.algorithm` | `string` | `"dijkstra"` | `"dijkstra"`, `"astar"` | Algorytm wyliczania `path` przy generacji pojazdu. |
| `routing.allow_centroid_transit` | `bool` | `false` | `bool` | Musi pozostać `false` (zakaz przejazdu tranzytem przez `centroid`). |
| `intersections.priority_major_ratio` | `double` | `0.75` | $(0.5, 1.0]$ | Udział pierwszeństwa dla drogi wyższej klasy na `priority_intersection`. |
| `intersections.priority_history_window_n` | `int` | `20` | $\ge 1$ | Liczba ostatnich przejazdów $N$ w oknie balansowania na węźle bez sygnalizacji. |
| `intersections.signals.cycle_sec` | `double` | `90.0` | $\text{s},\ > 0$ | Domyślna długość cyklu dla statycznego planu po kolorowaniu grafu. |
| `intersections.signals.all_red_sec` | `double` | `3.0` | $\text{s},\ \ge 0$ | Czas międzyzielony między kolejnymi fazami. |
| `intersections.signals.min_green_sec` | `double` | `10.0` | $\text{s},\ > 0$ | Minimalny czas zielonego dla fazy. |
| `output.dir` | `string` | `"data/outputs"` | ścieżka | Katalog zapisu plików wynikowych. |
| `output.aggregation_interval_sec` | `double` | `60.0` | $\text{s},\ > 0$ | Okno czasowe agregacji natężeń w `edge_metrics.csv`. |
| `output.edge_snapshot_interval_sec` | `double` | `0.0` | $\text{s},\ \ge 0$ | Interwał zrzutu chwilowego stanu każdej krawędzi do `edge_snapshots.csv` (`0.0` = wyłączone; pierwszy zrzut w `t = warmup_sec`). |
| `output.export_summary` | `bool` | `true` | `bool` | Zapis `summary.json`. |
| `output.export_edge_metrics` | `bool` | `true` | `bool` | Zapis `edge_metrics.csv`. |
| `output.export_vehicle_events` | `bool` | `true` | `bool` | Zapis zdarzeń pojazdów (`SPAWN`, `MOVE`, `ARRIVAL`). |
| `output.include_move_events` | `bool` | `false` | `bool` | Osobny przełącznik dla najcięższych logów `MOVE` (zalecane `false` dla dużych batchy). |

#### Schemat segmentów profilu czasowego (`demand_profile.*_segments[]`)

Każdy element listy zawiera `t_start_sec`, `t_end_sec` ($t_{\text{start}} < t_{\text{end}}$) oraz `type`:
* **`constant`:** `value` ($\ge 0$).
* **`linear`:** `from` ($\ge 0$), `to` ($\ge 0$).
* **`sinusoidal`:** `baseline` ($\ge 0$), `amplitude` ($\ge 0$), `period_sec` ($> 0$), `phase_rad` (domyślnie `0.0`).
* **`gaussian_peak`:** `baseline` ($\ge 0$), `peak_boost` ($\ge 0$), `peak_time_sec`, `sigma_sec` ($> 0$).
* **`points`:** lista par `[t_sec, multiplier]` posortowana rosnąco po `t_sec`.

#### Walidacja konfiguracji przy starcie

Gotowy szablon referencyjny znajduje się w [default_config.yaml](file:///d:/repositories/mesoscopic_traffic_simulation/experiments/base_scenarios/default_config.yaml). Przy wczytywaniu silnik waliduje:
1. poprawność zakresów (`delta_t_sec > 0`, `effective_vehicle_length_m > 0`, `warmup_sec < duration_sec`, istnienie plików `inputs.*`),
2. ciągłość i brak nakładania się przedziałów `[t_start_sec, t_end_sec)` w `demand_profile` na całym zakresie `[0, duration_sec]`,
3. sumę udziałów `od_overrides` dla jednego `from` ($\le 1.0$) oraz istnienie wskazanych węzłów.

W razie błędu start jest przerywany z czytelnym komunikatem diagnostycznym.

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
4. **Zrzuty stanu wszystkich krawędzi (`edge_snapshots.csv`, gdy `output.edge_snapshot_interval_sec > 0`):**
   * Wiersze dla **każdej** krawędzi w grafie co zadany interwał od `t = warmup_sec`: `timestamp_sec`, `edge_id`, `part_a_occupancy`, `part_b_occupancy`, chwilowy czas przejazdu `travel_time_sec` ($\max(T_{\text{free}}, \max_{\text{veh}}(t - t_{\text{enter\_edge}}))$), teoretyczny czas swobodny `free_travel_time_sec`, `delay_sec`, `travel_time_ratio`, średnia prędkość `mean_speed_kmh`, teoretyczna prędkość swobodna `free_speed_kmh` oraz `speed_ratio`.
   * Bufor zrzutów jest okresowo zrzucany do pliku w trakcie symulacji po przekroczeniu stałego progu w pamięci (`250 000` rekordów), a pozostała końcówka jest dopisywana przy eksporcie wyników.
