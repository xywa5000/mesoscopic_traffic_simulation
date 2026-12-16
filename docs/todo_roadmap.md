# Lista TODO i mapa drogowa rozwoju

Poniższa lista zbiera zidentyfikowane zadania otwarte zarówno w warstwie przygotowania danych (Python), jak i w samym silniku symulacyjnym (C++) — uporządkowane według priorytetu wdrożenia.

---

## 1. Dane wejściowe i przygotowanie grafu (`scripts/data_prep/`)

- [ ] **Wykluczenie skrzyżowań na `external_entry`:** Dopracować `scripts/data_prep/build_simulation_graph.py` / `contract_network.py`, tak aby węzeł typu `external_entry` był zawsze wyłącznie punktem krańcowym drogi na krawędzi obszaru mapy, a nie skrzyżowaniem z innymi krawędziami lub łącznikami osiedlowymi (obecnie wykryte przypadki w sieci Wrocławia: `INT_4184` / `E9` oraz `INT_7383` / `E17`, gdzie podpięty jest `CENTROID_C388` / `CENTROID_C380`).
- [ ] **Diagnoza jednokierunkowych wlotów bez powrotu (np. `E18`):** Sprawdzić przyczynę powstawania węzłów `external_entry` o zerowym stopniu wejściowym (`INT_131` / `E18` na S8 — `in: 0, out: 1`) w danych OpenStreetMap oraz w potoku ekstrakcji `download_osm.py` -> `build_simulation_graph.py` (np. ucięcie tylko jednej jezdni autostrady na granicy BBoxa lub brak parowania wlot/wylot).
- [ ] **Rozszerzenie generatora szablonu popytu o wagi celów:** Dodać w `scripts/data_prep/generate_demand_template.py` automatyczne wyliczanie pola `target_weight` (na bazie wielkości kwartału, klasy drogi i bliskości centrum) oraz wsparcie opcjonalnej macierzy `explicit_od_matrix` zgodnie ze specyfikacją w `docs/api/data_contract.md`.
- [ ] **Niełączenie wielowlotowych rond w jeden wierzchołek (`build_simulation_graph.py`):** Rozdzielić w `scripts/data_prep/build_simulation_graph.py` (klasteryzacja w Stage 1 / `extract_graph_junction_merge_edges`) obsługę dużych wielowlotowych rond oraz rond z sygnalizacją świetlną (np. Rondo Powstańców Śląskich / `INT_235` — 6 wlotów i 6 wylotów), tak aby tarcza/jezdnia obwiedniowa ronda zachowywała swoje krawędzie buforujące zamiast zwijania całego ronda w pojedynczy węzeł. **Przyczyna:** zwinięcie wielowlotowego ronda do 1 wierzchołka usuwa pojemność wewnętrznej tarczy ronda, zmusza `SignalPlanner` do podziału 27 manewrów na 5–6 wykluczających się faz (zaledwie ~15–18% zielonego na główną oś zamiast ~45–55% w układzie pierścieniowym) oraz zniekształca azymuty wlotów i tagi `turn:lanes` (np. `right|right|right`), drastycznie obniżając przepustowość głównych arterii.
- [x] **Ekstrakcja sygnalizacji świetlnej z OSM:** Naprawiono w `build_simulation_graph.py` (`snap_traffic_signals_to_junctions` + `assign_traffic_lights_from_approaches`), dzięki czemu skrzyżowania z sygnalizacją (`has_traffic_lights: true`) są poprawnie wykrywane i zliczane w `signalized_intersections`.

---

## 2. Silnik symulacyjny C++ — wersja bazowa (`src/core/`, `src/sim/`)

- [ ] **Parser i walidator sieci:** Implementacja `NetworkLoader` + `NetworkValidator` z rozwiązywaniem tagów `"none"` w `lane_turns`, kontrolą `in_degree`/`out_degree` dla źródeł i celów oraz raportowaniem ostrzeżeń dla anomalii topologicznych.
- [ ] **Generator planów sygnalizacji przed startem symulacji:** Budowa macierzy kolizji na bazie `topology_clockwise` i azymutów oraz wyznaczanie faz metodą kolorowania grafu konfliktów (`SignalPlanner`).
- [ ] **Szczegółowe reguły dla różnych podtypów skrzyżowań bez sygnalizacji:** Rozbudować domyślną regułę proporcjonalną (np. 75% / 25% dla wyższej klasy `highway` + historia $N$ przejazdów) o dedykowane warianty (np. ronda, skrzyżowania równorzędne z zasadą prawej ręki, drogi z pierwszeństwem łamanym).
- [ ] **Wymienne algorytmy routingu (`path`):** Implementacja co najmniej dwóch wariantów wybieranych z konfiguracji (np. `Dijkstra`, `A*`), z opcją późniejszego rozszerzenia o routing dynamiczny po bieżących czasach przejazdu.
- [ ] **Logowanie zdarzeń i metryk:** Eksport zdarzeń pojazdów (`SPAWN`, `MOVE`, `ARRIVAL`), statystyk czasów przejazdu (`T_real` vs `T_theoretical`) oraz natężeń na krawędziach per timestamp.

---

## 3. Rozwój zaawansowany i optymalizacja (`src/sim/`, `src/opt/`, `src/solvers/`)

- [ ] **Adaptacyjna sygnalizacja świetlna:** Rozszerzenie `SignalPlanner` / sterownika skrzyżowania o tryb dynamiczny, dostosowujący długości faz zielonego lub kolejność faz do aktualnych kolejek na wlotach `Part B`.
- [ ] **Warstwa optymalizacyjna (`src/opt/`):** Podpięcie algorytmów optymalizacyjnych (heurystyki / metaheurystyki) minimalizujących średni czas przejazdu pojazdów w sieci.
- [ ] **Integracja z solverami MILP (`src/solvers/`):** Połączenie z HiGHS / SCIP / GLPK dla statycznych podproblemów optymalizacyjnych (np. koordynacja sygnalizacji lub wybór zmian infrastrukturalnych).
