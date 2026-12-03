# Architektura silnika symulacyjnego (C++20)

Dokument przekłada specyfikację modelu mezoskopowego na strukturę modułów w [src/](file:///d:/repositories/mesoscopic_traffic_simulation/src) zdefiniowaną w [CMakeLists.txt](file:///d:/repositories/mesoscopic_traffic_simulation/CMakeLists.txt).

---

## 1. Zasady projektowe

1. **Brak stringów w gorącej pętli symulacji:** Wszystkie identyfikatory (`"INT_1"`, `"EDGE_..."`, `"CENTROID_C1"`) są mapowane podczas ładowania na gęste indeksy całkowite (`NodeId`, `EdgeId`, `LaneId` jako `uint32_t`). Tablice mapowania `string <-> uint32_t` są używane wyłącznie przy wczytywaniu i zapisie logów.
2. **Separacja danych statycznych (`core`) od stanu symulacji (`sim`):**
   * `RoadNetwork` po walidacji jest obiektem niemutowalnym (`const`).
   * Cały stan zmienny (kolejki pasów, akumulatory, pojazdy, historia skrzyżowań, stan sygnalizacji) znajduje się w `SimulationState`.
   * Dzięki temu wiele instancji symulacji może działać współbieżnie (np. w przyszłym module `opt/`) na jednej współdzielonej sieci w pamięci.
3. **Pełna deterministyczność:** Wszystkie decyzje losowe (np. losowanie czasu pojawienia pojazdu, wybór `target`, rozstrzyganie remisów) korzystają z jednego kontrolowanego generatora `std::mt19937_64` inicjalizowanego parametrem `seed`.
4. **Kolejki $O(1)$:** Kolejki na pasach `Part A` i `Part B` przechowują wpisy `{VehicleId id, double t_ready}` w strukturze o stałym koszcie operacji na obu końcach (`std::deque` lub bufor cykliczny o ustalonej pojemności $C_{\text{lane}}$ oparty o ciągły blok pamięci).

---

## 2. Podział na moduły

### 2.1. `src/core/` — Reprezentacja sieci, walidacja i prekomputacja

* **`Types.hpp`:** Silne aliasy lub lekkie indeksy (`NodeId`, `EdgeId`, `VehicleId`), enumy `NodeType`, `RoadClass`, `TurnDirection`.
* **`RoadNetwork.hpp / .cpp`:**
  * Wektory ciągłe `nodes` i `edges` indeksowane przez `NodeId` / `EdgeId`.
  * Dla każdej krawędzi: parametry `Part A` (`length_m`, `lanes_count`, `capacity_per_lane`, `sat_flow_per_lane`) oraz `Part B` (`length_m`, `lanes_count`, `capacity_per_lane`, dozwolone kierunki pasów).
  * **Prekomputowana tabela relacji skrętnych:** mapa/wektor przejść `(EdgeId current, EdgeId next) -> vector<uint8_t> allowed_part_b_lanes`, wyznaczana raz przy starcie po rozwiązaniu `"none"` i weryfikacji braków z OSM.
* **`NetworkLoader.hpp / .cpp`:** Parser JSON wczytujący `*_simulation_network.json`, wywołujący naprawę `lane_turns` oraz `NetworkValidator`.
* **`NetworkValidator.hpp / .cpp`:** Realizuje wszystkie sprawdzenia z kontraktu danych (brakujące referencje, `in_degree`/`out_degree` dla `external_entry` i `centroid`, ostrzeżenia dla `external_entry` o stopniu $> 1$, osiągalność w grafie bez tranzytu przez centroidy).
* **`SignalPlanner.hpp / .cpp`:**
  * Dla każdego węzła z `has_traffic_lights == true` buduje **macierz kolizji** par `(in_edge, out_edge)` w oparciu o `topology_clockwise` i azymuty.
  * Wykonuje **kolorowanie grafu konfliktów**, dzieląc wszystkie legalne relacje na bezkolizyjne fazy sygnalizacji.
  * Generuje statyczny plan cyklu (`SignalPlan`: kolejność faz, czasy zielonego, czas międzyzielony) przed startem pętli symulacyjnej.

### 2.2. `src/sim/` — Silnik symulacyjny, routing i metryki

* **`Vehicle.hpp`:** Lekka struktura:
  ```cpp
  struct Vehicle {
      VehicleId id;
      NodeId source;
      NodeId target;
      std::vector<EdgeId> path;
      uint32_t route_index = 0;
      double t_spawn = 0.0;
      double t_theoretical = 0.0;
  };
  ```
* **`Router.hpp / .cpp`:**
  * Interfejs `IRouter` z wymiennymi implementacjami wybieranymi parametrem konfiguracji (`DijkstraRouter`, `AStarRouter`; w przyszłości warianty dynamiczne).
  * Wymusza warunek: węzeł `type == Centroid` może być tylko początkiem lub końcem ścieżki (węzły pośrednie `Centroid` są pomijane w relaksacji).
  * Oprócz `path` zwraca `t_theoretical` będący sumą $\sum_{e \in \text{path}} (L_A(e) + L_B(e)) / v_{\text{free}}(e)$.
* **`DemandGenerator.hpp / .cpp`:**
  * Przed startem symulacji buduje dla każdego aktywnego źródła `i` rozkład dyskretny celów (`std::discrete_distribution<uint32_t>`) zgodnie z `demand_distribution` (model grawitacyjny, wagi, `od_overrides` i wykluczenie nieosiągalnych węzłów).
  * Ewaluuje przedziałowy profil czasowy $m(t)$ (`constant`, `linear`, `sinusoidal`, `gaussian_peak`, `points`) oraz generuje nowe pojazdy w trybie `poisson` (`std::poisson_distribution<int>`) lub `deterministic` (akumulator źródłowy).
* **`LaneQueue.hpp`:**
  * Przechowuje bufor `{VehicleId, double t_ready}`, pojemność `capacity`, aktualny akumulator `double accumulator = 0.0`.
  * Metody `can_accept()`, `front_ready(double t_current)`, `push(VehicleId, double t_ready)`, `pop()`.
* **`SimulationState.hpp`:**
  * Przechowuje kontener pojazdów (np. slot map / `std::vector<Vehicle>` z pulą wolnych indeksów po usunięciu pojazdu na `target`),
  * Stan wszystkich krawędzi (`Part A` pasy, `Part B` pasy),
  * Stan węzłów (`PriorityHistory` — bufor pierścieniowy ostatnich $N$ przejazdów dla każdego `priority_intersection`),
  * Bieżący czas `t_current`, licznik kroków, aktywną fazę sygnalizacji.
* **`Simulator.hpp / .cpp`:**
  * Realizuje pojedynczy krok `step(double delta_t)`:
    1. **Generacja popytu:** Tworzenie nowych pojazdów na aktywnych źródłach (`centroid`, `external_entry`), wyznaczenie `target` i `path`, wstawienie na pierwszą krawędź (lub do lokalnego bufora wejściowego źródła, jeśli pierwsza krawędź jest pełna).
    2. **Aktualizacja faz i akumulatorów:** Wyliczenie aktywnego stanu sygnalizacji dla `t_current`, aktualizacja akumulatorów w `Part A` (wszystkie pasy) oraz `Part B` (zerowanie na czerwonym, ładowanie do `A_max` na zielonym / wolnym wlocie).
    3. **Przejścia w węzłach `Part B -> Part A`:** Obsługa relacji zgodnie z typem węzła (`signalized_intersection`, `priority_intersection` z balansem historii $N$, `merge_diverge` bez priorytetu). Przekazany pojazd zwiększa `route_index` i trafia na najmniej obciążony pas kolejnego `Part A` (lub kończy trasę, jeśli `to_node == vehicle.target`).
    4. **Przejścia wewnętrzne `Part A -> Part B`:** Dla każdej krawędzi sprawdzenie gotowych pasów `Part A`, pobranie docelowych pasów `Part B` dla `path[route_index + 1]`, wybór najmniej obciążonego pasującego pasa `Part B`, przełożenie pojazdu i aktualizacja akumulatora pasa `Part A`.
    5. **Zbieranie metryk:** Zapis zdarzeń i aktualizacja liczników natężeń dla okna czasowego.
* **`MetricsCollector.hpp / .cpp`:**
  * Zbiera statystyki przejazdów (`T_real`, `T_theoretical`), buforuje logi zdarzeń (`SPAWN`, `MOVE`, `ARRIVAL`) i agreguje przepływy na krawędziach per interwał czasowy.

### 2.3. `src/opt/` i `src/solvers/` — Moduły optymalizacyjne (kolejny etap)

Moduły te zostaną zaimplementowane po uruchomieniu i walidacji bazowego silnika `core/` + `sim/`.
* **`src/opt/`:** Warstwa eksperymentów i algorytmów optymalizacji (np. strojenie planów sygnalizacji / przydziału pasów lub trasowania), wywołująca `Simulator` jako czarną skrzynkę zwracającą wartość funkcji celu $J$ (średni czas przejazdu).
* **`src/solvers/`:** Interfejsy do zewnętrznych solverów MILP (HiGHS / SCIP / GLPK) dla podproblemów statycznych (np. optymalizacja faz sygnalizacji lub projektowania sieci).

### 2.4. `src/main.cpp`

Punkt wejścia CLI:
1. Wczytanie `scenario_config`.
2. Ładowanie i walidacja sieci (`core/`).
3. Wygenerowanie planów sygnalizacji (`SignalPlanner`).
4. Uruchomienie pętli `Simulator::run()`.
5. Eksport wyników (`summary.json`, `vehicle_events`, `edge_metrics`).

---

## 3. Planowane zależności zewnętrzne C++

W `CMakeLists.txt` (np. przez `FetchContent` lub `vcpkg`) należy przewidzieć wyłącznie minimalny, sprawdzony zestaw bibliotek:
* **JSON:** `nlohmann/json` (czytelne parsowanie konfiguracji i sieci) lub `simdjson` (jeśli czas ładowania dużego pliku JSON stanie się istotny).
* **YAML:** `yaml-cpp` (obsługa konfiguracji scenariuszy i szablonów YAML z `data/processed/`).
* **Testy jednostkowe C++:** `GoogleTest` lub `Catch2` (podpinane w `tests/CMakeLists.txt` przy `-DBUILD_TESTS=ON`).
