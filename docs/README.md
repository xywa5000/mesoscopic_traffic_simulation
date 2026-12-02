# Dokumentacja techniczna silnika symulacji mezoskopowej

Katalog [docs/](file:///d:/repositories/mesoscopic_traffic_simulation/docs) zawiera specyfikację inżynierską stanowiącą punkt wyjścia do implementacji właściwego silnika symulacyjnego w C++20 w katalogu [src/](file:///d:/repositories/mesoscopic_traffic_simulation/src).

## Spis dokumentów

1. **[Specyfikacja modelu mezoskopowego](file:///d:/repositories/mesoscopic_traffic_simulation/docs/model/mesoscopic_model.md)**
   * Zasady działania modelu kolejki przestrzennej (`Part A` + `Part B`), reprezentacja pojazdów, krok $\Delta t$, akumulator przepustowości, obsługa wszystkich typów węzłów oraz funkcja celu.
2. **[Kontrakt danych Python ↔ C++](file:///d:/repositories/mesoscopic_traffic_simulation/docs/api/data_contract.md)**
   * Format plików wejściowych (`*_simulation_network.json`, popyt i konfiguracja scenariusza), obowiązkowe reguły parsowania i walidacji grafu przed startem (m.in. rozwiązywanie `"none"` w `lane_turns`) oraz schemat logów wyjściowych.
3. **[Architektura silnika C++20](file:///d:/repositories/mesoscopic_traffic_simulation/docs/architecture/cpp_engine.md)**
   * Podział odpowiedzialności pomiędzy moduły `src/core/`, `src/sim/`, `src/opt/` i `src/solvers/`, struktury danych, wyznaczanie sygnalizacji metodą kolorowania grafu konfliktów oraz zależności zewnętrzne.
4. **[Plan weryfikacji i testów](file:///d:/repositories/mesoscopic_traffic_simulation/docs/verification.md)**
   * Niezmienniki fizyczne, testy na małych sieciach syntetycznych oraz testy integracyjne dla pełnej sieci Wrocławia.
5. **[Lista TODO i mapa drogowa](file:///d:/repositories/mesoscopic_traffic_simulation/docs/todo_roadmap.md)**
   * Zbiorcza lista otwartych zadań w potoku danych Pythona, bazowym silniku C++ oraz przyszłych modułach optymalizacyjnych.
