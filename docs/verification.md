# Plan weryfikacji i kryteria akceptacji silnika C++

Dokument określa zestaw testów jednostkowych i integracyjnych (w `tests/unit/` oraz `tests/integration/`), które silnik musi spełnić przed włączeniem modułów optymalizacji.

---

## 1. Niezmienniki fizyczne i logiczne (sprawdzane w każdym teście)

1. **Zasada zachowania liczby pojazdów:**
   $$N_{\text{spawned}} = N_{\text{in\_network}} + N_{\text{in\_source\_buffers}} + N_{\text{arrived}}$$
2. **Ograniczenia pojemnościowe:** Liczba pojazdów w kolejce dowolnego pasa `Part A` lub `Part B` nigdy nie przekracza $C_{\text{lane}}$.
3. **Brak tranzytu przez centroidy:** Żaden wyliczony `path` nie zawiera węzła `type == "centroid"` na pozycjach pośrednich.
4. **Spójność czasów przejazdu:** Dla każdego obsłużonego pojazdu $T_{\text{real}} \ge T_{\text{theoretical}}$ (z dokładnością do dyskretyzacji kroku $\Delta t$).
5. **Deterministyczność:** Dwa uruchomienia z tym samym plikiem scenariusza i tym samym `seed` muszą dać bitowo/liczbowo identyczne wyniki (`summary.json` i `edge_metrics.csv`).

---

## 2. Testy na małych grafach syntetycznych (*Toy Networks*)

1. **Pojedynczy odcinek (`Part A` + `Part B`):**
   * 1 pojazd na pustej krawędzi o znanej długości $L$ i prędkości $v_{\text{free}}$ powinien dotrzeć do celu w czasie $\approx L / v_{\text{free}}$.
2. **Niezależność od kroku $\Delta t$ (test akumulatora):**
   * Stały napływ pojazdów przy przepustowości $1800\text{ poj./h}$ puszczony dla $\Delta t \in \{0.1\text{ s}, 0.5\text{ s}, 1.0\text{ s}, 2.0\text{ s}\}$ musi dać zbliżoną liczbę przepuszczonych pojazdów w oknie 10 minut.
   * Po 60 s pustego pasa na zielonym świetle do kolejki wjeżdża kolumna — w pierwszym kroku przejeżdża co najwyżej 1 pojazd na pas (weryfikacja braku kumulacji na pustym pasie).
3. **Zwężenie i rozszerzenie pasów (`Part A` $\to$ `Part B`):**
   * Krawędź z 2 pasami w `Part A` i 4 pasami w `Part B`: łączny wypływ do `Part B` nie przekracza limitu 2 pasów z `Part A`.
   * Krawędź z rozdziałem relacji w `Part B` (`left` vs `through`): pojazd stojący na pasie `through` na czerwonym świetle nie blokuje pojazdu jadącego na pas `left` na zielonym świetle.
4. **Spillback (blokowanie wsteczne):**
   * Zablokowanie odpływu za skrzyżowaniem wypełnia kolejno `Part A`, a następnie blokuje przejście `Part A -> Part B` i wlot przed skrzyżowaniem — bez przepełnienia kolejek i bez zawieszenia pętli symulacji.
5. **Sygnalizacja z kolorowania grafu i `priority_intersection`:**
   * Na prostym skrzyżowaniu 4-wlotowym macierz kolizji + kolorowanie grafu dzieli relacje na bezkolizyjne fazy; na czerwonym akumulator spada do `0`.
   * Na skrzyżowaniu bez sygnalizacji (`primary` vs `tertiary`) proporcja przepuszczonych pojazdów pod pełnym nasyceniem zbiega w oknie historii $N$ do zadanej wagi priorytetowej (np. 75% / 25%).
6. **Węzeł `merge_diverge`:**
   * Dwa strumienie łączące się na autostradzie wjeżdżają bez blokowania priorytetem, ograniczone wyłącznie akumulatorem i pojemnością wylotu.

---

## 3. Testy integracyjne na sieci Wrocławia

* **Walidacja przy wczytywaniu:** `NetworkValidator` poprawnie ładuje `data/processed/wroclaw_simulation_network.json`, rozwiązuje wszystkie tagi `"none"` / brakujące relacje w `lane_turns`, wykrywa węzły takie jak `E18` (`in_degree == 0`) i `E9`/`E17` (`degree > 1`), nie dopuszczając do błędów routingu.
* **Test pełnego przebiegu (Smoke + Benchmark):** Symulacja np. 1 godziny ruchu na całej sieci (`5886` węzłów, `22771` krawędzi), kontrola niezmienników oraz pomiar czasu wykonania CPU i zużycia pamięci.
