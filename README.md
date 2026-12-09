# Mesoscopic Traffic Simulation

Wydajny, hybrydowy system do mezoskopowej symulacji ruchu drogowego oraz optymalizacji sieci transportowych w oparciu o C++20 (rdzeń obliczeniowy) oraz Python 3.11+ (przygotowanie danych, eksperymenty, ewaluacja).

---

## Struktura Repozytorium

```text
mesoscopic_traffic_simulation/
├── CMakeLists.txt          # Główny plik konfiguracyjny budowania silnika (C++20)
├── pyproject.toml          # Konfiguracja środowiska i zależności warstwy Python
├── .gitignore              # Reguły ignorowania plików binarnych, tymczasowych i danych
├── README.md               # Dokumentacja projektu
│
├── data/                   # Zarządzanie danymi (ignorowane w Git oprócz .gitkeep)
│   ├── raw/                # Surowe pliki (np. wroclaw.osm.pbf)
│   ├── processed/          # Przetworzone grafy drogowe, macierze OD (origin-destination)
│   └── outputs/            # Wyniki i logi z przeprowadzonych symulacji
│
├── docs/                   # Dokumentacja badawcza i techniczna
│   ├── literature/         # Notatki z przeglądu literatury (.md)
│   ├── model/              # Sformułowanie modelu matematycznego (LaTeX / .tex)
│   └── api/                # Konfiguracja dokumentacji kodu (np. Doxygen)
│
├── src/                    # Kody źródłowe silnika symulacyjnego (C++20)
│   ├── core/               # Reprezentacja sieci drogowej (węzły, krawędzie, przepustowości)
│   ├── sim/                # Mezoskopowy silnik symulacyjny (dynamika kolejek i przepływów)
│   ├── opt/                # Algorytmy optymalizacyjne (heurystyki, metaheurystyki)
│   ├── solvers/            # Interfejsy do zewnętrznych solverów MILP (HiGHS, SCIP, GLPK)
│   └── main.cpp            # Punkt wejścia aplikacji symulacyjnej
│
├── scripts/                # Narzędzia i potoki przetwarzania danych (Python 3.11+)
│   ├── data_prep/          # Pobieranie i parsowanie OSM, ekstrakcja geometrii i grafu
│   ├── exp_runner/         # Automatyzacja uruchamiania batchy eksperymentów
│   └── utils/              # Narzędzia pomocnicze (walidacja danych, konwersje formatów)
│
├── notebooks/              # Środowisko analizy eksploracyjnej i wizualizacji
│   ├── 01_data_eda.ipynb   # Eksploracja danych wejściowych z Wrocławia
│   └── 02_results.ipynb    # Ilościowa ocena wyników i wykresy porównawcze
│
├── experiments/            # Konfiguracje scenariuszy badawczych (YAML/JSON)
│   ├── base_scenarios/     # Scenariusze referencyjne (stan obecny)
│   └── test_cases/         # Konfiguracje zakłóceń/wyłączeń infrastruktury
│
└── tests/                  # Testy automatyczne
    ├── unit/               # Testy jednostkowe (kalkulacje przepływów, komponenty)
    └── integration/        # Testy integracyjne (end-to-end: dane -> symulacja -> wynik)
```

---

## 🛠 Wymagania i Narzędzia

- **C++**: Kompilator wspierający standard C++20 (GCC >= 11, Clang >= 13, MSVC >= 2019/2022) oraz CMake >= 3.20.
- **Python**: Wersja >= 3.10 (zarządzanie pakietami przez `pip` lub `uv`).
- **Zewnętrzne biblioteki / Solvery** (opcjonalnie): HiGHS / SCIP / GLPK dla modułu `solvers/`.

---

## Szybki Start

### 1. Budowanie silnika symulacyjnego (C++)

```bash
# Konfiguracja projektu
cmake -B build -S . -DCMAKE_BUILD_TYPE=Release

# Kompilacja
cmake --build build --config Release

# Uruchomienie silnika
./build/meso_sim
```

### 2. Konfiguracja środowiska Python

```bash
# Utworzenie i aktywacja środowiska wirtualnego
python -m venv .venv
source .venv/bin/activate  # Linux/macOS
# lub: .venv\Scripts\Activate.ps1  # Windows PowerShell

# Instalacja zależności
pip install -e .

# Instalacja zależności deweloperskich (opcjonalnie)
pip install -e ".[dev]"
```

### 3. Przygotowanie danych OSM i filtracja poziomu szczegółowości (Cutoff)

Projekt umożliwia elastyczne odcinanie sieci drogowej na wybranym poziomie hierarchii funkcjonalnej:

```bash
# Wyświetlenie dostępnych poziomów odcięcia
python scripts/data_prep/check_map.py --list-cutoffs

# Pobranie i wycięcie danych z odcięciem na poziomie głównych arterii (primary):
python scripts/data_prep/download_osm.py --cutoff primary

# Wizualizacja sieci z odcięciem na poziomie dróg zbiorczych (secondary):
python scripts/data_prep/check_map.py --cutoff secondary
```

Dostępne poziomy odcięcia:
* `motorway` – tylko autostrady i AOW (A8/A4)
* `trunk` – drogi ekspresowe i tranzytowe (+ autostrady)
* `primary` – główne arterie miejskie i trasy wylotowe
* `secondary` – drogi zbiorcze i powiatowe
* `tertiary` – drogi lokalne kluczowe
* `residential` – pełna sieć drogowa z ulicami osiedlowymi (domyślny)
* `service` – drogi wewnętrzne, parkingi i dojazdy

### 4. Kontrakcja topologiczna grafu (Super-nodes / Centroids)

Zamiast prostego usuwania ulic osiedlowych, algorytm agreguje kwartały/kieszenie osiedlowe otoczone przez drogi wyższej klasy do pojedynczych wierzchołków (`centroids`) połączonych łącznikami wirtualnymi (`connectors`) z punktami wlotowymi do szkieletu (`gateways`):

* **Topologiczny podział wzdłuż rzek i barier wodnych (Podejście 2)**: Kwartały przecięte mostami (np. Odra, Oława, Widawa, Ślęza) są dzielone na niezależne pod-centroidy dla każdego brzegu, co uniemożliwia nierealistyczną „teleportację” pojazdów nad rzekami i odtwarza wąskie gardła na mostach.
* **Analiza spójności (LCC)**: Automatyczne odrzucanie niespójnych wysp peryferyjnych (np. odciętych pętli pod autostradą A4).
* **Filtr korytarzy wjazdowych z zewnątrz (`external_entries`)**: Wykrywanie rzeczywistych punktów wlotowych na obrzeżach obszaru symulacji z filtrem odległości od krawędzi BBoxa (`--max-entry-border-dist`, domyślnie 1500 m) odsiewającym ślepe zaułki wewnątrz miasta.
* **Filtrowanie pasów rozdziału i artefaktów**: Odrzucanie wąskich poligonów między jezdniami (`min_face_width_m = 25 m`) oraz trywialnych przewiązek o zbyt krótkiej sieci wewnętrznej (`min_internal_road_length_m = 60 m`).

```bash
# Uproszczenie sieci: szkielet do poziomu tertiary, zwijanie uliczek osiedlowych (residential)
python scripts/data_prep/contract_network.py --skeleton-level tertiary --minor-level residential --plot-preview
```

Wynik:
* Struktura grafu zapisywana w `data/processed/wroclaw_contracted_tertiary_residential.json`.
* Czysty podgląd wizualny w `data/outputs/wroclaw_contracted_tertiary_residential_preview.png`.
* Podgląd z identyfikatorami (`C1..Cn`, `E1..En`) w `data/outputs/wroclaw_contracted_tertiary_residential_labeled.png`.

### 5. Budowa grafu symulacyjnego dla C++ (Klasteryzacja skrzyżowań, wloty Część A/B)

Dedykowany skrypt przekształca skontrahowaną sieć w pełny, skierowany graf symulacyjny dla silnika mezoskopowego:
* **Klasteryzacja skrzyżowań (domyślnie 35 m)**: Łączenie mikrowęzłów i łącznic za wysepkami w obrębie tej samej sygnalizacji, z zachowaniem ścisłej separacji skrzyżowań wielopoziomowych (różne warstwy `layer` / wiadukty / tunele).
* **Scalanie równoległych wlotów / prawoskrętów (`merge_parallel_road_edges`)**: Łączenie osobnych jezdni prawoskrętów lub łącznic łączących tę samą parę węzłów `(X -> V)` z główną jezdnią, z sumowaniem pasów w `Part B` i zachowaniem kolejności `lane_turns` od lewej do prawej.
* **Partycjonowanie krawędzi (Część A i B)**: Wydzielenie przelotowego odcinka dojazdowego (`Part A`) oraz wlotu / kieszeni skrętowej przed skrzyżowaniem (`Part B`: 50 m lub połowa odcinka) wraz z układem pasów i relacjami skrętu.
* **Detekcja sygnalizacji świetlnej (`has_traffic_lights`)**: Dwuetapowe przypisywanie sygnalizacji z OSM do węzłów skrzyżowań (na podstawie węzłów w klastrze oraz sygnalizatorów na krawędziach dojazdowych w promieniu `signal_snap_radius_m`, domyślnie 45 m).
* **Topologia kątowa**: Wyliczenie kolejności wlotów i wylotów wokół każdego wierzchołka zgodnie z ruchem wskazówek zegara (`topology_clockwise`).

```bash
# Budowa skierowanego grafu symulacyjnego i generowanie podglądu wysokiej rozdzielczości:
python scripts/data_prep/build_simulation_graph.py --plot-preview
```

Wynik:
* Docelowy graf symulacyjny w `data/processed/wroclaw_simulation_network.json` (wczytywany bezpośrednio przez silnik C++).
* Wysokiej rozdzielczości mapa grafu symulacyjnego z wyróżnionymi wlotami i sygnalizacją w `data/outputs/wroclaw_simulation_network_preview.png`.

### 6. Generowanie szablonu parametrów generowania ruchu (Popyt / Źródła)

Aby umożliwić ręczne definiowanie natężenia ruchu wchodzącego do symulacji (zarówno z zewnątrz miasta, jak i z poszczególnych kwartałów osiedlowych), skrypt generuje czytelny plik szablonu (JSON lub YAML) w katalogu `data/processed/`:

```bash
# Wygenerowanie pustego szablonu (z zerami) w formacie JSON:
python scripts/data_prep/generate_demand_template.py

# Wygenerowanie szablonu w czytelnym formacie YAML z podpowiedziami heurystycznymi:
python scripts/data_prep/generate_demand_template.py --format yaml --preset-heuristic
```

Pliki trafiają do `data/processed/traffic_generation_template.[json|yaml]`. Każdy węzeł źródłowy posiada etykietę `map_id` (`E1..En` lub `C1..Cm`) oraz `sim_node_id` odpowiadające grafowi symulacyjnemu.

### 7. Uruchamianie testów

- **Python (pytest)**:
  ```bash
  pytest
  ```
- **C++ (CTest)**:
  ```bash
  cmake -B build -S . -DBUILD_TESTS=ON
  cmake --build build
  ctest --test-dir build --output-on-failure
  ```
