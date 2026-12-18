# Mesoscopic Traffic Simulation

Wydajny, hybrydowy system do mezoskopowej symulacji ruchu drogowego oraz optymalizacji sieci transportowych oparty na C++20 (rdzeń obliczeniowy) oraz Pythonie 3.10+ (przygotowanie danych, eksperymenty, analiza i wizualizacja wyników).

---

## Struktura Repozytorium

```text
mesoscopic_traffic_simulation/
├── CMakeLists.txt                   # Konfiguracja budowania silnika C++20 (meso_sim)
├── pyproject.toml                   # Konfiguracja środowiska i zależności Python
├── .gitignore                       # Reguły ignorowania plików binarnych, tymczasowych i danych
├── README.md                        # Dokumentacja projektu
│
├── data/                            # Katalog danych (ignorowany w Git poza .gitkeep)
│   ├── raw/                         # Surowe dane OSM (np. wroclaw.osm.pbf)
│   ├── processed/                   # Przetworzone grafy drogowe i szablony popytu
│   └── outputs/                     # Wyniki symulacji, logi, wykresy i animacje
│
├── docs/                            # Dokumentacja techniczna i badawcza
│   ├── api/                         # Kontrakt danych Python <-> C++ (data_contract.md)
│   ├── architecture/                # Architektura silnika C++ (cpp_engine.md)
│   ├── literature/                  # Notatki z przeglądu literatury
│   └── model/                       # Sformułowanie modelu mezoskopowego (mesoscopic_model.md)
│
├── src/                             # Kody źródłowe silnika symulacyjnego (C++20)
│   ├── core/                        # Reprezentacja sieci, walidacja i planowanie sygnalizacji
│   ├── sim/                         # Silnik symulacyjny (kolejki pasów, routing, popyt, metryki)
│   ├── opt/                         # Moduły optymalizacyjne
│   ├── solvers/                     # Interfejsy do zewnętrznych solverów MILP (HiGHS, SCIP, GLPK)
│   └── main.cpp                     # Punkt wejścia CLI silnika (meso_sim)
│
├── scripts/                         # Narzędzia i potoki przetwarzania w Pythonie
│   ├── analysis/                    # Analiza wyników, wykresy, heatmapy i animacje mapy
│   ├── data_prep/                   # Pobieranie OSM, kontrakcja grafu, budowa sieci dla C++
│   ├── exp_runner/                  # Automatyzacja uruchamiania eksperymentów
│   └── utils/                       # Narzędzia pomocnicze (hierarchia drogowa OSM)
│
├── notebooks/                       # Notatniki Jupyter do eksploracji i analizy
│   ├── 01_data_eda.ipynb            # Eksploracja danych wejściowych z Wrocławia
│   └── 02_results.ipynb             # Ocena ilościowa wyników symulacji
│
├── experiments/                     # Konfiguracje scenariuszy (YAML/JSON)
│   ├── base_scenarios/              # Scenariusze bazowe i default_config.yaml
│   ├── wroclaw_morning_peak/        # Scenariusz porannego szczytu we Wrocławiu (config.yaml, demand.yaml)
│   └── test_cases/                  # Konfiguracje zakłóceń i wyłączeń infrastruktury
│
└── tests/                           # Testy automatyczne
    ├── unit/                        # Testy jednostkowe (C++ i Python)
    └── integration/                 # Testy integracyjne (end-to-end)
```

---

## Wymagania i Narzędzia

- **C++**: Kompilator wspierający standard C++20 (GCC >= 11, Clang >= 13 lub MSVC >= 2019/2022) oraz CMake >= 3.20.
- **Biblioteki C++**: `nlohmann_json` oraz `yaml-cpp` (oraz `GTest` opcjonalnie przy `-DBUILD_TESTS=ON`).
- **Python**: Wersja >= 3.10 (zarządzanie pakietami przez `pip` lub `uv`).
- **Narzędzia systemowe (opcjonalne / do wybranych kroków)**:
  - `osmium-tool` (`osmium` w `PATH`) — wymagane przez `download_osm.py` do wycinania BBoxa i filtrowania tagów `.osm.pbf`.
  - `ffmpeg` — opcjonalnie do eksportu animacji mapy w formacie `.mp4` (bez niego animacja zapisywana jest jako `.gif`).
  - Solvery MILP (HiGHS / SCIP / GLPK) — opcjonalnie dla modułu `src/solvers/`.

---

## Szybki Start: scenariusz `wroclaw_morning_peak`

Poniższa ścieżka prowadzi krok po kroku od zbudowania projektu do uruchomienia symulacji porannego szczytu we Wrocławiu (`experiments/wroclaw_morning_peak/config.yaml`) i wygenerowania pełnego podglądu wyników.

### 1. Zbudowanie silnika C++ oraz konfiguracja środowiska Python

```bash
# Konfiguracja i kompilacja silnika C++ (tryb Release)
cmake -B build -S . -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release

# Utworzenie i aktywacja środowiska wirtualnego Python
python -m venv .venv
source .venv/bin/activate              # Linux/macOS
# lub w Windows PowerShell: .venv\Scripts\Activate.ps1

# Instalacja pakietu i zależności Python
pip install -e .
```

### 2. Przygotowanie sieci drogowej (jeśli nie została jeszcze wygenerowana)

Scenariusz `wroclaw_morning_peak` korzysta z pliku `data/processed/wroclaw_simulation_network.json` oraz gotowego popytu z `experiments/wroclaw_morning_peak/demand.yaml`. Jeśli katalog `data/processed/` jest pusty (np. po świeżym klonowaniu repozytorium), wygeneruj sieć trzema poleceniami:

```bash
python scripts/data_prep/download_osm.py
python scripts/data_prep/contract_network.py
python scripts/data_prep/build_simulation_graph.py
```

Jeśli plik `data/processed/wroclaw_simulation_network.json` już istnieje, możesz pominąć ten krok.

### 3. Uruchomienie symulacji `wroclaw_morning_peak`

```bash
./build/meso_sim experiments/wroclaw_morning_peak/config.yaml
```

Konfiguracja scenariusza ma ustawione `timestamp_dir: true`, więc silnik utworzy nowy katalog wynikowy w `data/outputs/` według wzorca:

```text
data/outputs/<YYYY-MM-DD_HH-MM-SS>_wroclaw_morning_peak/
```

Dokładna ścieżka katalogu zostanie wypisana na końcu logu konsolowego w linii `Exported outputs to: ...`.

### 4. Wygenerowanie podglądu i wizualizacji wyników

Przekaż ścieżkę wygenerowanego katalogu do skryptu `visualize_results.py`:

```bash
python scripts/analysis/visualize_results.py data/outputs/<YYYY-MM-DD_HH-MM-SS>_wroclaw_morning_peak
```

Skrypt automatycznie dopasuje plik sieci (`data/processed/wroclaw_simulation_network.json`) i zapisze komplet wizualizacji w podkatalogu `analysis/` wewnątrz folderu uruchomienia:

- `analysis/route_elongation_over_time.png` — procentowe wydłużenie czasu podróży względem czasu teoretycznego w kolejnych oknach czasowych oraz liczba aktywnych pojazdów w sieci.
- `analysis/edge_occupancy_heatmap.png` — heatmapa obciążenia dróg (łącznie `Part A + Part B`) w funkcji czasu.
- `analysis/network_congestion_map.gif` — animowana mapa natężenia i zatorów w sieci drogowej w trakcie trwania symulacji.

---

## Przegląd Wszystkich Komend i Opcji

Poniżej znajduje się pełna referencja poleceń oraz parametrów CLI dostępnych dla silnika C++ oraz skryptów w `scripts/`.

### 1. Silnik symulacyjny C++ (`meso_sim`)

#### Budowanie i kompilacja

```bash
# Budowanie standardowe (Release)
cmake -B build -S . -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release

# Budowanie z testami jednostkowymi i integracyjnymi
cmake -B build -S . -DBUILD_TESTS=ON
cmake --build build
```

#### Uruchamianie symulacji

```bash
./build/meso_sim <config_file.yaml|json>
```

Argumentem pozycyjnym jest ścieżka do pliku konfiguracyjnego YAML lub JSON (szczegółowy schemat opisuje [data_contract.md](docs/api/data_contract.md), a szablon znajduje się w [default_config.yaml](experiments/base_scenarios/default_config.yaml)).

Przykładowe uruchomienia gotowych scenariuszy:

```bash
# Scenariusz miejski (Wrocław - szczyt poranny)
./build/meso_sim experiments/wroclaw_morning_peak/config.yaml

# Scenariusze bazowe / weryfikacyjne
./build/meso_sim experiments/base_scenarios/01_straight_road/config.yaml
./build/meso_sim experiments/base_scenarios/02_four_way_intersection/config.yaml
./build/meso_sim experiments/base_scenarios/03_three_t_junctions/config.yaml
```

---

### 2. Pobieranie i filtrowanie danych OSM (`download_osm.py`)

Skrypt pobiera regionalny wyciąg OSM z Geofabrik (`dolnoslaskie-latest.osm.pbf`), wycina obszar Wrocławia za pomocą `osmium extract` i filtruje drogi oraz sygnalizację świetlną (`n/highway=traffic_signals`) do zadanego poziomu hierarchii.

```bash
python scripts/data_prep/download_osm.py [OPCJE]
```

Dostępne opcje:

- `--cutoff`, `-c` `{motorway,trunk,primary,secondary,tertiary,residential,service}` — poziom odcięcia hierarchii drogowej (domyślnie: `residential`); uwzględnia wskazany poziom oraz wszystkie klasy wyższe.
- `--output-name <NAZWA>` — własna nazwa pliku wyjściowego w `data/raw/` (domyślnie `wroclaw_roads.osm.pbf` dla `residential` lub `wroclaw_roads_<cutoff>.osm.pbf` dla pozostałych poziomów).
- `--list-cutoffs` — wyświetla opis wszystkich poziomów odcięcia wraz z mapowaniem tagów OSM i kończy działanie.

Dostępne poziomy odcięcia:

- `motorway` — autostrady i obwodnice szybkiego ruchu (AOW / A8 / A4)
- `trunk` — drogi ekspresowe i główne trasy tranzytowe (+ `motorway`)
- `primary` — główne arterie miejskie i drogi wylotowe
- `secondary` — drogi zbiorcze i powiatowe
- `tertiary` — drogi lokalne kluczowe
- `residential` — pełna sieć drogowa z ulicami osiedlowymi (domyślny)
- `service` — drogi wewnętrzne, parkingi i dojazdy

Przykłady:

```bash
python scripts/data_prep/download_osm.py --list-cutoffs
python scripts/data_prep/download_osm.py --cutoff primary
python scripts/data_prep/download_osm.py --cutoff tertiary --output-name wroclaw_skeleton.osm.pbf
```

---

### 3. Podgląd surowej sieci OSM (`check_map.py`)

Wizualizuje wyekstrahowaną sieć drogową z pliku `.osm.pbf` z podziałem kolorystycznym według klas dróg oraz opcjonalnym filtrowaniem w locie.

```bash
python scripts/data_prep/check_map.py [OPCJE]
```

Dostępne opcje:

- `--input`, `-i <ŚCIEŻKA>` — ścieżka do pliku `.osm.pbf` (domyślnie `data/raw/wroclaw_roads.osm.pbf`, z fallbackiem do `data/raw/wroclaw.osm.pbf`).
- `--output`, `-o <ŚCIEŻKA>` — ścieżka docelowego pliku PNG (domyślnie `data/outputs/wroclaw_network_preview.png` lub `data/outputs/wroclaw_network_<cutoff>.png`).
- `--cutoff`, `-c <POZIOM>` — filtrowanie sieci w locie do wybranego poziomu hierarchii.
- `--show`, `-s` — otwarcie interaktywnego okna GUI Matplotlib (wymaga środowiska graficznego `DISPLAY`).
- `--list-cutoffs` — wyświetla listę dostępnych poziomów odcięcia i kończy działanie.

Przykłady:

```bash
python scripts/data_prep/check_map.py
python scripts/data_prep/check_map.py --cutoff primary
python scripts/data_prep/check_map.py --cutoff secondary --show
```

---

### 4. Kontrakcja topologiczna sieci (`contract_network.py`)

Agreguje kwartały ulic niższej klasy do pojedynczych wierzchołków (`centroids`) połączonych łącznikami (`connectors`) z punktami wlotowymi na szkielecie drogowym (`internal_gateways`). Algorytm uwzględnia m.in. podział kwartałów wzdłuż rzek i barier wodnych, zachowanie największej spójnej składowej (LCC), wykrywanie korytarzy wjazdowych na obrzeżach (`external_entries`) oraz propagację sygnalizacji świetlnej z ulic dojazdowych.

```bash
python scripts/data_prep/contract_network.py [OPCJE]
```

Dostępne opcje:

- `--input`, `-i <ŚCIEŻKA>` — wejściowy plik `.osm.pbf` (domyślnie `data/raw/wroclaw_roads.osm.pbf` lub `wroclaw.osm.pbf`).
- `--skeleton-level`, `-s <POZIOM>` — poziom szkieletu drogowego zachowywanego wprost (domyślnie: `tertiary`).
- `--minor-level`, `-m <POZIOM>` — maksymalny poziom ulic lokalnych zwijanych do centroidów (domyślnie: `residential`).
- `--output`, `-o <ŚCIEŻKA>` — ścieżka wyjściowa JSON (domyślnie: `data/processed/wroclaw_contracted_<skeleton>_<minor>.json`).
- `--cluster-radius <METRY>` — promień klasteryzacji sąsiednich bramek na wlotach do kwartału w metrach (domyślnie: `45.0`).
- `--entry-cluster-radius <METRY>` — promień grupowania dwujezdniowych korytarzy wjazdowych z zewnątrz w metrach (domyślnie: `180.0`).
- `--max-entry-border-dist <METRY>` — maksymalna odległość od krawędzi BBoxa dla punktów `external_entries` w metrach; odfiltrowuje ślepe zaułki wewnątrz miasta (domyślnie: `1500.0`).
- `--keep-all-components` — wyłącza filtrowanie do największej spójnej składowej (LCC) i zachowuje wszystkie odizolowane wyspy grafu.
- `--plot-preview`, `-p` — generuje dwa podglądy PNG w `data/outputs/`: czysty (`*_preview.png`) oraz z etykietami centroidów i wjazdów `C1..Cn`, `E1..En` (`*_labeled.png`).

Przykład:

```bash
python scripts/data_prep/contract_network.py --skeleton-level tertiary --minor-level residential --plot-preview
```

---

### 5. Budowa grafu symulacyjnego dla C++ (`build_simulation_graph.py`)

Przekształca skontrahowaną sieć w skierowany graf symulacyjny z klasteryzacją mikrowęzłów skrzyżowań (z separacją warstw `layer` dla wiaduktów/tuneli), podziałem krawędzi na odcinek przelotowy `Part A` i wlot/kieszeń skrętową `Part B`, detekcją sygnalizacji świetlnej, scalaniem równoległych łącznic oraz topologią kątową (`topology_clockwise`).

```bash
python scripts/data_prep/build_simulation_graph.py [OPCJE]
```

Dostępne opcje:

- `--input`, `-i <ŚCIEŻKA>` — wejściowy plik JSON po kontrakcji (domyślnie: `data/processed/wroclaw_contracted_tertiary_residential.json`).
- `--output`, `-o <ŚCIEŻKA>` — wynikowy plik grafu symulacyjnego JSON dla C++ (domyślnie: `data/processed/wroclaw_simulation_network.json`).
- `--preview`, `-p <ŚCIEŻKA>` — ścieżka wyjściowego podglądu PNG (domyślnie: `data/outputs/wroclaw_simulation_network_preview.png`).
- `--cluster-radius <METRY>` — promień klasteryzacji węzłów skrzyżowania w metrach (domyślnie: `35.0`).
- `--pocket-length <METRY>` — domyślna długość odcinka wlotowego `Part B` w metrach (domyślnie: `50.0`).
- `--signal-snap-radius <METRY>` — promień przypisania sygnalizatorów OSM wzdłuż krawędzi dojazdowych do skrzyżowania w metrach (domyślnie: `45.0`).
- `--plot-preview` — generuje podgląd całej sieci oraz automatyczne zbliżenie na centrum miasta (`*_center.png`), o ile nie podano `--preview-bbox`.
- `--preview-dpi <DPI>` — rozdzielczość DPI generowanych plików PNG (domyślnie: `400`).
- `--preview-bbox <MIN_LON,MIN_LAT,MAX_LON,MAX_LAT>` — własny wycinek geograficzny dla podglądu (np. `16.995,51.088,17.095,51.132`).
- `--preview-svg` — dodatkowy eksport wektorowego podglądu w formacie `.svg`.
- `--plot-only` — pomija budowanie grafu i renderuje podgląd bezpośrednio z istniejącego pliku `--output`.

Przykłady:

```bash
python scripts/data_prep/build_simulation_graph.py --plot-preview
python scripts/data_prep/build_simulation_graph.py --plot-only --preview-bbox 16.995,51.088,17.095,51.132 --preview-svg
```

---

### 6. Generowanie szablonu popytu (`generate_demand_template.py`)

Tworzy edytowalny plik popytu (JSON lub YAML) zawierający listę wszystkich źródeł zewnętrznych (`external_entries`) i kwartałów wewnętrznych (`internal_centroids`) wraz z opisem geograficznym, sektorem miasta i polami natężenia generacji, absorpcji oraz wag atrakcyjności celu.

```bash
python scripts/data_prep/generate_demand_template.py [OPCJE]
```

Dostępne opcje:

- `--input`, `-i <ŚCIEŻKA>` — wejściowy JSON sieci (domyślnie `data/processed/wroclaw_simulation_network.json`, jeśli istnieje; w przeciwnym razie `data/processed/wroclaw_contracted_tertiary_residential.json`).
- `--output`, `-o <ŚCIEŻKA>` — ścieżka pliku wynikowego (domyślnie `data/processed/traffic_generation_template.[json|yaml]`).
- `--format`, `-f` `{json,yaml}` — format pliku wyjściowego (domyślnie: `json`).
- `--preset-heuristic` — wstępnie wypełnia natężenia na podstawie klasy drogi i długości ulic lokalnych w kwartale.
- `--preset-morning-peak` — wstępnie wypełnia wartości dla scenariusza porannego szczytu (silne przyciąganie centrum, generacja z osiedli peryferyjnych, niskie wagi wyjazdu na zewnątrz).
- `--absorption-ratio <WSPÓŁCZYNNIK>` — współczynnik proporcji absorpcji względem generacji używany z `--preset-heuristic` (domyślnie: `1.0`).

Przykłady:

```bash
python scripts/data_prep/generate_demand_template.py
python scripts/data_prep/generate_demand_template.py --format yaml --preset-heuristic
python scripts/data_prep/generate_demand_template.py --format yaml --preset-morning-peak --output experiments/wroclaw_morning_peak/demand.yaml
```

---

### 7. Analiza i wizualizacja wyników (`visualize_results.py`)

Analizuje pliki wynikowe pojedynczego uruchomienia symulacji (`vehicle_events.csv`, `edge_snapshots.csv` lub `edge_metrics.csv`) i generuje wykres wydłużenia czasu podróży, heatmapę obciążenia dróg (A+B) oraz animowaną mapę zatorów.

```bash
python scripts/analysis/visualize_results.py <run_dir> [OPCJE]
```

Argumenty i opcje:

- `run_dir` — ścieżka do katalogu wynikowego symulacji (np. `data/outputs/2026-12-16_17-58-59_wroclaw_morning_peak`).
- `--network <ŚCIEŻKA>` — ścieżka do pliku JSON sieci (wykrywana automatycznie przez dopasowanie ID krawędzi, jeśli zostanie pominięta).
- `--out-dir <ŚCIEŻKA>` — katalog zapisu wykresów i animacji (domyślnie: `<run_dir>/analysis`).
- `--bucket-sec <SEKUNDY>` — rozmiar okna agregacji czasowej w sekundach dla wykresu i heatmapy (domyślnie: `60.0`).
- `--heatmap-metric` `{occ_pct,occ_ab}` — metryka dla heatmapy i mapy animowanej: `occ_pct` (procent pojemności A+B, domyślna) lub `occ_ab` (bezwzględna liczba pojazdów na drodze A+B).
- `--top-edges <N>` — liczba najbardziej obciążonych dróg wyświetlanych na heatmapie (domyślnie: `35`).
- `--include-connectors` — uwzględnia wirtualne łączniki centroidowe w rankingu heatmapy.
- `--fps <N>` — liczba klatek na sekundę dla animacji mapy (domyślnie: `6`).
- `--max-frames <N>` — maksymalna liczba klatek próbkowanych do animacji (domyślnie: `120`).
- `--anim-format` `{gif,mp4}` — format pliku animacji (domyślnie: `gif`; wybór `mp4` wymaga `ffmpeg`, inaczej zapisywany jest `.gif`).

Przykłady:

```bash
python scripts/analysis/visualize_results.py data/outputs/baseline_run
python scripts/analysis/visualize_results.py data/outputs/2026-12-16_17-58-59_wroclaw_morning_peak --top-edges 50 --fps 10
python scripts/analysis/visualize_results.py data/outputs/base_02_four_way_intersection --network experiments/base_scenarios/02_four_way_intersection/network.json --anim-format mp4
```

---

### 8. Testy automatyczne

#### Python (`pytest`)

Wymaga instalacji zależności deweloperskich (`pip install -e ".[dev]"`):

```bash
pytest
```

#### C++ (`CTest` / `GoogleTest`)

```bash
cmake -B build -S . -DBUILD_TESTS=ON
cmake --build build
ctest --test-dir build --output-on-failure
```
