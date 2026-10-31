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

### 3. Uruchamianie testów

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
