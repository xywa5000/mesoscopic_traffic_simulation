# Specyfikacja modelu mezoskopowego

Dokument opisuje formalny model ruchu drogowego stanowiący podstawę implementacji silnika symulacyjnego w C++20. Model opiera się na dyskretnym kroku czasowym $\Delta t$ oraz podejściu **kolejki przestrzennej (*spatial queue*) z dwusegmentową strukturą krawędzi (`Part A` + `Part B`)**.

---

## 1. Reprezentacja sieci drogowej

Sieć jest grafem skierowanym $G = (V, E)$.

### 1.1. Typy węzłów ($V$)

| Typ węzła (`type`) | Rola w symulacji | Reguła tranzytu |
| --- | --- | --- |
| `centroid` | Źródło i cel podróży (kwartał osiedlowy) | **Zakaz tranzytu** — może być wyłącznie początkiem (`source`) lub końcem (`target`) trasy pojazdu |
| `external_entry` | Wlot/wylot zewnętrzny na granicy obszaru | Docelowo punkt brzegowy (źródło i cel podróży); patrz `TODO` dot. separacji od skrzyżowań |
| `signalized_intersection` | Skrzyżowanie z sygnalizacją świetlną | Przejazd sterowany fazami sygnalizacji wyznaczonymi przed startem symulacji |
| `priority_intersection` | Skrzyżowanie bez sygnalizacji | Przejazd według hierarchii klas dróg i krótkiej historii ostatnich $N$ przejazdów |
| `merge_diverge` | Węzeł włączania/rozłączania (autostrady, S8) | Przepływ bez blokowania priorytetem — ograniczony wyłącznie akumulatorem i wolnym miejscem |

### 1.2. Struktura krawędzi ($E$)

Każda krawędź skierowana $e = (u, v)$ dzieli się na dwa kolejne segmenty połączone wirtualnym przejściem wewnętrznym:

1. **`Part A` (odcinek przelotowy / dojazdowy):**
   * Długość $L_A \ge 0\text{ m}$, liczba pasów $n_A \ge 1$, prędkość swobodna $v_{\text{free}}$ (ze `speed_limit_kmh`).
   * Każdy pas posiada własną kolejkę FIFO.
   * Pasy w `Part A` **nie mają przypisanych kierunków skrętu** (są równoważne).
2. **`Part B` (wlot / kieszeń skrętna przed węzłem $v$):**
   * Długość $L_B > 0\text{ m}$, liczba pasów $n_B \ge 1$, prędkość $v_{\text{free}}$.
   * Każdy pas posiada własną kolejkę FIFO oraz zbiór dozwolonych relacji skrętnych (`left`, `through`, `right`, `u_turn`) wyliczonych jednoznacznie podczas wczytywania grafu.

### 1.3. Pojemność przestrzenna kolejek

Dla przyjętej efektywnej długości pojazdu $l_{\text{veh}}$ (parametr konfiguracyjny, np. $7.0\text{ m}$), pojemność pojedynczego pasa segmentu $S \in \{\text{Part A}, \text{Part B}\}$ wynosi:

$$
C_{\text{lane}}(S) = \max\left(1,\ \left\lfloor \frac{L_S}{l_{\text{veh}}} \right\rfloor\right)
$$

* Warunek $\max(1, \dots)$ gwarantuje, że na krótkich krawędziach oraz łącznikach nigdy nie powstanie segment o zerowej pojemności powodujący trwałą blokadę sieci.

---

## 2. Reprezentacja pojazdu i wyznaczanie trasy

### 2.1. Stan pojazdu

Pojazd jest lekką instancją zawierającą wyłącznie dane identyfikacyjne, trasę i znaczniki czasu:
* `id`: unikalny identyfikator pojazdu,
* `source`: identyfikator węzła źródłowego (`centroid` lub `external_entry`),
* `target`: identyfikator węzła docelowego (`centroid` lub `external_entry`),
* `path`: uporządkowana lista krawędzi $(e_0, e_1, \dots, e_{k-1})$ z `source` do `target`,
* `route_index`: wskaźnik/indeks bieżącej krawędzi w `path`,
* `t_spawn`: czas wygenerowania pojazdu,
* `t_theoretical`: teoretyczny najkrótszy czas przejazdu po `path` w pustej sieci (bez kolejek i wyłącznie na zielonym świetle),
* `t_enter_segment` ($t_0$) lub `t_ready`: czas wejścia na bieżący segment (lub wyliczony najwcześniejszy czas opuszczenia segmentu).

### 2.2. Popyt przestrzenny i czasowy (generacja pojazdów)

Liczba pojazdów generowanych w źródle $i$ (`centroid` lub `external_entry`) w czasie $t$ oraz sposób wyboru celu $j$ rozdzielono na dwa niezależne modele:

#### A. Profil czasowy generacji $Q(i, t)$
Każde źródło $i$ ma zdefiniowane bazowe natężenie $Q_{\text{base}}(i)$ (w $\text{poj./h}$). W trakcie symulacji natężenie chwilowe skalowane jest przez przedziałowy mnożnik czasowy $m(t) \ge 0$:

$$
Q(i, t) = Q_{\text{base}}(i) \cdot m(t)
$$

Horyzont czasu $[0, T_{\text{end}}]$ dzieli się na rozłączne przedziały $[t_{\text{start}}, t_{\text{end}})$, z których każdy przyjmuje jeden z typów funkcji:
* **`constant`:** stała wartość $m(t) = c$.
* **`linear`:** liniowy wzrost lub spadek od $m_{\text{from}}$ do $m_{\text{to}}$.
* **`sinusoidal`:** oscylacje wokół wartości bazowej: $m(t) = \max\big(0,\ b + a \cdot \sin(\frac{2\pi(t - t_{\text{start}})}{P} + \phi)\big)$.
* **`gaussian_peak`:** pojedyncza górka szczytowa (wzrost i spadek wokół $t_{\text{peak}}$): $m(t) = b + \Delta p \cdot \exp\big(-\frac{(t - t_{\text{peak}})^2}{2\sigma^2}\big)$.
* **`points`:** odcinkowo-liniowa interpolacja zadanych punktów $(t_k, m_k)$.

Możliwe jest zdefiniowanie wspólnego profilu domyślnego oraz opcjonalnych profili odrębnych dla wlotów zewnętrznych (`external_entries`) i osiedli wewnętrznych (`internal_centroids`). W kroku $\Delta t$ oczekiwana liczba pojazdów w źródle $i$ wynosi $\lambda_i(t) = \frac{Q(i, t)}{3600} \cdot \Delta t$ i jest realizowana:
* w trybie **`poisson`:** przez losowanie $N_{\text{new}} \sim \text{Poisson}(\lambda_i(t))$ (z użyciem kontrolowanego `seed`),
* w trybie **`deterministic`:** przez akumulator źródłowy $A_i^{\text{src}} \leftarrow A_i^{\text{src}} + \lambda_i(t)$ (nowy pojazd przy każdym przekroczeniu $1.0$).

#### B. Wybór celu podróży $P(j \mid i)$
Dla każdego źródła $i$ zbiór dopuszczalnych celów $J_i$ obejmuje wyłącznie osiągalne węzły typu `centroid` lub `external_entry` spełniające $j \ne i$ oraz posiadające co najmniej jedną krawędź wejściową (`in_degree > 0`). Rozkład prawdopodobieństwa wyboru celu wyznaczany jest przed startem symulacji w jednym z trybów:
1. **`gravity` (domyślny model grawitacyjny):**
   $$P(j \mid i) \propto \frac{W_j^{\alpha}}{\left(\max(d_{\min},\ d_{ij})\right)^{\beta}} \cdot \text{factor}(i, j)$$
   gdzie $W_j$ to waga atrakcyjności celu (np. wynikająca z wielkości kwartału, klasy drogi wlotowej oraz bliskości centrum), $d_{ij}$ to odległość między $i$ a $j$, $d_{\min}$ to minimalny dystans tłumiący mikro-podróże między sąsiednimi kwartałami, a $\text{factor}(i, j)$ uwzględnia mnożniki kategorii (np. udział tranzytu `external -> external` oraz kierunkowe przyciąganie do centrum w godzinach szczytu).
2. **`weighted`:** losowanie proporcjonalne wyłącznie do wag atrakcyjności $W_j$ ($\beta = 0$).
3. **`uniform_reachable`:** rozkład jednostajny po wszystkich osiągalnych celach $j \in J_i$.
4. **`explicit_matrix`:** jawnie zadana macierz lub nadpisania `od_overrides` (konkretne pary `source -> target` z zadanym udziałem lub natężeniem mają pierwszeństwo przed regułą grawitacyjną).

### 2.3. Cykl życia pojazdu

1. **Generacja:** Pojazd powstaje w węźle `source` zgodnie z profilem $Q(i, t)$. W momencie generacji losowany jest `target` z rozkładu $P(j \mid i)$ oraz obliczana jest trasa `path` z wykorzystaniem wybranego w konfiguracji algorytmu routingu (parametr: np. `dijkstra`, `astar`, docelowo również warianty ważone aktualnym stanem sieci).
2. **Ograniczenie trasowania:** Algorytm wyznaczania `path` **nie może przechodzić przez pośrednie węzły typu `centroid`** (węzeł `centroid` może występować wyłącznie jako pierwszy wierzchołek `source` lub ostatni `target`).
3. **Wejście do sieci:** Pojazd jest umieszczany na pierwszej krawędzi $e_0$ z `path` (z zadanym buforem wejściowym, jeśli początkowy segment jest zajęty).
4. **Zakończenie podróży:** Pojazd uznaje się za obsłużony i usuwa z symulacji z chwilą, gdy ostatnią krawędzią $e_{k-1}$ ze swojego `path` wjedzie do węzła docelowego `target`. Wtedy rejestrowany jest rzeczywisty czas podróży:

$$
T_{\text{real}} = t_{\text{current}} - t_{\text{spawn}}
$$

---

## 3. Dynamika czasu dyskretnego i akumulator przepustowości

Symulacja postępuje ze stałym krokiem czasowym $\Delta t$ (np. $0.1\text{ s}$, $0.5\text{ s}$, $1.0\text{ s}$, $2.0\text{ s}$).

### 3.1. Czas przejazdu segmentu (`t_ready`)

Gdy pojazd wchodzi do kolejki pasa (w `Part A` lub `Part B`) w chwili $t_0$, jego najwcześniejszy czas gotowości do opuszczenia segmentu wynosi:

$$
t_{\text{ready}} = t_0 + \frac{L_S}{v_{\text{free}}}
$$

* Ponieważ wszystkie pojazdy na danym segmencie poruszają się z tą samą prędkością $v_{\text{free}}$, porządek FIFO w kolejce jest naturalnie zachowany: jeśli pierwszy pojazd w kolejce ma $t_{\text{ready}} > t_{\text{current}}$, żaden kolejny pojazd na tym pasie również nie dojechał jeszcze do końca.

### 3.2. Akumulator przepustowości pasa

Aby model działał spójnie dla dowolnego kroku $\Delta t$ (zarówno $0.1\text{ s}$, jak i $2.0\text{ s}$), każdy pas segmentu utrzymuje akumulator przepustowości $A \in [0, A_{\max}]$ zasilany tempem $q_{\text{sat}}$ (przepustowość nasycenia pasa, wyrażona w $\text{poj./s}$, np. $1800\text{ poj./h} = 0.5\text{ poj./s}$):

1. **Na świetle czerwonym (lub zablokowanej relacji):**
   $$A \leftarrow 0$$
2. **Na świetle zielonym / przejściu dozwolonym:**
   $$A \leftarrow \min(A_{\max},\ A + q_{\text{sat}} \cdot \Delta t)$$
   * Limit górny $A_{\max}$ (domyślnie $A_{\max} = \max(1.0,\ q_{\text{sat}} \cdot \Delta t)$) zapobiega kumulowaniu kredytu przejazdów na pustym pasie.
3. **Zużycie akumulatora przy przejeździe:**
   * Przejazd 1 pojazdu jest możliwy, gdy $A \ge 1.0$, pojazd na czele kolejki spełnia $t_{\text{ready}} \le t_{\text{current}}$ oraz w segmencie docelowym jest wolne miejsce.
   * Po przełożeniu pojazdu: $A \leftarrow A - 1.0$.
   * Jeśli w jednym kroku $\Delta t$ wartość $A \ge 1.0$ utrzymuje się (np. dla dużego $\Delta t = 2.0\text{ s}$ i wysokiej przepustowości), pętla może przełożyć kolejny gotowy pojazd aż do wyczerpania $A < 1.0$ lub braku gotowych pojazdów/miejsca.

---

## 4. Mechanika przejść w węzłach

### 4.1. Przejście wewnętrzne `Part A` $\to$ `Part B` (w obrębie krawędzi)

W każdym kroku $\Delta t$ dla krawędzi $e$:
1. Węzeł łączący `Part A` z `Part B` przegląda pasy `Part A`, których akumulator $A \ge 1.0$ oraz czołowy pojazd ma $t_{\text{ready}} \le t_{\text{current}}$.
2. Z zapisanego `path[route_index + 1]` odczytywana jest kolejna krawędź $e_{\text{next}}$ i przypisane jej dozwolone pasy w `Part B`.
3. Spośród dozwolonych pasów w `Part B`, które mają wolne miejsce (`size < C_lane`), wybierany jest **najmniej obciążony pas** (najmniejsza liczba pojazdów w kolejce, a przy remisie najniższe wypełnienie względne).
4. Jeśli znaleziono pas z wolnym miejscem:
   * pojazd jest zdejmowany z pasa `Part A` (można zdjąć z dowolnego pasa `Part A`),
   * wstawiany na koniec wybranego pasa `Part B` z nowym czasem wejścia $t_0 = t_{\text{current}}$,
   * akumulator danego pasa `Part A` zmniejsza się o $1.0$.
5. **Wąskie gardło z `Part A`:** Ponieważ każdy pas `Part A` ma własny akumulator, łączny wypływ z `Part A` do `Part B` nigdy nie przekroczy przepustowości wynikającej z liczby pasów w `Part A` (np. zwężenie lub rozszerzenie z 2 pasów `Part A` w 4 pasy `Part B` nie generuje sztucznego przyrostu przepustowości powyżej limitu 2 pasów dolotowych).

### 4.2. Przejście przez skrzyżowanie `Part B` $\to$ `Part A` (węzeł $v$)

W kroku $\Delta t$ węzeł $v$ obsługuje pasy wlotowe `Part B` zgodnie ze swoim typem:

#### A. `signalized_intersection` (sygnalizacja świetlna)
* Przed startem symulacji dla każdego skrzyżowania z sygnalizacją budowana jest **macierz kolizji relacji skrętnych** (na bazie kolejności kątowej `topology_clockwise` i geometrii wlotów/wylotów).
* Na podstawie kolorowania grafu konfliktów wyznaczany jest zbiór bezkolizyjnych faz oraz stały program sygnalizacji (długość cyklu, podział zielonego, czas międzyzielony).
* W kroku symulacji:
  * dla relacji z zielonym światłem akumulator ładuje się i obsługuje czołowe pojazdy z `Part B`, jeśli następny odcinek `Part A` (z `path[route_index + 1]`) ma wolne miejsce,
  * dla relacji z czerwonym światłem akumulator jest zerowany ($A = 0$).
* Po wjeździe pojazdu na kolejny odcinek `Part A`:
  * inkrementowany jest `route_index`,
  * pojazd trafia do **najmniej obciążonego pasa** w docelowym `Part A` (z $t_0 = t_{\text{current}}$).

#### B. `priority_intersection` (bez sygnalizacji)
* Brak faz świetlnych; wszystkie pasy wlotowe utrzymują własny akumulator (bez zerowania czerwonym światłem).
* Gdy kilka kolidujących relacji walczy o przejazd przez węzeł lub o ostatnie wolne miejsca na tym samym wylocie `Part A`:
  * o pierwszeństwie decyduje **hierarchia klasy drogi (`highway`)** (droga wyższej klasy ma wyższy udział priorytetowy, np. docelowo 75% do 25% — parametr konfigurowalny),
  * węzeł utrzymuje **krótką historię ostatnich $N$ przejazdów**, aby na bieżąco balansować udział między relacją główną a podporządkowaną i zapobiegać zagłodzeniu wlotów podporządkowanych.

#### C. `merge_diverge` (węzły włączania/rozłączania)
* Przejazd zależy wyłącznie od gotowości pojazdu ($t_{\text{ready}} \le t_{\text{current}}$), akumulatora przepustowości pasa (odpowiedniego dla prędkości/klasy segmentu) oraz wolnego miejsca w docelowym `Part A`.
* Brak blokowania relacji przez reguły priorytetu w celu odwzorowania płynnego włączania do ruchu na drogach szybkiego ruchu.

---

## 5. Metryki i funkcja celu

Na potrzeby ewaluacji i przyszłego modułu optymalizacji podstawową miarą jakości pracy sieci jest **minimalizacja średniego czasu przejazdu pojazdów**:

$$
J = \frac{1}{|V_{\text{done}}|} \sum_{p \in V_{\text{done}}} \left(t_{\text{arrival}}(p) - t_{\text{spawn}}(p)\right)
$$

oraz opcjonalnie średnie opóźnienie względem teoretycznego czasu swobodnego:

$$
\Delta T(p) = \left(t_{\text{arrival}}(p) - t_{\text{spawn}}(p)\right) - T_{\text{theoretical}}(p)
$$
