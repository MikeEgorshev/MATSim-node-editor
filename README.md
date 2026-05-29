# MATSim Node Editor

A lightweight, local web tool for inspecting and editing **junction geometry and
per‑lane turn movements** of a MATSim network — built for the Rayimbek BRT
corridor (Almaty), but usable with any `network_v2` scenario that follows the
same variant layout.

You pick an intersection, edit its lanes / capacity and assign — **per lane** —
which exits each lane serves. The tool redraws an engineering schema and a
lane‑to‑lane turn trace from your live (unsaved) edits, and on save writes the
network back plus a MATSim `lanesDefinitions_v2.0` file and the matching config
flags.

---

## English

### What it does
- **Edit links**: lanes (`permlanes`) and capacity per link.
- **Turn restrictions**: per‑lane turn assignment — for each approach lane, tick
  which exits it leads to. Stored as MATSim lanes (`lanesDefinitions_v2.0`).
- **Two views**:
  - **Schema** — top‑down engineering drawing: asphalt, lane markings, BRT
    strips, road‑paint turn arrows, a per‑lane id label on every lane, and a
    side table of all node connections.
  - **Trace** — lane‑to‑lane Bézier threads through the junction (left = green,
    straight = blue, right = orange) with a side summary of every lane's
    destinations. Lane order is preserved (centreline→centreline, curb→curb).
- **Save** writes:
  - `network_with_pt.xml` (edited, with a timestamped `.bak-*`),
  - `lanes.xml` (`lanesDefinitions_v2.0`, validated against MATSim's
    `LanesConsistencyChecker`),
  - patches `config.xml` (`network.laneDefinitionsFile`, `qsim.useLanes=true`).

### Requirements
- Python 3.9+
- `matplotlib` (pulls in `numpy`)
- No web framework — the backend is the standard‑library `http.server`.

### Run
The network/config data lives in the **modelling repo**, not here. Point
`--scenarios` at the folder that holds the per‑variant sub‑folders
(`rayimbek_visum_median`, `rayimbek_visum_curbside`, `rayimbek_visum`):

```bash
python server.py --scenarios /path/to/MATSim_BRT_Raimbek/scenarios --variant median
# then open http://127.0.0.1:8000
```

### Files
| File | Role |
|---|---|
| `matsim_net.py` | Read/edit/write `network_v2` XML (byte‑identical round‑trip). |
| `matsim_lanes.py` | Build/read `lanesDefinitions_v2.0` from per‑lane exit assignments. |
| `plot_node_schema.py` | Engineering schema renderer (also a standalone CLI). |
| `plot_node_trace.py` | Lane‑to‑lane turn trace renderer. |
| `server.py` | Local backend + routes. |
| `index.html` | Single‑page UI. |
| `node_street_names.json` | Corridor node → street names (labels). |

### Caveats
- **`lanes` vs `disallowedNextLinks`**: with `useLanes=true`, a link that has a
  `lanesToLinkAssignment` has its permitted turns defined by the lanes' `toLink`s
  (this supersedes `disallowedNextLinks` for that link).
- Generated `lanes.xml` passes MATSim's consistency checker, but full QSim
  behaviour with lanes has not been validated by a simulation run — do a short
  run before relying on results.
- The destination lane within an exit link is chosen by a position‑preserving
  heuristic (you assign lane → exit link, not lane → exact exit lane).

---

## Русский

### Что делает
- **Правка линков**: число полос (`permlanes`) и ёмкость (capacity) по линку.
- **Повороты по полосам**: для каждой полосы захода отмечаешь, на какие выходы
  она ведёт. Сохраняется как MATSim‑полосы (`lanesDefinitions_v2.0`).
- **Два вида**:
  - **Схема** — инженерный план сверху: асфальт, разметка, BRT‑полосы, стрелки
    разрешённых направлений, подпись id на каждой полосе и боковая таблица всех
    подключений узла.
  - **Трассировка** — Безье‑нити «полоса → полоса» сквозь узел (левый — зелёный,
    прямо — синий, правый — оранжевый) и боковая сводка назначений каждой полосы.
    Соответствие полос сохраняется (осевая→осевая, бордюр→бордюр).
- **Сохранение** пишет:
  - `network_with_pt.xml` (с отметкой времени `.bak-*`),
  - `lanes.xml` (`lanesDefinitions_v2.0`, проверен через
    `LanesConsistencyChecker` MATSim),
  - патчит `config.xml` (`network.laneDefinitionsFile`, `qsim.useLanes=true`).

### Требования
- Python 3.9+
- `matplotlib` (тянет `numpy`)
- Веб‑фреймворк не нужен — бэкенд на стандартном `http.server`.

### Запуск
Данные сети/конфига лежат в **репозитории модели**, не здесь. Укажи в
`--scenarios` папку с под‑папками вариантов (`rayimbek_visum_median`,
`rayimbek_visum_curbside`, `rayimbek_visum`):

```bash
python server.py --scenarios /путь/к/MATSim_BRT_Raimbek/scenarios --variant median
# затем открой http://127.0.0.1:8000
```

### Файлы
| Файл | Назначение |
|---|---|
| `matsim_net.py` | Чтение/правка/запись `network_v2` XML (round‑trip байт‑в‑байт). |
| `matsim_lanes.py` | Сборка/чтение `lanesDefinitions_v2.0` из пополосных назначений. |
| `plot_node_schema.py` | Рендер инженерной схемы (также CLI). |
| `plot_node_trace.py` | Рендер трассировки «полоса → полоса». |
| `server.py` | Локальный бэкенд + маршруты. |
| `index.html` | Одностраничный интерфейс. |
| `node_street_names.json` | Узлы коридора → названия улиц (подписи). |

### Оговорки
- **`lanes` против `disallowedNextLinks`**: при `useLanes=true` у линка с
  `lanesToLinkAssignment` разрешённые повороты задаются `toLink`‑ами полос
  (перекрывает `disallowedNextLinks` для этого линка).
- Сгенерированный `lanes.xml` проходит проверку консистентности MATSim, но
  полное поведение QSim с полосами прогоном не проверялось — сделай короткий
  прогон перед опорой на результаты.
- Конечная полоса в пределах выходного линка выбирается эвристикой с сохранением
  позиции (назначаешь полоса → выходной линк, а не полоса → конкретная полоса).
