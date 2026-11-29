# Booster K1 Goalkeeper Sideways Speed Optimization (`GoalkeeperDrill.ros3`)

## Актуальный тест: одинаковый старт каждой попытки

**Выбранный лимит для K1: `maxKeeperInterceptSideSpeed = 2000;` (2,0 м/с).** В трёх полных сериях у 2,0 и 1,6 м/с было по 24 подтверждённых сейва на 36 ударов, ноль падений и ноль легальных выносов на метр. При 2,0 м/с было меньше эпизодов с выходом из площади ворот: 5 против 7. Измеренный пик боковой скорости корпуса при лимите 2,0 — 1,33 м/с. Это выбор по результатам данного упражнения.

`GoalkeeperDrill.ros3` перезагружает сцену между всеми 12 ударами и 3 выносами. Следующий эпизод не наследует положение суставов, инерцию, локализацию или историю действий ONNX. После 2,5 с подготовки вратарь выставляется в исходную позу из сцены; скорости обнуляются до ввода мяча. `KEEPER_START` записывает **прочитанные из физики** номер попытки, координаты в метрах, курс в градусах, три компоненты скорости и вертикальность корпуса. Ручной Reset в ходе попытки начинает новую серию с первого удара.

Для запуска с окном и записи обоих логов **на ноутбуке bulat**:

```bash
cd ~/projects/Starkit/BHumanCodeRelease
stamp=$(date +%Y%m%d-%H%M%S)
BH_SPEED_LOG_PATH="$PWD/gk-manual-$stamp.csv" ./Build/Linux/SimRobot/Develop/SimRobot Config/Scenes/K1/GoalkeeperDrill.ros3 | tee "gk-manual-$stamp.log"
```

Полная серия заканчивается строкой `KEEPER_DRILL_DONE`; должно быть 15 строк `KEEPER_START`, 12 `KEEPER_SHOT` и 3 `KEEPER_CLEAR`. Для сейва у строки удара должны быть `contact=1` и `goal=0`. CSV телеметрии сохраняет общий ход времени серии, несмотря на перезагрузки сцен. Результаты нового подбора на ноутбуке записываются в `GoalkeeperDrill-home-0qRXMM/` в корне проекта: `REPORT.md`, `series.csv`, журналы отдельных скоростей в `episodes/` и независимый `manual-verification.log`.

**Архив ниже:** числа и `1.7 m/s` в разделах 1–4 относятся к прежнему тесту **без возврата вратаря**. Они не входят в новый рейтинг.

## Historical summary (before per-attempt reset)

- **Optimal Commanded Sideways Interception Speed (`maxKeeperInterceptSideSpeed`):** **`1.7 m/s` (`1700 mm/s`)**
- **Algorithm Convergence:** Found in **8 iterations** (saving ~58% vs 19 exhaustive `0.1 m/s` evaluations over `[0.2, 2.0] m/s`) at exact **`0.1 m/s`** resolution using [`optimize_gk_side_speed.py`](optimize_gk_side_speed.py).
- **Physical Speed Ceiling Observed:** Across `1.5–2.0 m/s`, the K1 ONNX policy saturates physically at **`1.28–1.29 m/s`** peak lateral velocity (`~1.26–1.28 m/s` body-frame telemetry max). Below `1.5 m/s`, lateral reach drops (`0.99 m/s` at `0.5 m/s`, `1.14 m/s` at `1.0 m/s`, `1.23 m/s` at `1.3 m/s`).
- **Safety & Rule Compliance at `1.7 m/s`:** **`0` falls** and **`0` goal-area violations** across both the search pass (Iteration 6) and the post-edit verification pass (24 shots + 6 clearances total).

---

## 1. Minimum-Iteration Search Algorithm (`<= 0.1 m/s` Precision)

### Parameterization
The goalkeeper's symmetric left/right lateral interception limit in [`WalkingEngine.h`](../../Src/Modules/MotionControl/WalkingEngine/WalkingEngine.h) and [`WalkingEngine.cpp`](../../Src/Modules/MotionControl/WalkingEngine/WalkingEngine.cpp) was exposed as the runtime configuration parameter `maxKeeperInterceptSideSpeed` (previously hardcoded to `2000.f` mm/s). Changing it requires no C++ recompilation between iterations.

### Search Strategy: Memoized 3-Stage Coarse-to-Fine Grid Search
Over the discrete `0.1 m/s` grid on `[0.2, 2.0] m/s` (`19` points total):

1. **Stage 1 — Global Coarse Bracket (`0.5 m/s` step, 4 iterations):**
   Evaluate `v in {0.5, 1.0, 1.5, 2.0} m/s`.
   Sampling the full domain prevents flat plateaus or simulation noise from trapping the search before testing both low-speed stability and high-speed saturation. Let `v_1 = argmin J(v)`.
2. **Stage 2 — Medium Refinement (`+-0.2 m/s`, 1–2 iterations):**
   Evaluate uncached grid points in `{v_1 - 0.2, v_1 + 0.2}` clamped to `[0.2, 2.0]`. Update `v_2 = argmin J(v)` over all evaluated points.
3. **Stage 3 — Fine Refinement (`+-0.1 m/s`, 1–2 iterations):**
   Evaluate uncached grid points in `{v_2 - 0.1, v_2 + 0.1}` clamped to `[0.2, 2.0]`. Output `v^* = argmin J(v)`.

Total budget is guaranteed **`6–8` simulation runs** with exact **`0.1 m/s`** precision.

### Lexicographic Cost Function `J(v)` (Minimized)
Each `GoalkeeperDrill.ros3` run executes **12 shots** (`KEEPER_SHOT`) and **3 stationary clearance balls** (`KEEPER_CLEAR`) plus body-frame velocity logging via `BH_SPEED_LOG_PATH`:

```text
J(v) = 10000 * falls_total
     + 1000  * outside_total
     + 100   * goals_conceded
     - 10    * shot_contacts
     - 10    * clears_1m
     - 1.0   * mean_peak_lat_mps
     - 0.2   * max_peak_lat_mps
     + 0.05  * max(0, v_cmd - max_peak_lat_mps)
```

Priority order: (1) zero falls, (2) zero goal-area boundary violations, (3) minimize goals conceded / maximize saves, (4) maximize ball contacts and `>= 1 m` clearances, (5) maximize achieved lateral speed while penalizing unachievable command overshoot on flat plateaus.

---

## 2. Optimization Iteration Results (`Config/Scenes/K1/GoalkeeperDrill.ros3`)

| Iter | Stage | Cmd (`m/s` / `mm/s`) | Saves | Goals | Contacts | Clears (`>=1m`) | Falls | Left Box Violations | Mean Peak Lat (`m/s`) | Max Peak Lat (`m/s`) | Telemetry Max / P95 (`m/s`) | Cost `J(v)` |
|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | `stage1_coarse` | `0.5` (`500`) | `3/12` | `9` | `1` | `0/3` | `0` | `0` | `0.67` | `0.99` | `0.950` / `0.631` | `889.136` |
| 2 | `stage1_coarse` | `1.0` (`1000`) | `3/12` | `9` | `3` | `1/3` | `0` | `0` | `0.82` | `1.14` | `1.109` / `0.818` | `858.953` |
| 3 | `stage1_coarse` | `1.5` (`1500`) | `3/12` | `9` | `5` | `1/3` | `0` | `0` | `0.63` | `1.28` | `1.269` / `0.869` | `839.124` |
| 4 | `stage1_coarse` | `2.0` (`2000`) | `3/12` | `9` | `3` | `1/3` | `0` | `0` | `0.86` | `1.29` | `1.273` / `0.853` | `858.921` |
| 5 | `stage2_med_0.2` | `1.3` (`1300`) | `4/12` | `8` | `6` | `0/3` | `0` | `1` | `0.58` | `1.23` | `1.210` / `0.765` | `1739.182` |
| **6** | **`stage2_med_0.2`** | **`1.7` (`1700`)** | **`4/12`** | **`8`** | **`5`** | **`1/3`** | **`0`** | **`0`** | **`0.68`** | **`1.28`** | **`1.279` / `0.752`** | **`739.084`** |
| 7 | `stage3_fine_0.1` | `1.6` (`1600`) | `4/12` | `8` | `4` | `1/3` | `0` | `0` | `0.61` | `1.29` | `1.275` / `0.749` | `749.150` |
| 8 | `stage3_fine_0.1` | `1.8` (`1800`) | `3/12` | `9` | `3` | `1/3` | `0` | `1` | `0.84` | `1.29` | `1.277` / `0.858` | `1858.932` |
| Verify | Post-edit check | `1.7` (`1700`) | `2/12` | `10` | `3` | `1/3` | `0` | `0` | `0.81` | `1.28` | `1.256` / `0.831` | `958.957` |

### Key Observations
1. **Optimal Speed Selection:** `1.7 m/s` (`1700 mm/s`) achieved the lowest cost (`739.084`), improving over the previous `2.0 m/s` baseline (`3/12` -> `4/12` saves, `3` -> `5` contacts, `0` falls, `0` goal-area exits) in Iteration 6, and beat `1.6 m/s` (`5` vs `4` contacts) and `1.8 m/s` (`1` goal-area exit).
2. **Physical Velocity Saturation:** Telemetry shows the K1 ONNX policy saturates around **`1.28–1.29 m/s`** once `maxKeeperInterceptSideSpeed >= 1.5 m/s`, whereas `1.3 m/s` (`1.23 m/s` peak), `1.0 m/s` (`1.14 m/s` peak), and `0.5 m/s` (`0.99 m/s` peak) clip maximum lateral speed.
3. **Simulation Variance Note:** In the independent post-edit verification pass at `1.7 m/s`, the robot again recorded **`0` falls**, **`0` goal-area violations**, **`1/3` clearances**, and **`1.28 m/s`** peak lateral speed, while edge shots `4` and `9` resulted in goals (`2/12` saves, `3` contacts; `9` was touched by the keeper but deflected into the goal). Across both `1.7 m/s` runs (24 shots, 6 clearances), averages are `3/12` saves, `4.0` contacts, `1/3` clears, `0` falls, and `0` goal-area violations.

---

## 3. Per-Shot & Per-Clearance Breakdown (`2.0 m/s` Baseline vs `1.7 m/s` Optimal)

### 12 Incoming Shots (`KEEPER_SHOT`)

| Shot | Speed (`m/s`) | Aim Y (`m`) | Lift (`m/s`) | `2.0 m/s` (Iter 4): Goal / Contact / Lat (`m/s`) | `1.7 m/s` (Iter 6): Goal / Contact / Lat (`m/s`) | `1.7 m/s` (Verify): Goal / Contact / Lat (`m/s`) |
|---:|---:|---:|---:|---|---|---|
| 1 | `2.0` | `+0.90` | `0.0` | Save (`0`) / Yes (`1`) / `1.29` | Save (`0`) / Yes (`1`) / `1.28` | Save (`0`) / Yes (`1`) / `1.28` |
| 2 | `2.0` | `-0.90` | `0.0` | Save (`0`) / Yes (`1`) / `1.04` | Save (`0`) / Yes (`1`) / `1.21` | Save (`0`) / Yes (`1`) / `1.00` |
| 3 | `3.5` | `+0.95` | `0.0` | Goal (`1`) / No (`0`) / `1.15` | Goal (`1`) / No (`0`) / `1.01` | Goal (`1`) / No (`0`) / `1.09` |
| 4 | `3.5` | `-0.95` | `0.0` | Goal (`1`) / No (`0`) / `1.20` | **Save (`0`) / Yes (`1`)** / `0.64` | Goal (`1`) / No (`0`) / `0.97` |
| 5 | `5.0` | `+1.05` | `0.0` | Goal (`1`) / No (`0`) / `1.14` | Goal (`1`) / No (`0`) / `0.05` | Goal (`1`) / No (`0`) / `1.14` |
| 6 | `5.0` | `-1.05` | `0.0` | Goal (`1`) / No (`0`) / `1.02` | Goal (`1`) / **Yes (`1`)** / `0.73` | Goal (`1`) / No (`0`) / `1.04` |
| 7 | `5.0` | `+1.05` | `0.0` | Goal (`1`) / No (`0`) / `1.15` | Goal (`1`) / No (`0`) / `0.98` | Goal (`1`) / No (`0`) / `1.00` |
| 8 | `5.0` | `-1.05` | `0.0` | Goal (`1`) / No (`0`) / `0.02` | Goal (`1`) / No (`0`) / `0.02` | Goal (`1`) / No (`0`) / `0.02` |
| 9 | `3.5` | `+0.80` | `1.2` | Save (`0`) / Yes (`1`) / `1.00` | Save (`0`) / Yes (`1`) / `0.70` | Goal (`1`) / Yes (`1`) / `0.97` |
| 10 | `3.5` | `-0.80` | `1.2` | Goal (`1`) / No (`0`) / `0.01` | Goal (`1`) / No (`0`) / `0.45` | Goal (`1`) / No (`0`) / `0.15` |
| 11 | `5.0` | `0.00` | `0.0` | Goal (`1`) / No (`0`) / `1.11` | Goal (`1`) / No (`0`) / `0.98` | Goal (`1`) / No (`0`) / `0.90` |
| 12 | `5.0` | `0.00` | `0.0` | Goal (`1`) / No (`0`) / `0.15` | Goal (`1`) / No (`0`) / `0.12` | Goal (`1`) / No (`0`) / `0.14` |

*(All 12 shots in `2.0 m/s` Iter 4, `1.7 m/s` Iter 6, and `1.7 m/s` Verify had `left_goal_area = 0` and `fall = 0`.)*

### 3 Stationary Clearances (`KEEPER_CLEAR`)

In `2.0 m/s` (Iter 4), `1.7 m/s` (Iter 6), and `1.7 m/s` (Verify):
- Ball 1 (`-0.28 m` inside goal area): **`contact = 1`, `cleared_1m = 1`, `max_outside_m = 0.0`, `fall = 0`**
- Ball 2 (`+0.35 m` outside goal area): **`contact = 0`, `cleared_1m = 0`, `max_outside_m = 0.0`, `fall = 0`** (correctly stays inside goal area)
- Ball 3 (`+0.65 m` outside goal area): **`contact = 0`, `cleared_1m = 0`, `max_outside_m = 0.0`, `fall = 0`** (correctly stays inside goal area)

---

## 4. Applied Code & Configuration Changes + Test Verification

- [`Src/Modules/MotionControl/WalkingEngine/WalkingEngine.h`](../../Src/Modules/MotionControl/WalkingEngine/WalkingEngine.h): Moved `maxKeeperInterceptSideSpeed` into `LOADS_PARAMETERS` (default `2000.f`).
- [`Src/Modules/MotionControl/WalkingEngine/WalkingEngine.cpp`](../../Src/Modules/MotionControl/WalkingEngine/WalkingEngine.cpp): Updated `translationPolygonKeeperIntercept` to clamp `{1u, 2u, 5u, 6u}` vertices to `maxKeeperInterceptSideSpeed` as well for consistency across lower speeds.
- K1 `walkingEngine.cfg` files set to **`maxKeeperInterceptSideSpeed = 1700;`**:
  - [`Config/Robots/SimulatedK1/walkingEngine.cfg`](../../Config/Robots/SimulatedK1/walkingEngine.cfg)
  - [`Config/Robots/Default/K1/walkingEngine.cfg`](../../Config/Robots/Default/K1/walkingEngine.cfg)
  - [`Config/Scenarios/CompetitionWalk/K1/walkingEngine.cfg`](../../Config/Scenarios/CompetitionWalk/K1/walkingEngine.cfg)
  - [`Config/Scenarios/CompetitionWalk11v11/K1/walkingEngine.cfg`](../../Config/Scenarios/CompetitionWalk11v11/K1/walkingEngine.cfg)
  *(T1 configs keep `maxKeeperInterceptSideSpeed = 2000;`.)*
- Unit test runs after final edits:
  - `./Build/Linux/Tests/Develop/Tests --gtest_filter='K1ParallelAnkle.*:ParallelWalk.*:JointGainOverrides.*'`: **`6/6` passed**
  - `./Build/Linux/Tests/Develop/Tests --gtest_filter='-ParallelWalk.*'`: **`86/86` passed**
