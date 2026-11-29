# Booster K1: запуск ONNX-ходьбы в B-Human

Для первого запуска на Linux соберите `SimRobot` и `Tests`, затем откройте сцену `K1/RobotFast.ros3`. `WalkingEngine` сам загружает модель из `Config/NeuralNets/Walk/`; ROS, `robocup_workspace` и отдельный процесс для ONNX не нужны. Ниже команды для Bash; команды **консоли SimRobot** помечены отдельно.

## 1. Подготовить рабочую копию и зависимости

На компьютере для запуска откройте **корень BHumanCodeRelease с изменениями интеграции**. Если используете другую машину, перенесите также новые файлы, включая бинарный `.onnx`: одно имя ветки не гарантирует того же содержимого.

```bash
# Путь для этой рабочей копии; на другой машине укажите свой.
cd /home/arseniy/Starkit/bhuman-bulat/BHumanCodeRelease
git branch --show-current                 # ветка с интеграцией Studio: onnx_bhuman_upd
git submodule update --init --recursive
sha256sum Config/NeuralNets/Walk/k1_parallel_velocity_model_29999.onnx
```

Ожидаемый SHA-256: `eccc436911222f917a74bb5a9067c3e498d1de4841e3810a475a83f1b64e34d3`. Для Ubuntu 24.04 x86-64:

```bash
sudo apt update
sudo apt install build-essential git curl clang llvm cmake ninja-build ccache mold \
  libasound2-dev libbox2d-dev libgl-dev qt6-base-dev libqt6opengl6-dev qt6-svg-dev \
  xvfb xauth
```

`xvfb` и `xauth` нужны для запуска без дисплея. Генератор загружает **ONNX Runtime 1.22.0** для Linux x64 и Booster ARM64: при первом запуске нужен доступ к GitHub Releases или уже подготовленные библиотеки (см. раздел «Если запуск не удался»).

## 2. Собрать и запустить тесты

```bash
./Make/Linux/generate
./Make/Linux/compile Develop SimRobot Tests
./Build/Linux/Tests/Develop/Tests
```

Последняя команда запускает весь GTest-набор. Для быстрой отдельной проверки K1:

```bash
./Build/Linux/Tests/Develop/Tests --gtest_filter='K1ParallelAnkle.*:ParallelWalk.*:ParallelFeedback.*:JointGainOverrides.*'
```

Ожидается `[  PASSED  ] 7 tests`. `NativeLowStateAndThreeTicksMatchBoosterStudioDeploy` сравнивает все 22 выхода на трёх последовательных командах (вперёд, назад, стойка) с эталоном `booster_studio_deploy` и проверяет первую цель после EMA. Остальные тесты проверяют обработку невалидных данных SDK, кинематику, переключение ходьба ↔ удар и передачу PD-коэффициентов. Для повторной сборки после правок C++ достаточно `compile`; после правок только `.cfg` перезапустите сцену.

**Что получает walk-сеть.** На физическом K1 в `JointSensorData.k1ParallelState` записываются 22 пары `q/dq` из `motor_state_parallel`, гироскоп и направление гравитации из RPY **того же** пакета `LowState`. В SimRobot вместо параллельных энкодеров используются последовательные шарниры и кинематика A/B. Раз в 20 мс сеть получает `[gyro, gravity, q − home, dq, previous_action, vx, vy, yawRate]`. Одноосная команда `walkAtAbsoluteSpeed` с `x = 200 мм/с` на физическом K1 даёт `vx = 0.2 м/с`, а в профиле `SimulatedK1` — `0.65 м/с` из-за настроенного минимума. При входе в ходьбу `previous_action` равен нулю; на следующем такте это сырой выход ONNX, даже если моторные цели сглаживаются при возврате из удара.

Совпадение inference проверяется при одинаковом состоянии и команде. На физическом K1 при ходьбе с валидной параллельной обратной связью `BoosterProvider` отправляет `PARALLEL`, включая цели A/B и PD-коэффициенты голеностопов. При ударе используются последовательные команды. Взглядом B-Human управляет отдельно и учитывает запросы рук. [Лимиты по профилям и результат слияния `k1-walk-tuning`](../../K1_WALK_TUNING_MERGE.md).

## 3. Запустить RobotFast

**С окном** — удобнее для первой проверки:

```bash
./Build/Linux/SimRobot/Develop/SimRobot Config/Scenes/K1/RobotFast.ros3
```

В **консоли SimRobot** выполните:

```text
robot robot5
gc playing
```

Если время стоит на месте, включите симуляцию кнопкой ▶ или F5. В `RobotFast` один управляемый K1, мяч и неподвижные соперники. `RobotFast.con` подключается автоматически; `Fast.con` включает время симуляции и подаёт данные о поле и мяче без расчёта изображений. Команду скорости задаёт поведение робота.

### Поиск головой, подход и удар по одной команде

В открытой сцене `K1/RobotFast.ros3` введите **в консоли SimRobot**:

```text
call K1/BallKick
```

Скрипт выбирает `robot5`, снимает ручные переопределения головы и движения и включает игру. Пока своего наблюдения нет, робот смотрит вперёд, сканирует влево и вправо, затем доворачивает корпус. После обнаружения `LookAtBall` сопровождает мяч головой, а `WalkToBallAndKick` получает обновляемые положение и скорость мяча. Если мяч потерян надолго, поведение снова включает поиск. Для повторной попытки можно переместить мяч командой `mvb 0 1000 100` (мм).

* В `RobotFast.ros3` детекция **имитируется**: `SimulatedWorldModelProvider` проверяет дальность и попадание проекции мяча в поле зрения камеры при текущем положении головы (`perfectBallModel = false`). Для проверки **по изображению** откройте `Config/Scenes/K1/Robot.ros3` и введите ту же команду: там работают `RobotBallPerceptor` и `BallStateEstimator`.
* Переключение выполняет `WalkingEngine` по правилам B-Human 2026. Для `SimulatedK1` обычный подход издалека — `k1_parallel_velocity_model_29999.onnx`; штатные пороги входа/выхода — **1,2 / 1,8 м**. Для `K1_kick_inner.onnx` нужны действительный запрос удара, свободный путь и наблюдение не старше 1 с. При выходе из условий управление возвращается модели ходьбы. Скрипт не переключает модели вручную.
* Проверка в консоли: `for Cognition get representation:BallModel` показывает `timeWhenLastSeen`, `for Cognition get representation:HeadMotionRequest` — куда направлена голова. На движущемся роботе `for Motion get representation:JointRequest` позволяет увидеть переключение по `kp.lHipPitch`: `80` (ходьба) → `-1` (удар) → `80`.

Остановить упражнение и вернуть обычное поведение: `call K1/BallKickStop`. Робот перейдёт в `initial`; следующий `gc playing` запустит обычную стратегию. Если SimRobot не распознаёт `behavior:k1BallKick`, пересоберите `./Make/Linux/compile Develop SimRobot` и заново откройте сцену.

### Запуск без окна

На машине с X-дисплеем:

```bash
./Build/Linux/SimRobot/Develop/SimRobot -noWindow Config/Scenes/K1/RobotFast.ros3
```

На сервере без `DISPLAY` добавьте `xvfb-run -a` перед исполняемым файлом. Обычная сцена сама не завершится: остановите её `Ctrl+C`. В headless-режиме команды задаются через `.con`, а не через stdin.

### Автономный headless-пример с результатом

Следующий блок запускает **одну попытку касания мяча** с тем же скриптом `BallKick` в копии `RobotFast`. Внутри `.con` команда `call` ищет файл рядом с этим `.con`, поэтому здесь используется `call BallKick`. Флаг `q` завершает процесс с кодом `0` при успехе и `1` при неудаче теста. Копия сцены и её `.con` удаляются при выходе; `results.csv` остаётся в напечатанном временном каталоге.

```bash
(
  set -eu
  dir=Config/Scenes/K1
  scene=$(mktemp --suffix=.ros3 "$dir/K1WalkCheck.XXXXXX")
  con=${scene%.ros3}.con
  trap 'rm -f -- "$scene" "$con"' EXIT
  cp "$dir/RobotFast.ros3" "$scene"
  cp "$dir/RobotFast.con" "$con"
  printf '\ncall BallKick\ntest situation 1 30 robotTouch robot5 q\n' >> "$con"
  run=$(mktemp -d)
  echo "Каталог результатов: $run"
  rc=0
  TMPDIR="$run" xvfb-run -a ./Build/Linux/SimRobot/Develop/SimRobot -noWindow "$scene" || rc=$?
  find "$run" -name results.csv -print -exec cat {} \;
  exit "$rc"
)
```

`Success=true` означает контакт с мячом. Чтобы проверить **сам удар и возврат к ходьбе**, продолжайте наблюдение в обычной сцене без условия `robotTouch`: оно завершает прогон при первом касании.

## 4. Проверить стойку, направления и удар

1. В консоли выберите `robot robot5` и выполните `for Cognition get representation:MotionRequest`. Консоль вернёт полную строку `set`. Скопируйте её, замените поля из таблицы и отправьте целиком. Для headless-прогона эту же строку можно добавить в одноимённый `.con` копии сцены. Копируйте `.ros3` **рядом с оригиналом**, чтобы сохранились относительные `Include`.
2. Начинайте каждое направление из одного и того же начального положения; у `walkAtAbsoluteSpeed` обнуляйте две неиспользуемые компоненты. Факт движения проверяйте по `GroundTruthRobotPose`. `MotionInfo.speed` показывает запрошенную скорость.
3. Чтобы вернуть управление игровому поведению, выполните `for Cognition set representation:MotionRequest unchanged`, затем `gc playing`.

| Проверка | Что задать в `MotionRequest` | Что записать |
| --- | --- | --- |
| Стойка | `motion = stand;` | От начала `MotionInfo.executedPhase = stand`: не менее **10 с симуляции** в `FallDownState.state = upright`, число падений, ASSERT/FAIL/NaN. |
| Вперёд / назад | `motion = walkAtAbsoluteSpeed;`, `walkSpeed.translation.x` по очереди `600`, `-400` мм/с | Смещение вдоль оси X корпуса и среднюю скорость после первой секунды. |
| Влево / вправо | То же, `walkSpeed.translation.y` по очереди `300`, `-300` мм/с | Смещение по Y корпуса и его знак. |
| Поворот на месте | То же, `walkSpeed.rotation` по очереди `45deg`, `-45deg` в секунду | Изменение курса с учётом перехода через ±180° и угловую скорость. |
| Ходьба к позе | `motion = walkToPose;`, `walkTarget.translation.x = 1000` мм, остальные компоненты цели нулевые; компоненты `walkSpeed` по `1` (доли максимума) | Уменьшение расстояния до цели; сравнить ground truth с `OdometryData`. |
| Подход → удар → ходьба | `call K1/BallKick`, мяч в сцене | Расстояние подхода, время входа и выхода из удара, смещение мяча **на поле**, падения до и после удара. |

Для снимков состояния используйте `for Motion get representation:FrameInfo`, `for Motion get representation:FallDownState`, `for Motion get representation:JointRequest` и `for Cognition get representation:GroundTruthRobotPose`. Берите длительность из разности `FrameInfo.time` (мс), а не из времени на компьютере. Для линейной скорости поверните мировое смещение на минус начальный курс и разделите на длительность: `robot5` стартует с курсом 180°, поэтому движение вперёд сначала **уменьшает** мировую X.

Признак переключения во время `MotionInfo.executedPhase = walk`: `JointRequest.kp` для `lHipPitch` меняется **`80 → -1 → 80`**. `-1` выбирает штатный коэффициент двигателя для последовательной модели удара. Для мяча берите мировые координаты из `GroundTruthWorldState`: `GroundTruthBallModel.estimate.position` задана относительно робота и меняется даже при подходе к неподвижному мячу.

## 5. Запустить на подготовленном физическом K1

Эта часть нужна только для железа. Предполагается, что на K1 установлен B-Human с пользовательской службой `bhuman.service`, а его имя, тип `k1` и адрес зарегистрированы в `Config/Robots/robots.cfg` и `Config/Robots/<имя>/network.cfg`. Для нового робота см. [начальную настройку B-Human](https://docs.b-human.de/coderelease2026/getting-started/initial-setup/) и скрипты `Install/createRobot`, `Install/installRobot`. Нужны SSH и `rsync`.

На **сборочной машине**, после шага 2, выполните:

```bash
./Make/Linux/compile Develop Booster
test -x Build/Linux/Booster/Develop/bhuman
read -rp 'IP зарегистрированного K1: ' ROBOT_IP
read -rp 'Имя действующего Wi-Fi профиля из Install/Profiles: ' WIFI_PROFILE
./Make/Common/deploy Develop "$ROBOT_IP" -nc -s CompetitionWalk -w "$WIFI_PROFILE" -b
```

`-nc` использует уже собранный ARM64-бинарник, `-s` выбирает сценарий, `-w` применяет указанный сетевой профиль, `-b` запускает службу после копирования. Выполняйте деплой по проводной сети: скрипт останавливает `bhuman.service`, синхронизирует каталог `Config` вместе с моделью и меняет сетевой профиль. Затем войдите через `./Make/Common/login "$ROBOT_IP"`. **На роботе**:

```bash
systemctl --user status bhuman.service --no-pager
journalctl --user -u bhuman.service -n 50 --no-pager
sha256sum ~/Config/NeuralNets/Walk/k1_parallel_velocity_model_29999.onnx
```

Состояние `active` и совпадение SHA-256 подтверждают запуск службы и доставку модели. Команды `stand`/ходьбы подаёт штатное поведение B-Human; `gc playing` из раздела 3 относится к симулятору. Для остановки службы: `systemctl --user stop bhuman.service`.

## Если запуск не удался

| Симптом | Что проверить |
| --- | --- |
| `cmake: command not found`, не найдены Qt6/Box2D/ALSA или `mold` | Установите зависимости из шага 1 и повторите `generate`. Если существует `Make/Linux/.idea/workspace.xml`, `generate` обновляет проект CLion; для CLI-кэша выполните `cmake -S Make/Linux -B Build/Linux/CMake/Develop -G Ninja -DCMAKE_BUILD_TYPE=Develop`. |
| `tar: This does not look like a tar archive`, нет `installed_version` или `libonnxruntime.so` | Проверьте URL из вывода `generate` с помощью `curl -fIL 'URL'`: вместо архива может прийти страница ошибки. Для офлайн-сборки перенесите с рабочей машины каталоги `Util/onnxruntime/lib/Linux/` и `LinuxArm64/` **целиком**, с симлинками и `installed_version` со значением `1.22.0`. Затем повторите `generate`. Одного файла версии недостаточно. |
| `Could not connect to display` при `-noWindow` | Запустите через `xvfb-run -a`: даже без окна SimRobot создаёт Qt-приложение. |
| Модель не найдена или выбрана старая ходьба | Проверьте SHA-256 и `walkNeuronalNetworkParameters` в активном `walkingEngine.cfg`: `useParallelOnnxWalk = true`, `modelName = k1_parallel_velocity_model_29999.onnx`. Для симуляции сначала проверьте `Config/Robots/SimulatedK1/`. Профили T1 используют `T1_walk.onnx`. |
| `ONNXruntime not found` на этапе деплоя | На физическом K1 `deploy` ищет `libonnxruntime.so.*` и `libonnxruntime_providers_*` в `~booster/.local/lib/python*/site-packages/onnxruntime/capi/`. Проверьте установку рантайма на роботе и повторите деплой. |

## Файлы интеграции

| Назначение | Файлы относительно корня репозитория |
| --- | --- |
| Модель и метаданные | `Config/NeuralNets/Walk/k1_parallel_velocity_model_29999.onnx`, `Util/CompiledNN2ONNX/include/CompiledNN2ONNX/CompiledNN.h` |
| Ходьба и переключение на удар | `Src/Modules/MotionControl/WalkingEngine/{K1WalkPolicy,WalkingEngine}.{h,cpp}` |
| Команды скорости | `Src/Representations/MotionControl/WalkGenerator.h`, `Src/Modules/MotionControl/WalkingEngine/WalkGenerators/WalkAtSpeedEngine.cpp` |
| Команда подхода к мячу в SimRobot | `Config/Scenes/K1/{BallKick,BallKickStop}.con`, `Src/Modules/BehaviorControl/SkillBehaviorControl/{SkillBehaviorControl.h,SkillBehaviorControl.cpp,Options/HandlePlayingOptions.cpp}` |
| Кинематика голеностопов | `Src/Tools/Motion/K1ParallelAnkle.{h,cpp}` |
| Команды суставов и PD | `Src/Representations/Infrastructure/JointRequest.{h,cpp}`, `Src/Tools/Motion/MotionUtilities.cpp` |
| Приводы | `Src/Libs/SimulatedRobot/SimulatedRobot3D.cpp`, `Src/Modules/Infrastructure/BoosterProvider/BoosterProvider.cpp` |
| Профили роботов | `Config/Robots/Default/{K1,T1}/walkingEngine.cfg`, `Config/Robots/{SimulatedK1,SimulatedT1}/walkingEngine.cfg` |
| Профили сценариев | `Config/Scenarios/CompetitionWalk/{K1,T1}/walkingEngine.cfg`, `Config/Scenarios/CompetitionWalk11v11/K1/walkingEngine.cfg` |
| Тесты | `Src/Apps/Tests/Motion/{K1ParallelAnkle,K1WalkPolicy}.cpp`, `Make/CMake/Tests.cmake` |
