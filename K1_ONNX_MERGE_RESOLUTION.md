# Слияние `onnx_bhuman_upd` в `onnx_walk_integrate_merge_gk_min_speed`

**Результат:** параллельная ONNX-политика получает запрошенную скорость вперёд без нижнего порога. Для быстрого бокового перехвата вратарём K1 сохранён отдельный лимит **1700 мм/с**. Это ограничения разных компонент команды и разных режимов движения.

| Сторона слияния | Коммит | Что изменилось относительно общей базы |
|---|---|---|
| Общая база | `d6f1d6e9` | `minForwardSpeed = 1.0` в четырёх профилях K1; лимит бокового перехвата — константа в коде. |
| Текущая ветка (первый родитель) | `c39b0b6f` | Порог движения вперёд снижен до `0.0`. Лимит вратаря вынесен в конфигурацию и задан равным `1700` для K1. [Обоснование выбора скорости перехвата](Util/TestRunner/GoalkeeperSideSpeedOptimization.md). |
| Входящая ветка (второй родитель) | `7bb2fbe4` | Коммит `8e41f605` удалил `minForwardSpeed` из схемы, конфигов и вычисления входа сети. Коммит `7bb2fbe4` добавил описание интеграции. |

## Решение по каждому конфликтному файлу

Во всех четырёх файлах Git оставил конфликт «изменение против удаления» внутри `walkNeuronalNetworkParameters`: в текущей ветке была строка `minForwardSpeed = 0.0;`, во входящей на этом месте строки уже не было. В каждом файле удалены **только эта строка и маркеры конфликта**. Параметр `maxKeeperInterceptSideSpeed` остался на верхнем уровне `walkingEngine.cfg`, как объявлено в [`WalkingEngine.h`](Src/Modules/MotionControl/WalkingEngine/WalkingEngine.h).

| Файл | Что принято и почему |
|---|---|
| [`Config/Robots/Default/K1/walkingEngine.cfg`](Config/Robots/Default/K1/walkingEngine.cfg) | В базовом профиле физического K1 удалён ключ, которого больше нет в схеме движка. Сохранены `maxKeeperInterceptSideSpeed = 1700` и `maxForwardAtMaxSide = 600`: первое значение ограничивает боковой перехват вратаря, второе — движение вперёд при максимальной боковой скорости. Удаление нижнего порога не требует менять ни одно из них. |
| [`Config/Robots/SimulatedK1/walkingEngine.cfg`](Config/Robots/SimulatedK1/walkingEngine.cfg) | Для SimRobot применена та же схема без `minForwardSpeed` и сохранён тот же вратарский лимит `1700`. Профиль не заменялся копией физического: его собственное `maxForwardAtMaxSide = 1000` сохранено. Так конфиг симулятора не теряет свою настройку диагонального движения. |
| [`Config/Scenarios/CompetitionWalk/K1/walkingEngine.cfg`](Config/Scenarios/CompetitionWalk/K1/walkingEngine.cfg) | Из сценарного профиля удалён устаревший ключ, чтобы он не возвращался при выборе `CompetitionWalk`. Сохранены `1700` для перехвата и сценарная настройка перехода ходьба ↔ удар: `ballDistancePolicySwitch = 1100`, `ballHysteresisPolicySwitch = 200` мм. У базового K1 это `1500` и `300`; подстановка базового файла изменила бы момент переключения сети. |
| [`Config/Scenarios/CompetitionWalk11v11/K1/walkingEngine.cfg`](Config/Scenarios/CompetitionWalk11v11/K1/walkingEngine.cfg) | Исправлен и отдельный файл для 11×11: выбор этого сценария не должен включать старый ключ или терять лимит `1700`. Проверен именно его результат: дистанция и гистерезис остались `1100` и `200` мм, `shiftBallPositionValue = 40` мм. Итоговое содержимое совпадает с `CompetitionWalk/K1`, как и до слияния. |

Сохранение строки с нулём не давало бы дополнительной функциональности: [`K1WalkPolicy::infer`](Src/Modules/MotionControl/WalkingEngine/K1WalkPolicy.cpp) теперь записывает `input[72] = speed.translation.x() * .001f` без `max(vx, minForwardSpeed)`. Например, `200 мм/с` на этой границе дают `0,2 м/с`. Оставить старый ключ означало бы указать в конфиге несуществующую настройку. При этом взять любой из четырёх файлов целиком из входящей ветки тоже было бы неверно: там нет явного значения `1700`, а объявленное в объединённом C++ значение по умолчанию — `2000`.

## Файлы, которые Git объединил без конфликта

Два файла менялись **в обеих ветках**, но в разных местах. Для них проверен результат трёхстороннего слияния:

- [`WalkingEngine.h`](Src/Modules/MotionControl/WalkingEngine/WalkingEngine.h): из текущей ветки сохранён загружаемый `maxKeeperInterceptSideSpeed` вместо приватной константы; из входящей — удаление `minForwardSpeed` и зависимость от `JointSensorData` для чтения параллельных датчиков.
- [`WalkingEngine.cpp`](Src/Modules/MotionControl/WalkingEngine/WalkingEngine.cpp): сохранено ограничение вершин многоугольника скоростей вратаря по `maxKeeperInterceptSideSpeed`. Принято формирование входа сети из снимка SDK на физическом K1 и из последовательной кинематики в SimRobot. Эти изменения относятся к разным этапам: планировщик выбирает допустимую скорость, затем политика получает команду.

Следующие десять файлов менялись **только во входящей ветке**. Их версии приняты без ручного редактирования:

| Файл | Назначение принятого изменения |
|---|---|
| [`BoosterProvider.cpp`](Src/Modules/Infrastructure/BoosterProvider/BoosterProvider.cpp) | Извлечение параллельного состояния моторов и IMU из одного `LowState`. |
| [`BoosterProvider.h`](Src/Modules/Infrastructure/BoosterProvider/BoosterProvider.h) | Хранение признака K1, доступного обработчику пакетов SDK. |
| [`K1LowState.h`](Src/Modules/Infrastructure/BoosterProvider/K1LowState.h) | Проверка и сопоставление 22 показаний SDK, вычисление гравитации из RPY. |
| [`JointSensorData.h`](Src/Representations/Infrastructure/SensorData/JointSensorData.h) | Передача опционального снимка параллельного состояния. |
| [`K1ParallelState.h`](Src/Representations/Infrastructure/SensorData/K1ParallelState.h) | Общий формат снимка: `q`, `dq`, гироскоп и гравитация. |
| [`K1WalkPolicy.h`](Src/Modules/MotionControl/WalkingEngine/K1WalkPolicy.h) | Интерфейс для снимка состояния, запроса скорости и перехода к удару. |
| [`K1WalkPolicy.cpp`](Src/Modules/MotionControl/WalkingEngine/K1WalkPolicy.cpp) | На входе в ходьбу история действий нулевая; затем в неё попадает сырой выход ONNX, независимо от сглаживания команд приводов. |
| [`Src/Apps/Tests/Motion/K1WalkPolicy.cpp`](Src/Apps/Tests/Motion/K1WalkPolicy.cpp) | Проверки совпадения со Studio на трёх тактах, невалидных данных и переходов ходьба ↔ удар. |
| [`Util/TestRunner/K1ParallelWalk.md`](Util/TestRunner/K1ParallelWalk.md) | Обновлённые команды проверки и описание входа политики. |
| [`K1_ONNX_WALK_COMPARISON.md`](K1_ONNX_WALK_COMPARISON.md) | Сравнение интегрированной политики `75 → 22`, Booster Studio и штатной сети B-Human `344 → 13`. |

## Проверки

- **Сравнение с обоими родителями:** для каждого из четырёх профилей результат побайтно равен первому родителю без строки `minForwardSpeed = 0.0;` и второму родителю с добавленной строкой `maxKeeperInterceptSideSpeed = 1700;`. Это проверяет весь файл, включая параметры вне конфликтного блока.
- **Проверка автоматического слияния:** все 19 путей, изменённых только в текущей ветке, и все 10 путей, изменённых только во входящей, совпали с соответствующими исходными Git-объектами. Для обоих общих C++-файлов повторное `git merge-file -p` по трём версиям дало тот же результат, что и индекс.
- **Чтение конфигураций:** штатный `InMapFile` прочитал все семь `walkingEngine.cfg` в объединённую структуру `WalkingEngineModule::Parameters` без диагностик. Во всех четырёх профилях K1 подтверждены параллельная модель и лимит `1700`; во всех трёх профилях T1 — `T1_walk.onnx`, отключённый параллельный режим и значение параметра `2000`.
- **Код и поведение:** `WalkingEngine.cpp` прошёл `clang++ -fsyntax-only`. Изолированный набор GTest прошёл **7/7**: кинематика, сопоставление выходов ONNX с эталоном Studio, валидация пакетов SDK, оба направления перехода ходьба ↔ удар и передача суставных коэффициентов. После сборки проекта этот набор можно повторить командой:

  ```bash
  ./Build/Linux/Tests/Develop/Tests --gtest_filter='K1ParallelAnkle.*:ParallelWalk.*:ParallelFeedback.*:JointGainOverrides.*'
  ```

SimRobot и физический робот в рамках этого слияния не запускались; новых измерений устойчивости или скорости перехвата нет.
