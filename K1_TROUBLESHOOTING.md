# Booster K1 и B-Human 2026

**Признак.** F1 отрабатывает (`Body ready`), но STAND не приводит к Prepare. Если в свежем журнале есть `unexpected calib size 858 (expected 490)` и нет `Camera ready`, B-Human не получает кадры. Без них Cognition не обрабатывает удержание STAND.

**Причина на K1-1.** На плате X5 одновременно включались два сервиса. Старый `cam_rectify_stream` занимал камеру и порт 7654, передавал 858 байт, а совместимый `cam_stream` перезапускался с ошибкой MIPI. Старый клиент `robocup-x5-camera.service` на Orin тоже отключён.

**Проверка.** После перезагрузки X5 старый сервис остался отключённым. Совместимый сервер автоматически поднялся после трёх перезапусков и передал кадры 544×448. После действий оператора B-Human записал `Saying Prepare` и `Saying Walk`. Резервная копия X5 хранится в `/root/k1-x5-camera-backup.KrPKhC`.

## Первый запуск другого K1

1. **Сеть и имя.** Подключайте новые K1 по одному: заводской адрес у них одинаковый (`192.168.10.102`). Для K1-2 и K1-3 проект задаёт LAN `192.168.5.2` и `192.168.5.3`. Если B-Human ещё не установлен на роботе, после резервного копирования системных конфигов выполните из корня проекта `Install/installRobot K1-2` или `Install/installRobot K1-3`.
2. **Проверка старого стека.** До первого теста проверьте, включён ли `robocup-x5-camera.service` на Orin и какой сервис держит порт 7654 на X5. На X5 нужен совместимый `cam_stream.service`. Если найден старый клиент или включён `cam_rectify_stream.service`, примените команды ниже.
3. **Деплой.** Выберите `Develop`, поле `MField` (14×9 м), команду `89` и фиксированный `Magic number = 89`. Назначьте каждому K1 отдельный номер игрока. Например, для K1-2 с номером 2: `Make/Common/deploy Develop 192.168.5.2 -b -l MField -t 89 -m 89 -p 2`.
4. **Приёмка после перезагрузки.** Проверьте `systemctl --user is-enabled bhuman.service` на Orin, `cam_stream` на X5 и `Camera ready` в свежем логе. С оператором проверьте F1 → STAND → WALK. Затем откалибруйте камеру этого K1, скачайте его `cameraCalibration.cfg` в папку робота в проекте и убедитесь, что его номер виден в GameController в состоянии `Initial`.

## K1-2 и ONNX Runtime

Если `~/Config/bhuman` уже на месте, а сервис помнит ошибку «does not exist», проверьте зависимости перед повторным запуском. На K1-2 системная ONNX Runtime 1.24.1 не предоставляла `VERS_1.22.0`. Для этой сборки нужна ONNX Runtime 1.22.0 **с TensorRT**. CPU-сборка той же версии завершалась с ошибкой `TensorRT execution provider is not enabled`.

На K1-2 нужная библиотека уже была в `~/.local/lib/python3.10/site-packages/onnxruntime/capi`. На другом роботе сначала найдите установленную GPU-сборку. Выполните под `booster`:

```bash
(
  set -eu
  ort="$HOME/.local/lib/python3.10/site-packages/onnxruntime/capi"
  unit="$HOME/.config/systemd/user/bhuman.service.d"
  test -e "$ort/libonnxruntime.so.1"
  test -f "$ort/libonnxruntime_providers_tensorrt.so"
  backup=$(mktemp -d "$HOME/k1-bhuman-runtime-backup.XXXXXX")
  if [ -d "$unit" ]; then cp -a "$unit" "$backup/"; fi
  LD_LIBRARY_PATH="$ort:/usr/local/lib" ldd "$HOME/Config/bhuman" > "$backup/ldd.log"
  if grep -q 'not found' "$backup/ldd.log"; then cat "$backup/ldd.log"; exit 1; fi
  grep -F "$ort/libonnxruntime.so.1" "$backup/ldd.log"
  mkdir -p "$unit"
  printf '[Service]\nEnvironment="LD_LIBRARY_PATH=%s:/usr/local/lib"\n' "$ort" \
    > "$unit/onnxruntime.conf"
  systemctl --user daemon-reload
  systemctl --user start bhuman.service
)
```

На K1-2 старый клиент на Orin занимал соединение с X5 и ожидал 858 байт вместо штатных 490. После отключения клиента B-Human принял калибровку и кадры 544×448. Проверка с оператором дала `Camera ready` → `Body ready` → `Prepare`. После перезагрузки Orin B-Human автоматически запустился и снова записал `Camera ready`, старый клиент остался отключён. Настройки X5 и системные библиотеки оставили на месте. Резервная копия на Orin находится в `/home/booster/k1-2-bhuman-backup.bPckrp`.

## K1-3

На `192.168.5.3` сервис запустился до деплоя, а после деплоя бинарник требовал `VERS_1.22.0`. В пользовательском Python была только GPU-версия 1.24.0. Совместимая 1.22.0 с TensorRT нашлась в штатном окружении Booster Face Detection. Для B-Human скопировали библиотеки в отдельную папку под `booster` и отключили старый клиент камеры по инструкции ниже.

```bash
(
  set -eu
  src=/opt/booster/BoosterFaceDetection/src/detection/person_face/lib/python3.10/site-packages/onnxruntime/capi
  ort="$HOME/.local/lib/bhuman-onnxruntime-1.22.0"
  mkdir -p "$HOME/.local/lib"
  mkdir "$ort"
  cp -p "$src/libonnxruntime.so.1.22.0" "$src"/libonnxruntime_providers_{shared,tensorrt,cuda}.so "$ort/"
  ln -s libonnxruntime.so.1.22.0 "$ort/libonnxruntime.so.1"
)
```

В блоке настройки сервиса выше в этом случае укажите `ort="$HOME/.local/lib/bhuman-onnxruntime-1.22.0"`. На K1-3 подтверждены `Camera ready`, кадры 544×448 и переход в `Prepare`. При проверке повторялся `Emergency, no joints`. В штатном журнале `/var/log/booster/<текущий запуск>/device_gateway/device_gateway.log` в это же время были `Read joint failed` на нескольких CAN-каналах. После перезапуска на штатной батарее сервис снова выдал `Camera ready`, а CAN-ошибки повторились при заряде около 95–97%. Штатный `device_gateway` начал регистрировать их до запуска B-Human. При такой ошибке WALK не проверяли. Резервная копия на Orin хранится в `/home/booster/k1-3-bhuman-backup.VoQxF7`.

После повторной установки на K1-3 понадобилась и отдельная настройка DDS. `motion.log` показывал, что штатный Booster получал запросы 2000 и 2017, а B-Human писал `RPC request timed out` и не доходил до запуска камеры. Для сервиса B-Human задали `FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/.config/bhuman/fastdds-udp.xml`. Профиль сделан из штатного: оставлен транспорт UDPv4, удалён транспорт SHM, `data_sharing` у publisher и subscriber установлен в `OFF`. В `~/bin/bhuman` экспорт профиля изменён так, чтобы он использовал переданную переменную окружения. После перезапуска сервиса RPC-таймауты исчезли и появился `Camera ready`. Резервная копия этого ремонта хранится в `/home/booster/k1-3-bhuman-backup.5uzV9h`.

На K1-3 включён пользовательский `bhuman.service` и подтверждён `Linger=yes`. После ремонта запуска сервис записал `Camera ready` и `Body ready`. В `~/.config/systemd/user/bhuman.service.d/boot-retry.conf` задан `Restart=on-failure` с паузой 5 секунд и ограничением до трёх запусков за 90 секунд. Резервная копия unit-файлов перед этой правкой находится в `/home/booster/k1-3-bhuman-autostart.AKmpVY`.

## Устранение конфликта камеры

На Orin под `booster` отключите старый клиент, если он установлен:

```bash
backup=$(mktemp -d "$HOME/k1-bhuman-backup.XXXXXX") &&
cp -a ~/.config/systemd/user/robocup-x5-camera.service "$backup/" &&
systemctl --user disable --now robocup-x5-camera.service
```

С Orin войдите на X5 (`ssh root@192.168.127.10`). Если у `cam_rectify_stream` включён автозапуск и `cam_stream` запускает `/root/cam_test/build/cam_stream`, выполните:

```bash
backup=$(mktemp -d /root/k1-x5-camera-backup.XXXXXX) &&
cp -a --parents /etc/systemd/system/cam_rectify_stream.service \
    /etc/systemd/system/multi-user.target.wants/cam_rectify_stream.service \
    "$backup/" &&
systemctl disable --now cam_rectify_stream.service &&
systemctl enable cam_stream.service &&
systemctl restart cam_stream.service
```

Проверьте на X5, что `cam_rectify_stream` отключён, `cam_stream` включён, а порт 7654 занят совместимым процессом:

```bash
systemctl show cam_rectify_stream cam_stream -p Id -p UnitFileState -p ActiveState
ss -ltnp '( sport = :7654 )'
```

На Orin проверьте свежий журнал B-Human. После `Camera ready` оператор поддерживает робота, удерживает F1 до `Body ready`, отпускает и удерживает STAND около трёх секунд. Ожидается `Saying Prepare`. Emergency при включении штатный.

```bash
latest=$(printf '%s\n' ~/logs/bhumand_*.log | sort -V | tail -1)
grep -E 'calibration received|Camera ready|Body ready|Prepare|unexpected calib size' "$latest" | tail -20
```
