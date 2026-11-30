# `capstone_faults` — G4: испытания отказов

Сокращения раскрыты при первом употреблении; [полный словарь терминов](../../../docs/GLOSSARY.md).

Пакет содержит инжектор отказов, фиксированный план испытаний, runner и инструменты анализа. Он проверяет реакцию `capstone_safety` и связки компонентов на заданные отказы. Задание: [обязательные испытания отказов](../../../README.md#обязательные-испытания-отказов). Общие интерфейсы: [docs/INTERFACES.md](../../../docs/INTERFACES.md).

## Задача и интерфейс

План включает пять типов отказа, пять повторов и две конфигурации — C0 и C6, всего 50 trials. В runner конфигурации задают методы G1–G4:

- **C0:** `classical` для G1, G2, G3 и G4;
- **C6:** `learned` для G1, G2, G3 и G4.

В обоих случаях G5 запускается с `g5_method:=classical`. Поэтому C0/C6 в этой suite не означают переключение метода G5.

Каждая строка манифеста содержит `trial_id`, конфигурацию, отказ, номер повтора, `scenario_seed`, момент воздействия `onset_s`, длительность и вариант отказа. Парные C0/C6 одного повтора используют одинаковые seed, onset и вариант.

## Сценарии отказов

| Отказ | Реализация | Ожидаемая реакция, проверяемая анализатором |
|---|---|---|
| `sensor_dropout` | Инжектор перестаёт пересылать `/sensors/scan` в `/fault/scan` на 2 с | `STALE_SCAN`, обнаружение не позднее 0,5 с, нулевая команда не позднее 0,55 с, восстановление после возврата скана |
| `stale_command` | Инжектор на 2 с прекращает пересылку команд (`drop`) либо повторяет последнюю команду с исходной меткой времени (`replay`) | `STALE_CMD`, обнаружение не позднее 0,4 с, нулевая команда не позднее 0,45 с, восстановление после возврата пересылки |
| `broken_model` | Runner копирует установленную `ppo_policy.onnx` во временный каталог; в C6 файл обрезается или удаляется, в C0 передаётся повреждённый файл для проверки независимости классического режима от модели | C0 должен запуститься без загрузки PPO-модели; C6 должен выдать диагностику и отказаться от запуска с непригодной моделью. Автоматического fallback на MPC в текущем G4 нет |
| `process_exit` | Runner посылает `SIGKILL` процессу с точным именем `control_node` | `STALE_CMD`, обнаружение не позднее 0,5 с, нулевая команда не позднее 0,55 с; восстановление не ожидается в рамках этого trial |
| `frozen_clock` | Runner вызывает внешний hook паузы Webots clock на 3 с реального времени | `STALE_CMD`, обнаружение не позднее 0,6 с, нулевая команда не позднее 0,65 с, восстановление после возобновления часов |

Пороговые значения находятся в `tools/reaction.py` (`EXPECTED`). Анализатор оценивает задержку до диагностической причины и до нулевой команды на `/cmd_vel`. Это **не измерение фактической остановки корпуса робота**. Для оценки тормозного замедления предусмотрен отдельный инструмент `tools/braking.py`, которому нужна запись одометрии.

## Инжектор и топики

`fault_injector_node` прозрачно пересылает входы, если отказ не включён:

```text
/sensors/scan         → fault_injector → /fault/scan
/control/cmd_vel_raw  → fault_injector → /fault/cmd_vel_raw
```

`fault_trial.launch.py` подключает выходы инжектора к входам safety monitor вместо исходных топиков. Инжектор имеет параметры:

- `scan_dropout` (`bool`, по умолчанию `false`);
- `cmd_mode` (`forward`, `drop` или `replay`, по умолчанию `forward`).

`replay` публикует последнюю пересланную команду повторно с исходным `header.stamp`; период wall timer инжектора — 50 мс. Переключение параметров выполняется во время работы узла:

```bash
ros2 param set /fault_injector scan_dropout true
ros2 param set /fault_injector scan_dropout false

ros2 param set /fault_injector cmd_mode drop
ros2 param set /fault_injector cmd_mode replay
ros2 param set /fault_injector cmd_mode forward
```

`process_exit`, `frozen_clock` и `broken_model` выполняются runner-ом, а не `FaultGate`.

## План и результаты

Манифест: [`tools/faults_manifest.csv`](tools/faults_manifest.csv). SHA-256 sidecar: [`tools/faults_manifest.sha256`](tools/faults_manifest.sha256). Runner проверяет хеш перед запуском и отказывается выполнять изменённый манифест.

В манифесте 50 испытаний. Для `sensor_dropout`, `stale_command`, `process_exit` и `frozen_clock` момент воздействия выбирается детерминированно в окне 5–25 с; `broken_model` проверяется при запуске. Длительности: 2 с для потери скана и команды, 3 с для остановки clock. В `stale_command` чередуются `drop` и `replay`; в `broken_model` — `truncate` и `remove`.

Runner записывает:
- `results.csv` — одну строку результата на trial, включая PASS/FAIL, причину, задержки, восстановление и текст ошибки runner;
- `<trial_id>.csv` — временной ряд команд `/cmd_vel` и последней диагностической причины safety monitor.

Временные метки записей строятся по `time.monotonic()` на стороне recorder, а не по ROS time. Runner продолжает серию с пропуском `trial_id`, уже присутствующих в `results.csv`. Ошибка подготовки или выполнения сохраняется как FAIL, а не заменяется фиктивным результатом.

## Интеграция с G1 и G5

Runner не запускает Webots самостоятельно. Webots warehouse должен быть запущен в том же ROS domain. Для обычных timed trials обязательны внешние shell hooks:

- `CAPSTONE_FAULT_RESET_CMD` — сброс симуляции перед trial;
- `CAPSTONE_FAULT_START_MISSION_CMD` — установка параметров сценария и запуск миссии;
- `CAPSTONE_FAULT_STOP_MISSION_CMD` — остановка миссии в `finally`;
- `CAPSTONE_FAULT_PAUSE_CLOCK_CMD` и `CAPSTONE_FAULT_RESUME_CLOCK_CMD` — пауза и возобновление часов для `frozen_clock`.

Пример шаблонов для текущих ROS 2 сервисных имён:

```bash
export CAPSTONE_FAULT_RESET_CMD="ros2 service call /capstone_supervisor/reset std_srvs/srv/Trigger '{{}}'"
export CAPSTONE_FAULT_START_MISSION_CMD="ros2 param set /mission scenario_seed {seed} && ros2 param set /mission trial_id {trial_id} && ros2 service call /mission/reset std_srvs/srv/Trigger '{{}}' && ros2 service call /mission/start std_srvs/srv/Trigger '{{}}'"
export CAPSTONE_FAULT_STOP_MISSION_CMD="ros2 service call /mission/stop std_srvs/srv/Trigger '{{}}'"
export CAPSTONE_FAULT_PAUSE_CLOCK_CMD="ros2 service call /capstone_supervisor/pause std_srvs/srv/Trigger '{{}}'"
export CAPSTONE_FAULT_RESUME_CLOCK_CMD="ros2 service call /capstone_supervisor/resume std_srvs/srv/Trigger '{{}}'"
```

Это **конфигурационные примеры ожидаемых интеграционных интерфейсов**, а не гарантия их успешной работы. В текущей интеграционной проверке G1 reset вернул `success=False`: Supervisor сообщил, что не получил три свежие localization poses после перемещения робота. Поэтому полный набор trials нельзя считать пройденным. Запуск миссии G5 также должен быть проверен на завершение без ошибки G4 FollowPath; принятие запроса сервисом само по себе не подтверждает успешную миссию.

`broken_model` — отдельный запуск стека с временной копией модели; runner завершает его и удаляет временный каталог. Исходная ONNX-модель не изменяется. Для обычных timed trials runner запускает `fault_trial.launch.py`, ждёт узлы `/control`, `/safety_monitor`, `/fault_injector` и `/mission`, затем запускает recorder и миссию через hooks.

## Проверка и воспроизведение

C++-тесты проверяют `FaultGate` и ROS relay node. Python-тесты проверяют план, хеш манифеста, анализ реакций, runner и оценку торможения.

Из корня репозитория:

```bash
make test PKG=capstone_faults
make g4-faults-test
```

Проверить манифест и вывести список испытаний:

```bash
python3 ros2_ws/src/capstone_faults/tools/run_faults.py --list
```

Запустить один trial после запуска Webots и настройки hooks:

```bash
python3 ros2_ws/src/capstone_faults/tools/run_faults.py \
  --config C0 --fault sensor_dropout --repeat 0 --out data/g4/faults
```

Фильтры `--config` (`C0`/`C6`), `--fault` и `--repeat` позволяют выбрать подмножество. `--manifest` задаёт альтернативный CSV-манифест, `--out` — каталог результатов.

Для расчёта параметров торможения CSV должен содержать `t,v`, где `t` — steady time, а `v` — продольная скорость одометрии. После записи реального торможения в Webots:

```bash
python3 ros2_ws/src/capstone_faults/tools/braking.py braking.csv --command-time 5.0
```

Скрипт выдаёт измеренные задержку и замедление, а также консервативную рекомендацию для `a_brake` и `t_latency`. Значения конфигурации safety monitor автоматически не меняются.

## Ограничения

- Полный набор из 50 system-level trials пока не подтверждён результатами Webots.
- Корректность C++/Python unit-тестов не подтверждает готовность G1 reset и G5 mission lifecycle.
- Временные ряды runner содержат команды и диагностику, а не фактическую скорость робота; физическое торможение требует отдельной одометрической записи.
- `broken_model` проверяет реакцию при запуске с повреждённым файлом, а не отказ уже работающего контроллера.
- `braking.py` рассчитывает рекомендацию по предоставленной записи; он не проводит эксперимент и не редактирует `safety.yaml`.
