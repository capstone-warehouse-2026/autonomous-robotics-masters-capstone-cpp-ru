# G6 — интеграция, системные испытания и защита проекта

Сокращения раскрыты при первом употреблении; [полный словарь](../GLOSSARY.md).
Задание: [projects/06_integration.md](../projects/06_integration.md).
Ветка: `g6/integration`. Дата: 29.11.2026. Автор: Волков Андрей (`buigbvns`), G6 — один человек.
Артефакты: [матрица приёмки](G6_ACCEPTANCE.md), [срез результатов](results/),
[ADR 0005](adr/0005-integration-harness.md), [запись вклада](contributions/volkov.md).

## 1. Задача и рамки

G6 отвечает за воспроизводимый запуск и проверку всего робота, собранного из G1–G5, а также за
автоматизацию испытаний, доказательства требований и итоговую сдачу. G6 **не создаёт шестой
алгоритм** и не обучает модели; сравнительная задача — проверить C0 (всё классическое) против
C6 (всё обучаемое) и вклад каждой замены C1–C5.

Работа выполнена одним человеком, поэтому приоритет отдан инженерным артефактам G6 и честной
матрице приёмки. Системный результат ограничен готовностью компонентов групп (раздел 7).

## 2. Архитектура соединений

```mermaid
flowchart LR
    SIM[Webots: /clock, лидар, IMU, колёса, RGB-D, GT] --> G1[G1 localization]
    G1 -->|/state/odom, /localization/pose, TF map->odom->base_link| SAFE
    SIM --> G2[G2 perception]
    G2 -->|/perception/obstacles| G3[G3 planning]
    G1 --> G3
    SIM -->|/map provider| G3
    G3 -->|ComputePathToPose| G5[G5 mission]
    G5 -->|FollowPath| G4[G4 control]
    G4 -->|/control/cmd_vel_raw| SAFE[G4 safety monitor]
    SAFE -->|/cmd_vel, ровно один publisher| SIM
    RD[capstone_bringup: readiness] -->|/system/ready| G5
    A[graph_audit] -.-> контракты
    B[benchmark_aggregate] -.-> журналы
```

Схема соединений и владельцы сообщений зафиксированы в [INTERFACES.md](INTERFACES.md).
Проверка графа автоматизирована: один publisher `/cmd_vel`, единственный источник `/clock`,
цепочка TF `map → odom → base_link`, отсутствие подписки runtime-узлов на
`/evaluation/ground_truth`, типы, frame и частоты сообщений.

## 3. Воспроизводимая сборка и запуск

- Целевой стек: Ubuntu 24.04 / ROS 2 Jazzy в Docker Compose; сборка из чистой копии.
- `make build` собирает 17 пакетов; `make test PKG=...` запускает тесты, включая
  `ament_add_ros_isolated_gtest` для узлов, создающих ROS-граф.
- Один запуск: `ros2 launch capstone_bringup system.launch.py config:=C0`.
- Симулятор запускается отдельно (`make sim` / `make sim-gui`), headless-режим проверен.
- Модели: ONNX лежат в пакетах; отсутствующая модель даёт явный лог и классический fallback,
  а не молчаливое продолжение.
- Все прогоны пишут `episode.csv`, `audit.json` и `manifest.json` (commit, id образа,
  `measured_run`, результат аудита).

## 4. Жизненный цикл испытания

1. Запуск симулятора и стека.
2. `system_readiness` ждёт: `/clock` идёт, `/state/odom`, `/localization/pose`,
   `/perception/obstacles` свежие, `/map` получен, оба action-сервера существуют.
3. Публикуется `/system/ready`; миссия стартует только после этого сигнала.
4. Эпизод завершается по результату, ошибке или лимиту 300 с; результат пишется в CSV.
5. Сброс между эпизодами — перезапуск контейнера симулятора и стека; состояние предыдущего
   эпизода не переносится, потому что процессы создаются заново.
6. In-process reset (очистка фильтров, TF, команд без перезапуска) не реализован — в матрице
   приёмки это «не проверено».

## 5. C0–C6

`capstone_bringup` принимает `config:=C0..C6` и передаёт методы компонентам параметрами:

| Конфигурация | G1 | G2 | G3 | G4 | G5 |
|---|---|---|---|---|---|
| C0 | classical | classical | classical | classical | classical |
| C1 | **learned** | classical | classical | classical | classical |
| C2 | classical | **learned** | classical | classical | classical |
| C3 | classical | classical | **learned** | classical | classical |
| C4 | classical | classical | classical | **learned** | classical |
| C5 | classical | classical | classical | classical | **learned** |
| C6 | **learned** | **learned** | **learned** | **learned** | **learned** |

Ограничение: обученный ROS-узел G4 в `main` отсутствует (ветка `g4/ppo` устарела и удаляет MPC),
поэтому в C4/C6 стоит заглушка FollowPath; bringup печатает явное предупреждение. Обученная
диспетчеризация G5 влита из ветки G5, но в стенде используется заглушка миссии. Поэтому C4/C6
**не являются системными результатами** и в матрице стоят как «не проверено».

## 6. Испытания и результаты

### 6.1 Серия с заглушками (S1, 20 эпизодов)

| Показатель | Значение |
|---|---|
| эпизодов | 20 |
| успешных | 20/20 |
| доставок | 6/6 в каждом эпизоде |
| время | mean 195.54 с, p95 195.63 с |
| путь | 74.85 м |
| доля успеха, Wilson 95 % CI | 1.00, `0.84…1.00` |
| аудит | во всех 20: 1 FAIL (`/sensors/imu` в старой сборке), 1 WARN (заглушки) |

Это проверка **конвейера измерений**, а не результат C0–C6: все пять компонентов были
заменены заглушками, что явно записано в `placeholder_components` каждой строки.

### 6.2 Реальный прогон с G1/G2/G3

Собрана ветка `g6/integration`: `main` (G1 и G2 уже влиты) + G3 + G5 + стенд. Все пакеты
собираются, тесты: G1 17, G2 37, G3 45, G4 safety 54, G5 mission 49, benchmark 24,
system_test 7, bringup 8, integration 60 — 0 падений.

Живой аудит:

```text
/sensors/scan        FAIL   frame 'lidar_link', expected 'base_link'
/localization/pose   WARN   41.0 Hz, expected about 10.0 Hz
/perception/obstacles WARN  6.4 Hz, expected about 10.0 Hz
placeholders         WARN   drive_stub, mission_stub, world_stub
17 других проверок — OK, включая ровно один publisher /cmd_vel и TF map->base_link
```

Миссия S1 в C0 запускалась дважды после обновления `main` (настоящая карта склада, опущенный
лидар, старт локализации в `map(0,0)`):

| Прогон | Результат | Время | Доставки | Комментарий |
|---|---|---:|---|---|
| `c0-s1` | `SUCCESS` | 208.784 с | 6/6, все вовремя | полный цикл, путь 76.97 м |
| `c0-s1b` | `TIMEOUT` | 166.644 с | 0/6 | `COLLISION_RISK` через ~5 с, контроллер ждал до таймаута |

Аудит во время успешного прогона: единственный FAIL — frame скана `lidar_link` вместо
`base_link`; WARN — `/localization/pose` 45.6 Гц вместо 10 и активные заглушки
`drive_stub`, `mission_stub`. Остальные 23 проверки зелёные, включая ровно один publisher
`/cmd_vel`, TF `map->base_link`, `/sensors/imu`, `/map` от map_server и отсутствие утечки GT.

Вывод: цепочка C0 работоспособна (есть полный успешный эпизод), но **не воспроизводима**:
второй прогон останавливается safety и не восстанавливается, потому что у заглушки миссии нет
recovery. Это блокер серии 560, а не отсутствие интеграции.

### 6.3 Отказы

| Отказ | Задержка остановки | Диагностика | Восстановление |
|---|---:|---|---|
| пропадание датчика | 0.347 с | `STALE_SCAN` | да |
| устаревшая команда | 0.203 с | `STALE_CMD` | да |
| падение контроллера | 0.153 с | `STALE_CMD` | нет (ожидаемо) |
| повреждённая модель | — | `classical fallback` | да |
| остановка `/clock` | **не обнаружена** | нет нового `halt` | нет |

Первые три получены автоматическим инжектором, последние два — скриптом
`tools/check_manual_faults.sh`. Заморозка часов — дефект safety (G4): `/cmd_vel` остаётся
`0.4999`, робот не переводится в ноль.

## 7. Анализ системных ошибок

1. **Расхождение локализации в первой конфигурации** (~4 м). Причина найдена: карта склада
   закреплена за стартом робота, `map(0,0) = Webots(-8,0)`, а стенд подавал `initial_x=-8`.
   После перехода на `warehouse_localization.launch.py` (initial 0,0, map_server) и опущенного
   лидара успешный эпизод стал возможен. Остаточная проблема — эпизодическая остановка safety:
   требуется разбор с G1/G4, пример сохранён (`docs/results/c0_s1_timeout.csv`).
2. **Frame скана `lidar_link`** вместо `base_link` по контракту. Safety обходит это через TF,
   но потребители, ожидающие `base_link`, ломаются. Владелец — G1.
3. **Частота `/localization/pose` 41 Гц** вместо номинальных 10 — потребители не должны
   полагаться на точные частоты, но контракт требует зафиксировать режим. Владелец — G1.
4. **Заморозка `/clock` не обнаруживается safety** — нарушение требования «зависший `/clock`
   не должен скрывать отказ». Владелец — G4.
5. **Нет recovery у миссии**: остановка safety превращается в зависание до таймаута. Владелец — G5.
6. **Восприятие под нагрузкой** теряет пол и кадры (`floor not found`, `invalid or stale
   RGB-D timestamp`). Владелец — G2.
7. **Нестабильность C0**: 1 успех из 2 запусков; второй останавливается `COLLISION_RISK` и не
   восстанавливается. Пример: `docs/results/c0_s1_timeout.csv`.

## 8. Достоверность метрик

- Агрегатор C++ пересчитывает таблицу из сырых CSV; для серии 20 эпизодов пересчёт совпал
  (20/20, CI 0.84–1.00, mean/p95).
- Неудачные эпизоды не удаляются: в CSV есть terminal reason, `placeholder_components` и
  `measured_run`.
- Измеряемые прогоны с заглушками запрещены: `measured_run:=true` даёт FAIL аудита.
- Доверительные интервалы — Wilson для долей, p95 по эпизодам; n указан в таблицах.
- 560 системных прогонов и 50 испытаний отказов **не выполнены**: нет G4-узла и стабильной
  локализации G1. В матрице это «не проверено», а не «пройдено».

## 9. Ограничения

- Один человек в G6; нет второго ревьюера.
- C4/C6 недоступны без ROS-узла G4; C5 использует заглушку миссии.
- Сброс — перезапуск контейнеров, не in-process reset.
- Заморозка часов не закрыта; четыре из пяти отказов закрыты.
- Нет финального тега: ветка `g6/integration` готова к PR в `main`.
- CI-прогон G6 не приложен (workflow существует, но run не снят).

## 10. Воспроизведение

```bash
git clone git@github.com:capstone-warehouse-2026/autonomous-robotics-masters-capstone-cpp-ru.git
cd autonomous-robotics-masters-capstone-cpp-ru
git checkout g6/integration
./scripts/setup_host.sh
make build && make test

# терминал 1
make sim-gui
# терминал 2
make shell
ros2 launch capstone_bringup system.launch.py config:=C0 episode_id:=g6-001
ros2 run capstone_integration graph_audit --ros-args -p json_path:=/workspace/results/g6-001/audit.json
```

Серия и отказы:

```bash
ros2_ws/src/capstone_integration/tools/run_series.sh 20 results/series20
ros2_ws/src/capstone_integration/tools/run_faults.sh 1 results
ros2_ws/src/capstone_integration/tools/check_manual_faults.sh results
ros2 run capstone_integration benchmark_aggregate /workspace/results/series20
```

## 11. Личный вклад

Вся работа G6 выполнена Волковым Андреем: слияние веток G1/G2/G3/G5, стенд запуска, узел
готовности, профили C0–C6, аудит контрактов, серия и агрегатор, стенд отказов, документы и
матрица приёмки. Коммиты и артефакты — в [записи вклада](contributions/volkov.md).

## 12. Самооценка G6 (черновик)

| Критерий | Максимум | Черновик | Обоснование |
|---|---:|---:|---|
| Архитектура соединений и матрица требований | 3 | 3 | схема, контракты, матрица 22 строк |
| Воспроизводимая сборка, запуск, жизненный цикл | 5 | 4 | сборка/запуск/готовность/CSV; нет in-process reset |
| Автоматизация C0–C6, интерфейсов и отказов | 5 | 3 | профили и аудит есть; C4/C6 без G4, 4/5 отказов |
| Полнота экспериментов и анализ ошибок | 6 | 2 | 20 эпизодов вместо 560; 6 ошибок разобраны |
| Код, Git, Docker, CI | 3 | 2 | тесты и Docker; CI-run не приложен |
| Отчёт и защита | 3 | 2 | отчёт и матрица; защита впереди |
| **Итого** | **25** | **16** | ограничено готовностью G1/G4/G5 |
