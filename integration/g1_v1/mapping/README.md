# Аудит карты и событий замыкания контура G1

Это инструменты разработчика и оценщика. Они не подают геометрию мира или GT
в локализатор, SLAM либо контроллер и не запускают симулятор.
Целевая среда — Ubuntu 24.04 / ROS 2 Jazzy, C++17, в Docker.

В образе нужны `ros-jazzy-slam-toolbox`, `ros-jazzy-nav2-map-server`,
компилятор/CMake; для офлайн-аудита — Python 3, NumPy и PyYAML.
Например, из корня репозитория:

```bash
docker run --rm --network none -v "$PWD:/repo" --entrypoint bash \
  capstone-g1-mapping:local /repo/integration/g1_v1/mapping/build.sh
```

`map_nav_check MAP.yaml OUTPUT.json [GRID.int8]` читает карту настоящим
`nav2_map_server::loadMapFromFile` и сохраняет числа 0/100/−1. Не создаёт ROS-узел.
Внутри контейнера после `source /opt/ros/jazzy/setup.bash`:

```bash
.cache/g1-mapping-tools/build/map_nav_check \
  ros2_ws/src/capstone_localization/maps/warehouse-map.yaml \
  .cache/map-counts.json .cache/map-grid.int8
python3 integration/g1_v1/mapping/audit_map.py \
  --map ros2_ws/src/capstone_localization/maps/warehouse-map.yaml \
  --world simulation/worlds/warehouse.wbt \
  --mapio-grid .cache/map-grid.int8 --output .cache/map-audit.json
```

Аудит сравнивает весь массив MapIO с контрактом PGM: 254→0, 0→100, 205→−1.
Он проверяет свободность и связность шести станций при блокировке unknown и
инфляции 0,272+0,35=0,622 м. Это офлайн-проверка входа G3, не выполнение
action-сервера G3. Геометрия мира используется только для отдельного знаменателя
покрытия: доступные позиции центра робота, связанные со стартом после той же
инфляции. Этот знаменатель не уменьшается от неизвестных участков карты.
Прямоугольные XY-проекции объектов консервативны; результат не доказывает
наблюдение каждой закрытой поверхности. Преобразование по умолчанию —
`map_from_world=[8,0,0]`, соответствующее старту world `(-8,0,0)`.
Для другого старта его нужно явно передать через `--map-from-world`.
`bash integration/g1_v1/mapping/check_saved_map.sh` после сборки запускает эту
проверку как regression фиксированной карты и требует доступности всех шести
станций. Все команды исполняются в Docker; никаких ROS-издателей они не создают.

`graph_audit INPUT.posegraph OUTPUT.json` читает сериализованный граф Karto.
Непоследовательные рёбра означают принятые нелокальные ограничения;
их также добавляет `LinkNearChains`, поэтому они не доказывают событие
`TryCloseLoop`.

Для сохранения живой карты после остановки движения используйте явный топик:

```bash
bash integration/g1_v1/mapping/save_live_map.sh /viewer/slam-final /mapping/map
```

Команду запускают в том же изолированном DDS-графе, где работает SLAM;
она читает `/mapping/map` с transient-local QoS и сохраняет PGM/YAML с
`free_thresh: 0.196`. Встроенный `/slam_toolbox/save_map` Jazzy запускает
дочерний `map_saver_cli` без remap родителя. При SLAM `/map:=/mapping/map`
тот подписывается на пустой `/map`, пишет `Failed to spin map subscription`
и возвращает result 255. Его default free threshold 0.25 также теряет unknown
при повторной загрузке, поэтому helper всегда передаёт topic и оба порога.
Это отдельное сохранение OccupancyGrid; сериализованный граф сохраняется
сервисом `/slam_toolbox/serialize_map`.

`slam_with_loop_events.sh` наблюдает реальные вызовы
`karto::Mapper::FireEndLoopClosure` через `LD_PRELOAD`, вызывает исходный
метод без изменений и пишет отдельный CSV и строку `G1_KARTO_LOOP_CLOSED`
в stderr. Wrapper применяют **только к процессу SLAM**, до его запуска:

```bash
G1_LOOP_EVENT_CSV=/output/loop-closures.csv \
  bash integration/g1_v1/mapping/slam_with_loop_events.sh \
  ros2 run slam_toolbox async_slam_toolbox_node --ros-args --params-file PARAMS.yaml
```

Требуется свежий путь CSV для каждого эпизода. CSV содержит wall time, PID и
номер фактического события; ROS stamp в нём нет. Инструментация привязана к
`ros-jazzy-slam-toolbox 2.8.5-1noble.20261105.115130`, SHA-256 библиотеки
`2dc90eac74ae212874958ba45caa94b843066a67247ca05d5206dec9a7785fc8`.
При другой библиотеке wrapper завершится с ошибкой: после обновления нужны
пересборка и проверка, что `TryCloseLoop` вызывает метод через PLT.
Сам факт отсутствия событий не означает неисправность SLAM.
Hook использует только стандартную библиотеку C++ и `libdl`, поэтому его
можно предварительно загрузить и в Python launcher команды `ros2 run`.
Проверяйте обе ступени: `LD_PRELOAD=... python3 -c 'pass'`, затем отдельный
нативный synthetic selftest. Проверка только нативного бинарника пропустит
ошибку неразрешённого Karto RTTI при старте Python.

`hook_selftest` **намеренно вызывает метод синтетически**. Его можно применять
только для проверки перехвата, в отдельном файле с пометкой synthetic; никогда
не включайте его CSV в доказательство живого замыкания контура. Офлайн-загрузка
графа также не создаёт доказательства живого события.

Замороженные настройки отдельного проезда для построения карты:
[warehouse-tour](warehouse-tour/README.md). Это маршрут демонстрации,
а не тестовый датасет или зачётный A/B.

`tf_gid_audit OUTPUT.json` наблюдает `/tf` пять секунд после одной секунды
обнаружения DDS и устанавливает владельца каждого фактически полученного
звена TF. Он также записывает обнаруженных издателей `/clock`, `/cmd_vel`
и подписчиков `/evaluation/ground_truth`. Это отдельный читающий узел;
он не публикует TF, команды движения или GT и не запускает сцену.

Целевая реализация RMW — `rmw_cyclonedds_cpp`; проверены версии 2.2.4 и
Cyclone DDS 0.10.5. В этой версии `MessageInfo.publisher_gid` содержит
publication instance handle, а `get_publishers_info_by_topic` возвращает
DDS GUID. Инструмент сопоставляет handle с GUID через публичный встроенный
reader `DCPSPublication`, затем с `endpoint_gid` ROS-графа. Он сохраняет
оба идентификатора и имя найденного узла. Приватные структуры RMW не читает.

Target включается явно, чтобы остальные офлайн-инструменты не требовали
Cyclone DDS development package. Сборка в Docker из корня checkout:

```bash
docker run --rm --network none -v "$PWD:/repo" --entrypoint bash \
  capstone-dev:local -c 'source /opt/ros/jazzy/setup.bash
    cmake -S /repo/integration/g1_v1/mapping \
      -B /repo/.cache/g1-tf-gid-audit/build -DCMAKE_BUILD_TYPE=Release \
      -DG1_BUILD_TF_GID_AUDIT=ON
    cmake --build /repo/.cache/g1-tf-gid-audit/build --target tf_gid_audit -j2'
```

Запуск выполняют **в уже работающем контейнере той же сцены**, с теми же
`ROS_DOMAIN_ID`, RMW, DDS-конфигурацией и сетью. Для демонстрационного
контейнера с checkout в `/workspace` и доступным для записи `/viewer`:

```bash
docker exec capstone-g1-viewer bash -c 'source /opt/ros/jazzy/setup.bash
  /workspace/.cache/g1-tf-gid-audit/build/tf_gid_audit \
    /viewer/performance/tf-gid-audit.json'
```

Выход 0 означает, что за окно наблюдения получены `map→odom` и
`odom→base_link`, у каждого ровно один отправитель и его GID сопоставлен
с издателем ROS-графа. Код 2 означает неполные или неоднозначные эти данные;
остальные поля графа проверяют по контракту отдельно. Несколько
зарегистрированных `/tf` endpoints сами по себе не доказывают конфликт:
часть broadcasters может не отправлять сообщения. Отсутствие конкурента
за пять секунд относится только к этому окну и не доказывает его отсутствие
во всём эпизоде. Поле `capture_wall_seconds` содержит фактическую длительность.

Запись source→G1→observer и подготовка общего окна живых CSV описаны в
[RUNTIME_TIMING.md](../RUNTIME_TIMING.md). Эти метрики не меняют статус
успеха или неуспеха построения карты.

`stop_recorders.py SESSION_DIR` корректно закрывает только две заранее
названные записи: `/g1_mapping_input_recorder` и
`/g1_mapping_evaluation_recorder`. Он вызывает их штатные сервисы
`rosbag2_interfaces/srv/Stop`, затем проверяет `metadata.yaml`, сигнатуры
начала/конца MCAP и полное чтение каждого сообщения через `SequentialReader`.
Числа сообщений должны совпасть с метаданными. Input bag обязан содержать
ровно `/clock`, `/tf_static`, `/sensors/wheel_odom`, `/sensors/imu`,
`/sensors/scan`, все непустые. GT находится в отдельном evaluation bag.
Только после успешного закрытия helper может послать TERM PID из
`recorder-pids.txt`, предварительно проверив командную строку и точное имя
recorder. Он не завершает сцену, контроллеры или другие процессы.

Для уже запущенных recorder можно заранее запустить ожидание отдельного флага
в том же контейнере. Domain заменяют фактическим значением своего эпизода:

```bash
docker exec -d capstone-g1-viewer bash -c 'source /opt/ros/jazzy/setup.bash
  exec python3 /workspace/integration/g1_v1/mapping/stop_recorders.py \
    /viewer --expected-domain 218 --wait-for-request'
```

Helper создаёт `recorder-closer-ready`, когда оба сервиса найдены. После
завершения движения `touch /viewer/recorders-stop.request` в этом контейнере
запускает закрытие; результат — `recorder-stop-result.json` и
`recorders-closed.ok`. При запуске без `--wait-for-request` закрытие начинается
сразу. `--expected-domain` отклоняет несовпадение окружения до вызова сервиса.
Проверить уже закрытые bags без ROS-вызовов/сигналов можно с `--validate-only`;
helper запишет `recorder-validation-result.json` и текст `bags/*-info.txt`.

Фоновые запуски `ros2 bag record` из Bash могут наследовать ignored SIGINT:
тогда `kill -INT` не закрывает запись и `metadata.yaml` не появляется. В новых
launcher используют `env --default-signal=INT,QUIT ros2 bag record ...` и
штатный Stop service. Наличие растущего `.mcap` само по себе не доказывает,
что запись корректно завершена. Для больших bags полная проверка чтения
занимает время; файл успешного закрытия появляется только после неё.
