# Измерение времени G1

Целевая среда — Docker, Ubuntu 24.04 / ROS 2 Jazzy. Обработчики G1,
наблюдатель и расчёт метрик написаны на C++17. Python helper только копирует
данные и готовит окно по временным меткам; задержки и процентили считает
`localization_runtime_metrics`.

Узел G1 принимает необязательный приватный параметр
`performance_output:=/output/A.csv`. Пустое значение отключает запись.
CSV содержит длительность wheel/scan callbacks, исходные stamps, время
`now()` в ROS-часах, steady timestamps и причины принятия/отклонения.
Запись и форматирование CSV выполняются после измерения callback;
небольшие расходы самой инструментации входят в измерение.

Для Webots до запуска driver задают
`G1_SENSOR_PERFORMANCE_OUTPUT=/output/source.csv`. Плагин датчиков фиксирует
steady timestamp непосредственно перед публикацией wheel/scan, затем
записывает строку после `publish`. Каталог должен существовать и быть доступен
для записи. Без переменной окружения инструментирование выключено.

Наблюдатель запускают в той же изолированной DDS-сети и с sim time:

```bash
ros2 run capstone_localization localization_runtime_observer --ros-args \
  -r __node:=g1_runtime_observer_a -p use_sim_time:=true \
  -p pose_topic:=/g1/a/pose -p odom_topic:=/g1/a/odom \
  -p performance_output:=/output/A-observer.csv
```

Для B используют отдельный процесс/CSV и его выходные топики; defaults —
`/localization/pose` и `/state/odom`. Наблюдатель не публикует движение и не
подписывается на GT.

Агрегируют каждый метод отдельно с одним общим source CSV:

```bash
metrics="$(ros2 pkg prefix capstone_localization)/lib/capstone_localization/localization_runtime_metrics"
"$metrics" /output/source.csv /output/A.csv /output/A-observer.csv > /output/A.json
"$metrics" /output/source.csv /output/B.csv /output/B-observer.csv > /output/B.json
```

`one_host_paths` сопоставляет одинаковые source header stamps с последней
причинно предшествующей публикацией. `wheel_to_callback` и `scan_to_callback`
включают публикацию, доставку и очередь executor. `wheel_to_odom_receive` и
`wheel_to_pose_receive` дополнительно включают обработку G1 и получение
выхода наблюдателем. Для этого source, G1 и наблюдатель должны иметь общий
Linux `CLOCK_MONOTONIC` epoch: один kernel и совместимый time namespace.
Это измерение одного хоста; часы разных машин так сравнивать нельзя.

`source_age_sim_ms` вычисляется только в ROS-часах. Асинхронная доставка
`/clock` может давать отрицательные ages; значения сохраняются и не означают
отрицательную физическую задержку. `callback_budget_overruns`, source→output
`budget_overruns` и `wall_gaps_over_nominal_period` — разные показатели.
Последний зависит от темпа Webots и сохраняется даже при быстрой обработке.
Пропуски source stamps сами по себе не доказывают потерю DDS. Более редкий
pose output оставляет wheel source samples без pose намеренно: 10 против
50 Гц. При отсутствии source log `wheel_to_*_observed` измеряет лишь интервал
между двумя получениями у наблюдателя; `one_host_paths.available=false`.

Для снимка с живыми GUI используют новый каталог и заранее известное время
завершения/остановки движения. После ещё как минимум двух секунд sim time:

```bash
python3 integration/g1_v1/capture_runtime_window.py \
  /output/live-performance /output/NEW-capture "$metrics" \
  --completion-sim-ns 895000000000 --postroll-sim-ns 2000000000 \
  --episode-status failed --episode-note 'Stopped outside the route corridor'
```

Число `895000000000` — пример, его заменяют фактическим stamp своего эпизода.
Helper требует прохождения postroll всеми десятью потоками: source wheel/scan,
wheel/scan callbacks A/B, odom/pose receptions A/B. Общая граница — минимальный
последний source stamp этих потоков. От начала записи до границы сохраняются
все строки, включая неуспехи, fallback и простой, независимо от задержек.
Clock rewind отвергается: единый sim-time cutoff для нескольких эпох неоднозначен.

`raw/` содержит точные прочитанные байты, включая возможную неполную последнюю
строку; `raw-complete/` удаляет только неполный хвост. В `cut/` лежат данные до
общей границы и C++ JSON для каждого метода. Manifest хранит SHA-256, границы,
счётчики хвостов, partial bytes, классификацию raw unmatched stamps и проверку
неизменности бинарников до/после снимка. Независимые буферы живых процессов
дают разные хвосты raw CSV; это выделяется отдельно и не объявляется потерей.
Окно не доказывает отсутствие любых поздних DDS samples. Неполные и причинно
несопоставленные данные остаются в счётчиках. Статус timing capture не является
статусом карты, миссии или зачётного A/B.

Проверка helper на синтетических данных с настоящим C++ агрегатором:

```bash
python3 integration/g1_v1/test_capture_runtime_window.py "$metrics"
```

Для узкой проверки самих ROS-процессов без Webots существует
`profile_runtime.sh NEW_OUTPUT_DIR FROZEN_MODEL [WALL_SECONDS]`.
Это разработческая синтетическая фикстура, не зачётный эксперимент.
Аудит фактических отправителей TF описан в [mapping/README.md](mapping/README.md).

Для демонстрационного Webots `--mode=fast` можно до запуска driver задать
`G1_SIM_MAX_REALTIME_FACTOR=2.0`. Этот developer-only ограничитель в плагине
датчиков ожидает по `steady_clock` в начале каждого шага относительно
реального завершения предыдущего шага и разности sim stamps; rewind
начинает новую эпоху. Значение 0 или отсутствие
переменной оставляет обычное поведение. Периоды сообщений остаются 20/100 мс
sim time. После отставания следующие шаги не догоняют исходный wall anchor:
каждый создаёт новую deadline. Ограничитель не гарантирует точный темп под
нагрузкой или порядок доставки DDS. В manifest записывают mode, basicTimeStep и фактор;
реальный темп проверяют по source CSV. Сравнение wall cadence разных режимов
требует учёта этого ограничения, даже если callback/end-to-end budgets соблюдены.
