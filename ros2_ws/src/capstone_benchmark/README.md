# G5: воспроизводимые эксперименты на C++

`dispatch_benchmark` выполняет изолированные табличные эпизоды с тем же C++ кодом
очереди, observation, маски, EDD и DQN, который использует ROS-узел. Это сравнение
диспетчеризации, не измерение поведения полного робота. Таблицы `train`, `validation`,
`test` разделены в `ml/mission/scenarios`. Тест содержит пять семейств ×20 эпизодов.

```bash
make build PKG=capstone_benchmark
make test PKG=capstone_benchmark
make shell
ros2 run capstone_benchmark dispatch_benchmark \
  --scenarios /workspace/ml/mission/scenarios/test \
  --output /workspace/results/g5/example \
  --model seed0=/workspace/ros2_ws/src/capstone_mission/models/dqn_seed_0.json \
  --ablation ablation0=/workspace/ros2_ws/src/capstone_mission/models/dqn_no_congestion_seed_0.json \
  --commit YOUR_COMMIT_SHA
ros2 run capstone_benchmark aggregate_dispatch \
  /workspace/results/g5/example/metrics.csv /workspace/results/g5/example/summary.csv
```

Повторите `--model`/`--ablation` для всех трёх training seeds. Классический метод
всегда добавляется один раз. Существующий каталог с `metrics.csv` не перезаписывается.
Модель загружается до эпизода; некорректная модель приводит к явному fallback,
его причина сохраняется в manifest, количество — в metrics.

Выход: `metrics.csv`, `events.csv`, `manifest.yaml`, копии сценариев. Manifest
содержит SHA256 моделей/сценариев, seed, split, compiler и переданный commit.
Доставки в срок делятся на **все поступившие** заявки; unfinished включает failed.
При нуле доставок расстояние/доставку и tardiness записываются как `NA`. Расстояние
считается по реально пройденной части табличного маршрута. Блокировка даёт две
попытки по секунде, затем failed. Отказ после получения груза запрещает следующую
доставку; поступившие до горизонта заявки остаются в знаменателе.

Библиотеки добавляются строкой `<depend>ключ</depend>` в `package.xml` и `find_package(...)` в `CMakeLists.txt`. Ключ — это имя пакета ROS (Robot Operating System — программная платформа для робототехники), например `sensor_msgs` или `cv_bridge`, либо ключ [rosdep](https://github.com/ros/rosdistro/blob/master/rosdep/base.yaml), например `libopencv-dev` или `eigen`. Следующий `make build` сам пересоберёт образ разработки с новой зависимостью. Если библиотеки нет в rosdep (например, ONNX (Open Neural Network Exchange — открытый формат обмена моделями нейронных сетей) Runtime), создайте issue с меткой `infra`.

### G1 offline evaluation of one episode (C++)

After colcon build --packages-select capstone_benchmark in Jazzy Docker:

~~~bash
ros2 run capstone_benchmark g1_trajectory_eval INPUT.csv METRICS.json PAIRED.csv START_NS
~~~

Input header: stream,sim_stamp_ns,frame_id,x_m,y_m,yaw_rad. Each of truth (independent ground truth) and map (G1 global estimate) must be explicitly in the same map frame; optional wheel and fused streams are in odom. One CSV = one episode. Provide finite planar poses, increasing unique integer simulation timestamps in nanoseconds per stream, and explicit evaluation start. Existing live smoke raw CSV validates frames in its recorder but omits the frame column; use --legacy-smoke explicitly only for that recording path. Future captures should contain frame_id.

Primary ATE/p95/yaw use common-map coordinates with no spatial fit. Match at estimate timestamps via exact or bracketed independent truth, linear XY and shortest-arc yaw; no extrapolation or time shift. Maximum bracket 40 ms (50 Hz GT, permits one missing sample). Per-stream exact/interpolated/outside/gap counts and paired poses are saved. p95 is nearest rank. 1 s RPE uses relative SE(2) increments evaluated at exactly t+1 s, with bounded interpolation on paired trajectories; may differ from the prior diagnostic's next-sample convention. Loss is >0.5 m or >15 degrees continuously observed for strictly >1 s; gaps >40 ms break continuity, and a loss cut short by a gap or end is right-censored. Odometry and first-pose-aligned baselines are supplemental.

To verify on Apparat with the already cached Jazzy image, no network and no simulator:

~~~bash
bash ~/Baumanka/Mobile_robots/HW1-official-downloads/test-hw1-cpp-evaluator.sh
~~~

The wrapper builds and tests in Docker, reprocesses the existing 17.864 s-start trace, preserves and hashes the original files. This evaluator is not the full benchmark collector/runner, aggregate report, NEES/NIS or method A/B.

### Offline G1 episode batch (C++)

In the Jazzy image: ros2 run capstone_benchmark g1_batch_eval MATRIX.csv NEW_OUTPUT_DIR ANALYSIS_SEED

Matrix is a simple unquoted CSV manifest, one planned row per (episode, method):

~~~text
episode_id,method,scenario_id,layout_id,scenario_seed,training_seed,evidence,input_id,terminal,start_ns,format,trace_sha256,trace_path
~~~

Methods A/B denote saved estimator outputs; use fixture only for synthetic validation. Evidence is smoke, fixture or test; no grouping across these strata. input_id is the SHA-256 of the replay input (sensor bag/file bundle manifest); trace_sha256 is the SHA-256 of the CSV being scored; verify actual byte hashes in the launcher. Pure synthetic fixtures and the legacy smoke may use a trace hash as a placeholder input identifier, not as evidence of shared sensor replay. Terminal is ready, missing, timeout or crash. A ready row needs a relative path to the trajectory and framed or legacy_smoke input; formal test rows require frame IDs and training seed for B. Use na for non-trained runs. One fixed training seed per B matrix; analyze additional training seeds separately. Predeclare episode IDs, scenario/layout and seeds. Indicate absent expected methods as planned missing rows where possible. Scope is processing previously saved trajectories; this does not run either estimator or launch simulation.

Outputs: copied matrix, batch manifest, episodes.csv (failures have blank metrics), aggregates.csv (episode-level mean, median, sample SD and eligible bootstrap mean CI), paired.csv (test-only A/B pair ledger + mean difference/CI). Pairing checks same episode, scenario, layout, scenario seed, input ID, start time and identical independent ground-truth stream. Repeated inputs are not independent. Test CIs require completed groups with at least 20 samples and two layouts; paired CIs use 10,000 fixed-seed bootstrap resamples over paired episode differences. These eligibility guards are necessary but not sufficient for official acceptance (disjoint data splits, predeclared coverage, fault cases, model hashes and full experiment manifest still required). Single-group smoke and synthetic fixture never produce CIs. Exit 2 means some planned rows unscored; exit 1 means malformed input or output error.

On Apparat run bash ~/Baumanka/Mobile_robots/HW1-official-downloads/test-hw1-cpp-batch.sh using the cached Jazzy image. It builds + tests with networking disabled, then scores one real nominal smoke and two explicitly numerical fixture rows plus a declared missing fixture; no real method B is simulated or claimed.
Агрегатор проверяет schema, дубли и полноту пар внутри семейства. Единица анализа —
эпизод; CI95 и парные differences к EDD считаются bootstrap 10000 выборок, seed2026.
Training seeds выводятся отдельно и не выдаются за дополнительные независимые эпизоды.

`benchmark_runner_node` — ROS-супервизор отдельного эпизода:
reset симулятора → reset миссии → свежие clock/odom → start → terminal или отмена.
Он работает с `mission/start`, `mission/reset`, `mission/cancel` и `/mission/status`;
параметр `simulation_reset_service` позволяет заменить отладочный `debug/reset`.
Миссию необходимо запускать с `autostart:=false`. Включение runner:

```bash
ros2 run capstone_benchmark benchmark_runner_node --ros-args \
  -p run_episode:=true -p output_directory:=/tmp/g5-run-unique \
  -p use_sim_time:=true -p horizon:=300.0
```

Runner сохраняет `episode.yaml`: причина завершения, simulation duration,
наблюдённое расстояние, commit и явно указанная область проверки. Отсутствие входов,
замершие часы и timeout приводят к отмене; принятие запроса отмены не считается её
завершением. Итоговые delivery metrics пересчитывает C++ `mission_metrics` из журнала миссии
и manifest; табличный runner отдельно выполняет расчёт для изолированной среды. Общая серия C0–C6
требует готовых компонентов остальных групп и не подменяется отладочным стендом.

Для отладочного стенда есть единая команда, которая также вычисляет delivery
metrics, останавливает все процессы и возвращает ненулевой exit code при отказе:

```bash
ros2 launch capstone_benchmark debug_episode.launch.py \
  output:=/tmp/g5-unique-run method:=classical domain_id:=175
```

После runner C++ `mission_metrics` проверяет соответствие episode ID, известность
заявок и порядок `selected → picked → delivered`, затем считает metrics по ledger
и исходному manifest. Отдельный пересчёт:

```bash
ros2 run capstone_benchmark mission_metrics scenario.yaml events.csv episode.yaml metrics.csv
```

Агрегатор полной табличной серии требует пять семейств ×20 эпизодов для каждого
метода и сохраняет дополнительный `summary_all_metrics.csv` с доверительными
интервалами всех числовых метрик. Неопределённые значения `NA` исключаются явно,
числа валидных и парных наблюдений сохраняются.
