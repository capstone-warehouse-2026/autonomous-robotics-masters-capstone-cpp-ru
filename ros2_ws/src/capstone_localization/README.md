# G1 localization (ROS 2 Jazzy / Docker)

Implemented: SE(2) wheel/IMU prediction, point-to-plane scan-to-occupancy-map matching,
NIS gating, Joseph covariance correction, classical covariance and versioned learned
covariance inference with a fixed fallback. No ground-truth input is subscribed.

## Build and test without a simulator

For the course target (Ubuntu 24.04 / Jazzy in Docker), run from the repository
root:

```bash
make test PKG=capstone_localization
bash integration/g1_v1/course_smoke.sh real
```

The following native Humble commands are historical/local diagnostics only,
not the course validation path. Do not reuse Humble build products in Jazzy.

```bash
source /opt/ros/humble/setup.bash
MAKEFLAGS=-j1 colcon build --base-paths ros2_ws/src --packages-select capstone_localization --executor sequential
ROS_DOMAIN_ID=173 colcon test --packages-select capstone_localization --executor sequential
colcon test-result --verbose
source install/setup.bash
ros2 run capstone_localization localization_node --ros-args -p use_sim_time:=true -p method:=classical
```

The working directory for these commands is the repository root. The node uses
`/sensors/wheel_odom`, `/sensors/imu`, `/sensors/scan`, and a transient-local `/map`
whose frame must be `map`. Outputs: `/state/odom` (odom frame),
`/localization/pose` (map frame), `/diagnostics`, and exactly the TF edges
`map -> odom -> base_link`. Disable other publishers of those two TF edges.
The supplied simulation IMU is aligned with base_link; arbitrary rotated IMUs are
not supported yet. LiDAR points are transformed using the timestamped sensor TF.

Parameters: `method` (`classical` or `learned`), `initial_x/y/yaw`,
`wheel_timeout` (0.3 s), `imu_timeout` (0.1 s), `model_path`,
`covariance_scale` (finite and positive, default 1.0). Set `covariance_scale`
to the frozen `classical_scale` selected during validation to match replay:
it scales the fixed covariance used by A and by B's fallback. Both methods
retain the same covariance bounds.
IMU is only used when not in the future and fresh; otherwise wheel yaw is used.
Duplicate/out-of-order wheel data is rejected. Clock rewind over 0.5 s resets the
filter; missing wheel intervals inflate uncertainty but do not invent motion.
Scans must be within 50 ms of the current wheel estimate; older/future/duplicate
scans are rejected rather than incorrectly applied to a different pose. There is
no delayed-state replay or scan deskew yet. Odometry and TF retain each accepted
wheel tick (nominally 50 Hz); `/localization/pose` is published at 100 ms
wheel-stamp intervals (nominally 10 Hz), including the first tick immediately.
A time rewind starts a fresh pose-publication schedule. Corrections appear in
TF at the next wheel tick and in map pose at its next scheduled publication.

## Learned covariance format

ASCII `G1_MLP_V1` followed by exactly 91 finite floats. An 8-unit tanh hidden layer
stores 7 weights then bias per unit; 3 outputs store 8 weights then bias each.
Inputs, in order: match RMS, inlier fraction, inlier count, geometry ratio,
translation innovation norm, absolute yaw innovation, previous accepted innovation
norm. Outputs use stable softplus and bounds [1e-5,1] m² for x/y and [1e-5,.25]
rad² for yaw. No feature normalization is implicit. Missing/invalid models or
nonfinite inference use fixed covariance, with visible diagnostics.

## Current integration status

The combined checkout includes the frozen warehouse map and launch below,
`localization_replay`, the C++ `localization_metrics` evaluator, training/export
tools, and recorded A/B experiment provenance. See the current
[integration and verification notes](../../../docs/G1_INTEGRATION.md) and
[G1 reproduction guide](../../../ml/localization/g1_course_submission.md).

The external dataset archive, trained submission weights and PDF report were
obtained from [the G1 source release](https://github.com/maximiliankazakov/Mobile-robot/releases/tag/g1-hw1-webots-v1)
and their checksums verified. They remain outside Git: downloaded archives and
report are under `.cache/g1-validation/artifacts`, and the extracted dataset is
under `.cache/g1-validation/dataset/bundle` (including `models/B/model.txt`).

On Ubuntu 24.04 / ROS 2 Jazzy in Docker, all 21 package tests, 13 data-tool tests
and six demo regression tests passed. Fresh replay of all 100 paired episodes
produced 420 method/variant predictions; all 8,316 compared stable numerical
metrics matched the archived estimates exactly. Machine-dependent timing was
excluded from that comparison. Training was repeated and numerical model parity
checked. Logs, replay results and verification summaries are retained under
`.cache/g1-validation`; see the integration notes for details.

Both methods also passed the live shared warehouse ROS/Webots contract check:
all sensor streams, map, six TF edges, valid covariance and accepted LiDAR
corrections; the learned method used its model without fallback. Map pose is
published at 10 Hz while odometry and TF retain 50 Hz. The separate moving demo
completed both waypoints and stopped. Full team missions with G2–G5 remain a
separate acceptance task. The learned fallback and synthetic tests are not
evidence of a learned-method improvement.

Run at most one Webots scene on this host and check for an existing scene before
launching. The course validation target remains Ubuntu 24.04 / ROS 2 Jazzy in Docker.

## Фиксированная карта для интеграции G3–G5

Из корня репозитория соберите пакет: `make build PKG=capstone_localization`.
Запустите `make sim` или `make sim-gui`, затем в другом терминале —
`make g1-localization`. Эта команда активирует сервер сохранённой карты
и запускает классический G1. SLAM в этом режиме не нужен. Старт робота
в карте — `(0, 0, 0)`, соответствующий старту `(-8, 0)` в Webots.
В RViz выберите Fixed Frame `map` и добавьте слой Map для `/map`
с надёжной доставкой и Transient Local.

Для выбора A/B откройте `make shell` и перейдите в корень проекта
внутри контейнера. Для уже распакованного архива подготовьте пути и
зафиксированный на validation коэффициент:

```bash
cd /workspace
dataset="$PWD/.cache/g1-validation/dataset/bundle"
scale="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["classical_scale"])' "$dataset/inputs/index.json")"
```

Запускайте один метод за раз, остановив предыдущий G1 и его сервер карты:

```bash
# A: классическая ковариация с замороженной калибровкой.
ros2 launch capstone_localization warehouse_localization.launch.py \
  method:=classical covariance_scale:="$scale"

# B: обученная ковариация, та же калибровка резервного метода.
ros2 launch capstone_localization warehouse_localization.launch.py \
  method:=learned model_path:="$dataset/models/B/model.txt" covariance_scale:="$scale"
```

Без аргументов launch сохраняет прежнее поведение: `classical` и масштаб
`1.0`. Выбор B без корректного файла модели включает диагностируемый fallback;
для проверки обученного метода используйте указанный файл весов.

Для перестроения карты используйте отдельный сеанс SLAM: G1 запускается с
`publish_map_tf:=false`, а SLAM владеет `map → odom`. Не запускайте
этот режим одновременно с сервером фиксированной карты.
