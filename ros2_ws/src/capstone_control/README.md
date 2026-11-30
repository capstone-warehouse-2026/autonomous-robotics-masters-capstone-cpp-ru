# `capstone_control` — G4: локальное управление

Сокращения раскрыты при первом употреблении; [полный словарь терминов](../../../docs/GLOSSARY.md).

Задание: [projects/04_control.md](../../../projects/04_control.md), контракты сообщений: [docs/INTERFACES.md](../../../docs/INTERFACES.md), поведение action `FollowPath`: [ADR 0004](../../../docs/adr/0004-g4-follow-path.md).

Пакет реализует локальное управление роботом по заданному пути. Узел предоставляет action server `FollowPath`, получает состояние робота и локальную карту препятствий, вызывает выбранный контроллер и публикует необработанную команду скорости. Метод выбирается параметром `method`: `classical` — MPC (Model Predictive Control, управление с прогнозирующей моделью), `learned` — PPO (Proximal Policy Optimization, обучение политики с ограничением обновлений). Оба контроллера используют общий интерфейс и общий `CommandLimiter`.

Узел публикует команды в `/control/cmd_vel_raw`, а не непосредственно в `/cmd_vel`. Итоговое разрешение движения и независимые проверки безопасности выполняет [`capstone_safety`](../capstone_safety/README.md); safety monitor является единственным штатным publisher `/cmd_vel`.

## Интерфейс ROS 2

| Направление | Имя | Тип | Назначение |
|---|---|---|---|
| Action server | `/control/follow_path` | `nav2_msgs/action/FollowPath` | принять путь в `map`, отслеживать его и вернуть результат |
| Вход | `/state/odom` | `nav_msgs/msg/Odometry` | измеренная линейная и угловая скорость |
| Вход | `/perception/obstacles` | `nav_msgs/msg/OccupancyGrid` | локальная карта занятости; занятые клетки преобразуются в точки в `base_link` |
| TF | `map → base_link` | `tf2` | текущая поза робота в глобальной системе координат |
| Выход | `/control/cmd_vel_raw` | `geometry_msgs/msg/TwistStamped` | целевая команда до независимого safety monitor |
| Выход | `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | состояние узла, выбранный метод, счётчики и последняя причина |

Параметры топиков и систем координат можно переопределить параметрами узла. По умолчанию используются `global_frame=map`, `base_frame=base_link`, `/state/odom`, `/perception/obstacles` и `/control/cmd_vel_raw`. Узел работает с частотой 20 Гц.

## Как устроен цикл управления

1. Action server проверяет, что путь непустой, задан в `map`, содержит конечные координаты и корректные ориентации, а расстояние между соседними точками не превышает `max_path_gap`.
2. При принятии новой цели предыдущая активная цель прерывается (preemption); поддерживаются cancel и feedback.
3. Узел проверяет актуальность одометрии и карты препятствий, получает актуальный TF и формирует общий `ControlInput`.
4. Выбранный контроллер вычисляет целевую команду. Если результат отсутствует, содержит нечисловые значения или контроллер выбрасывает исключение, команда не передаётся как допустимое управление.
5. Общий `CommandLimiter` ограничивает скорость и ускорение независимо от выбранного метода.
6. Команда публикуется в `/control/cmd_vel_raw`; результат достижения цели определяется по допускам `GoalChecker`. Прогресс дополнительно контролируется `ProgressChecker`.

Ошибки входных данных, TF и контроллера отражаются в `/diagnostics`. По умолчанию после трёх последовательных циклов без допустимой команды активная цель завершается с `NO_VALID_CONTROL`. Среди диагностических причин есть `WAIT_ODOM`, `WAIT_PERCEPTION`, `STALE_ODOM`, `STALE_PERCEPTION`, `TF_ERROR`, `CONTROLLER_EXCEPTION` и `NO_VALID_CONTROL`.

## Контроллеры и общие ограничения

Оба метода реализуют интерфейс `Controller` и получают одинаковый `ControlInput`: позу робота, измеренную скорость, `PathTracker` и точки препятствий в `base_link`. Контроллер не получает ground truth или будущие положения препятствий.

- **MPC (`method:=classical`)** — метод A задания; реализация находится в `mpc_controller.*`.
- **PPO (`method:=learned`)** — метод B; C++-инференс ONNX Runtime находится в `ppo_controller.*`, построение 61-мерного наблюдения — в `ppo_observation.*`. Модель по умолчанию загружается из `models/ppo_policy.onnx`; путь можно переопределить `model_path`.
- **Pure pursuit** — отдельная реализация классического контроллера и тестовый/вспомогательный компонент; параметр `classical` выбирает MPC.
- **`CommandLimiter`** — общий для методов предел скорости 0.5 м/с вперёд, запрет заднего хода, предел угловой скорости 1.0 рад/с, линейное ускорение 0.5 м/с², торможение 1.0 м/с² и угловое ускорение 2.0 рад/с².

`CommandLimiter` обеспечивает одинаковые ограничения исполнительной команды, но не является safety-функцией. Проверка свежести скана, тормозного пути и риска столкновения выполняется отдельно в `capstone_safety`.

## Структура пакета

| Файл/каталог | Назначение |
|---|---|
| `include/capstone_control/geometry.hpp` | типы `Pose2D`, `Point2D`, `Command`, `Path` и геометрические функции |
| `path_tracker.*` | проверка пути, проекция позы на путь и точки впереди робота |
| `controller.hpp` | общий `ControlInput` и интерфейс `Controller` |
| `mpc_controller.*` | метод A — MPC |
| `ppo_controller.*`, `ppo_observation.*` | метод B — ONNX-инференс и подготовка наблюдения |
| `pure_pursuit_controller.*` | дополнительный классический контроллер |
| `command_limiter.*` | общие ограничения скорости и ускорения |
| `checkers.*` | проверка достижения цели и отсутствия прогресса |
| `control_node.*`, `main.cpp` | ROS 2 action server, подписки, публикация и диагностика |
| `models/` | ONNX-модель PPO и JSON-манифест |
| `test/` | модульные, интеграционные, closed-loop и golden-тесты |

## Сборка, тесты и запуск

Из корня репозитория:

```bash
make build PKG=capstone_control
make test PKG=capstone_control
make shell
```

В контейнере разработки узел запускается так:

```bash
ros2 run capstone_control control_node --ros-args -p method:=classical
# или
ros2 run capstone_control control_node --ros-args -p method:=learned
```

Для PPO при необходимости укажите собственный путь к ONNX-файлу:

```bash
ros2 run capstone_control control_node --ros-args \
  -p method:=learned \
  -p model_path:=/absolute/path/to/ppo_policy.onnx
```

Для работы узла должны быть доступны `/state/odom`, `/perception/obstacles` и TF `map → base_link`. Для штатного движения также должны быть запущены `capstone_safety` и downstream-компонент, принимающий `/cmd_vel`.

## Тесты

```bash
make test PKG=capstone_control
```

Набор включает:

- тесты `PathTracker`, `CommandLimiter`, checkers и pure pursuit;
- closed-loop тесты контроллера на прямой, дуге, повороте и при изменении коэффициента исполнения;
- тесты оптимизации и ограничений MPC;
- тесты построения PPO-наблюдения;
- golden-тесты PPO: сравнение подготовленного наблюдения и выхода C++/ONNX с эталонными данными;
- ROS 2-тесты action server и поведения узла.

Golden-тесты подтверждают согласованность контракта и вычислений модели на фиксированных входах. Они не заменяют сбор метрик полного C++/ROS 2 цикла в симуляции.

## Зависимости

Зависимости ROS 2 перечисляются в `package.xml` и подключаются через `find_package(...)` в `CMakeLists.txt`. ONNX Runtime для PPO предоставляется образом разработки проекта (`docker/Dockerfile`) и подключается через `find_package(onnxruntime REQUIRED)`; это не отдельный rosdep-пакет в текущей конфигурации.
