# Проверка обязательных сценариев G5

Основное сравнение задания — EDD и DQN внутри одного дерева поведения.
Hungarian и трёхроботный CBS — отдельное расширение. Этот каталог запускает
изолированную часть проверки; физическая серия описана ниже отдельно.

## Сценарии

Используются существующие замороженные JSON из
[`ml/mission/scenarios/test`](../../ml/mission/scenarios/test). Их не генерируют
заново перед test и не подбирают по результатам. Генератор для обучения —
[`ml/mission/env.py`](../../ml/mission/env.py).

| Семейство | Воздействие | Что проверяем | Пример |
|---|---|---|---|
| `low` | 5 заявок, без congestion | Доставка без лишнего ожидания | `low_2000.json` |
| `high` | 12 заявок, congestion 1–1,6 | Перегруженная очередь, overflow и сроки | `high_2000.json` |
| `bottleneck` | Замедление между группами станций в 2,5 раза | Выбор с учётом узкого места | `bottleneck_2000.json` |
| `blocked` | Одна пара станций недоступна | Ограниченный retry, отказ с грузом, учёт unfinished | `blocked_2000.json` |
| `unequal` | Короткие и длинные окна deadlines | Порядок заявок с разной срочностью | `unequal_2000.json` |

В каждом семействе 20 эпизодов, seeds 2000–2019, две планировки по 10 эпизодов.
Горизонт 300 с; train/validation/test разделены по layout. Семь вариантов:
EDD, DQN seeds 0/1/2, переобученный DQN без congestion seeds 0/1/2.
Итог — 700 эпизодов. Неуспешная миссия сохраняется в результатах;
успешное выполнение всей проверки не означает 700 успешных доставок.

## Docker

Нужны Docker Engine и Compose v2. Общий `docker/Dockerfile` остаётся основой
полного робота. Для компонентного теста используется отдельный компактный
[`Dockerfile`](Dockerfile) на `ros:jazzy-ros-base`: исходники алгоритмов и
метрик берутся напрямую из production C++, без переписывания на Python.
Здесь не нужны Webots, ONNX Runtime, host networking или запущенные ROS-узлы.

Из корня репозитория:

```bash
make g5-acceptance-check
# Финальный запуск требует закоммиченного рабочего дерева.
make g5-acceptance G5_ACCEPTANCE_ARGS='--output results/g5-release-01'
```

Для разработки разрешён `--allow-dirty`; provenance явно запишет `dirty: true`.
Такой прогон нельзя подписывать как финальное воспроизведение чистой версии.
Существующий каталог результата отклоняется. Сборка образа выполняется перед
запуском, исходники запечатаны в образе. Контейнер работает без сети, с read-only
корнем и записью только в новый каталог `/output` и временный `/tmp`.

Прямой эквивалент доступен через `compose.g5.yml`, но оболочка дополнительно
передаёт commit, dirty state, image ID и UID/GID. Поэтому для сдачи используйте
`make g5-acceptance`, а не запуск Compose с незаполненными переменными.

Выходные файлы:

- `metrics.csv`, `events.csv`, `manifest.yaml` — первичные данные C++ runner;
- `summary.csv`, `summary_all_metrics.csv` — C++ bootstrap, 10 000 выборок;
- `provenance.json` — версия, dirty state, хеши исходников/моделей/сценариев/
  исполняемых файлов, image ID, CPU и время старта;
- `dependency-versions.txt` — пакеты контейнера;
- `benchmark-resources.txt`, `aggregate-resources.txt` — wall/CPU time и peak RSS
  каждого C++ процесса через GNU time; это память процесса, не только сети;
- `acceptance.json` — полнота 700 парных строк и контрольные суммы результатов;
- `exit-code.txt`, `benchmark.log`, `aggregate.log` — завершение и диагностика.

Python в этом каталоге проверяет входы, полноту и согласованность CSV, пишет
метаданные. Он не исполняет диспетчер и не рассчитывает итоговые метрики или CI.
Fallback в номинальной learned-серии считается ошибкой проверки. Тесты ошибок
модели выполняются отдельно и не смешиваются с nominal evaluation.

## Физическая проверка C0 и C5

Существующие `scripts/run_s1.sh`, `scripts/run_s1_series.py`, Docker-сервисы и
конфигурации G6 запускают общий склад. Повторный запуск тех же таблиц не проверит
физику: здесь нужны четыре семейства общей системы S1–S4 с неизменными G1–G4.

После подготовки полного стенда по корневому README и `make build`:

```bash
# Один парный эпизод для проверки запуска: сначала C0, затем C5.
python3 scripts/run_s1_series.py --families S1 --profiles C0 C5 \
  --episodes s1-original-01 --no-rviz --out results/g5-c0-c5-smoke

# Полное сравнение замены G5: 2 × 4 × 20 = 160 физических эпизодов.
make g5-closed-loop G5_CLOSED_LOOP_OUTPUT=results/g5-c0-c5-release-01
```

Это длительный последовательный запуск. Не запускайте вторую сцену поверх
активного Webots. Окно Webots остаётся открытым, RViz отключён для снижения
нагрузки; требуется X11/XWayland, как в существующих командах `scenario-*-gui`.
Полная общая матрица C0–C6 содержит 560 запусков и остаётся задачей интеграции G6.

Сводка G6 сейчас рассчитывает часть показателей в Python и сама указывает,
что clearance, component latency и safety interventions в неё не входят.
Для итоговой приёмки нужно передать журналы в согласованный C++ расчёт всех
обязательных метрик; наличие команды запуска не означает закрытие этого пункта.

## Проверка без Docker для разработки

```bash
cmake -S integration/g5_acceptance -B /tmp/g5-check -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/g5-check --parallel 2
ctest --test-dir /tmp/g5-check --output-on-failure
G5_ROOT="$PWD" G5_BIN=/tmp/g5-check G5_RUNTIME=native_development \
  G5_CODE_COMMIT="$(git rev-parse HEAD)" G5_CODE_DIRTY=true \
  bash integration/g5_acceptance/run.sh results/g5-native-check
```

Нужны CMake, C++17, yaml-cpp, OpenSSL, GoogleTest, GNU time и Python 3. Это компонентная
проверка текущих исходников, не ROS action-тест и не Docker-приёмка. Полные
ROS-тесты остаются в `make g5-test`.
