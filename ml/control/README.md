# `ml/control` — обучение метода B (G4): PPO

Сокращения раскрыты при первом употреблении; [полный словарь терминов](../../docs/GLOSSARY.md).

Этот каталог содержит офлайн-часть метода B: среду, обучение Proximal Policy Optimization (PPO — оптимизация политики с ограничением величины обновления), оценку и экспорт модели. Обучение выполняется на Python. Исполнение политики на роботе выполняется на C++ в [`capstone_control`](../../ros2_ws/src/capstone_control) через ONNX Runtime. Контракт задания: [projects/04_control.md](../../projects/04_control.md); общий интерфейс контроллеров и ограничение команд описаны в [ADR 0004](../../docs/adr/0004-g4-follow-path.md).

Политика получает тот же `ControlInput`, что и метод A (Model Predictive Control, MPC — управление с прогнозирующей моделью): позу робота, измеренную скорость, активный участок пути и препятствия в `base_link`. Ground truth, будущая траектория препятствий и скрытые параметры симуляции в наблюдение не передаются. После контроллера команда проходит общий C++ `CommandLimiter`; независимый safety monitor находится в [`capstone_safety`](../../ros2_ws/src/capstone_safety).

## Состав

| Файл | Назначение |
|---|---|
| [`spec.py`](spec.py) | Единый контракт размерности, порядка и нормализации наблюдения и действия; ему соответствует C++-адаптер `ppo_observation.hpp`. |
| [`control_core.py`](control_core.py) | Python-порт `PathTracker` и `CommandLimiter`, используемый средой. Его поведение покрыто тестами соответствия C++-логике. |
| [`env.py`](env.py) | Процедурная 2D-среда, модель движения робота, генерация сцен, domain randomization и reward. |
| [`train.py`](train.py) | Обучение PPO из Stable-Baselines3; сохраняет checkpoint, логи и manifest для каждого training seed. |
| [`evaluate.py`](evaluate.py) | Эпизодная оценка checkpoint в Python-среде; записывает CSV с метриками и условиями эксперимента. |
| [`numpy_policy.py`](numpy_policy.py) | Выполнение сохранённой политики без PyTorch для оценки и проверки. |
| [`shield.py`](shield.py) | Python-порт геометрической проверки риска столкновения для опциональных оценок с `--shield`; это не замена C++ safety monitor. |
| [`eval_matrix.sh`](eval_matrix.sh) | Возобновляемый запуск матрицы оценок по split, условиям и режимам shield. |
| [`analyze.py`](analyze.py) | Сводка CSV: интервалы Wilson, paired bootstrap и результаты по семействам сцен. |
| [`latency.py`](latency.py) | Измерение стоимости Python/ONNX-инференса; не является замером полного C++/ROS 2 цикла. |
| [`export_onnx.py`](export_onnx.py) | Экспорт checkpoint в ONNX, создание манифеста и golden-набора для C++-тестов. |
| `test_*.py` | Тесты спецификации, среды, Python-портов и подготовки модели. |

При изменении C++ `PathTracker`, `CommandLimiter` или PPO observation adapter необходимо синхронно проверить соответствующие Python-порты и тесты. Иначе обучение и исполнение могут использовать разные контракты.

## Контракт наблюдения и действия

Наблюдение — 61 значение `float32`:

| Индексы | Содержимое | Нормализация |
|---|---|---|
| 0–19 | 10 точек пути впереди робота, по две координаты в `base_link`, шаг 0.2 м | координаты делятся на 2 м |
| 20 | оставшаяся длина пути | ограничение 5 м и деление на 5 м |
| 21–22 | косинус и синус угла конечной цели относительно робота | без дополнительной нормализации |
| 23–58 | 36 угловых секторов по 10°; расстояние до ближайшей точки препятствия | ограничение 3 м и деление на 3 м |
| 59–60 | измеренные линейная и угловая скорости | деление на 0.5 м/с и 1.0 рад/с соответственно |

Действие — два значения в `[-1, 1]`, преобразуемые в целевые `v ∈ [0, 0.5] м/с` и `ω ∈ [-1, 1] рад/с`. В C++ итоговая команда дополнительно ограничивается общим `CommandLimiter` (скорость, ускорение и угловое ускорение). Контракт и константы определены в [`spec.py`](spec.py) и проверяются C++-тестом `test_ppo_observation`.

## Среда и разбиения

Обучение идёт в процедурной 2D-среде, а не непосредственно в Webots. Модель движения — unicycle по дуге с периодом 50 мс (20 Гц). Сцены включают ломаные пути, статические препятствия, узкие проходы и отдельные случаи с движущимися препятствиями.

| Split | Диапазон seed | Назначение |
|---|---:|---|
| `train` | 0–999 | обучение |
| `val` | 1000–1099 | выбор checkpoint; не используется для финальной оценки |
| `test` | 2000–2019 | фиксированная оценка |
| `ood` | 3000–3019 | дополнительный фиксированный набор сцен |
| `hard` | 4000–4019 | усложнённые сцены с более длинными путями, большим числом препятствий и более сложными проходами |

Важно: `ood` в текущем генераторе использует тот же генератор распределения, что и остальные обычные сцены. Это отдельный фиксированный набор, но не полноценный distribution shift. Основной усложнённый набор — `hard`.

Domain randomization при обучении варьирует коэффициенты исполнения линейной и угловой скорости, задержку команды, шум одометрии, шум и пропуски точек препятствий. Ablation без этой рандомизации запускается с `--no-randomization`. Условия стресс-оценки задаются отдельно через аргументы `evaluate.py`.

Reward учитывает прогресс по пути, ошибку слежения, плавность управления, близость к препятствиям и время; достижение цели и столкновение имеют отдельные терминальные вознаграждения/штрафы. Критерий успеха согласован с допусками `FollowPath` (позиция, ориентация и скорость).

## Запуск

Команды обучения и оценки запускаются из корня репозитория через Docker-цели Makefile:

```bash
make g4-ml-test
make g4-train                                      # seeds 0, 1, 2; domain randomization включён
make g4-train G4_SEEDS="0" TRAIN_ARGS=--no-randomization  # ablation для seed 0
make g4-eval                                       # checkpoint-файлы из data/g4/models/*
make g4-eval EVAL_ARGS="--split hard"
make g4-model CHECKPOINT=data/g4/models/seed_2/best_model.zip
make g4-compare G4_COMPARE_MODE=matrix              # 42 CSV, три seed + ablation
make g4-compare G4_COMPARE_MODE=system              # C0/C4, S1–S4
make g4-demo METHOD=mpc                            # MPC; METHOD=ppo — PPO
```

Для отдельного запуска из Python-окружения с зависимостями из [`requirements.txt`](requirements.txt):

```bash
python3 -m venv .venv
. .venv/bin/activate
pip install -r requirements.txt
python3 -m pytest -q
python3 train.py --seed 0
python3 evaluate.py ../../data/g4/models/seed_0/best_model.zip --split test
```

Полная матрица оценки и сводка:

```bash
cd ml/control
./eval_matrix.sh
python3 analyze.py ../../data/g4/eval > ../../data/g4/eval/summary.md
```

`eval_matrix.sh` ожидает checkpoint-файлы `seed_0`, `seed_1`, `seed_2` и `seed_0_no_dr` в `data/g4/models/`. Оценка поддерживает `--mismatch`, `--delay`, `--odom-noise`, `--randomize` и `--shield`; полный список аргументов доступен через `python3 evaluate.py --help`.

## Экспорт и проверка C++-модели

`make g4-model CHECKPOINT=...` экспортирует выбранный checkpoint в [`capstone_control/models`](../../ros2_ws/src/capstone_control/models): ONNX-модель, JSON-манифест и golden-данные. Checkpoint выбирается по validation, а не по test/OOD-результатам.

Проверка соответствия Python/ONNX/C++:

```bash
make test PKG=capstone_control
```

Эти тесты проверяют контракт наблюдения и выходы инференса на golden-наборе. Они не заменяют сбор метрик полного C++/ROS 2 эксперимента в симуляции.

## Границы текущей оценки

`evaluate.py` измеряет поведение политики в Python-среде. Golden-тесты подтверждают соответствие вычислений на эталонных входах, а ручная проверка интеграции подтверждает запуск узла.


Полная команда `make g4-compare` выполняет обе стадии. Матрица использует существующие checkpoint и CSV в `data/g4/eval`, не переобучает и не экспортирует веса. Анализ использует только 42 ожидаемых файла; старые CSV остаются нетронутыми. Системная серия сохраняется в `docs/g4_results/results/g4-compare/` (локальная папка `results/`, игнорируемая Git). Для нового независимого прогона задайте `G4_COMPARE_OUT`. Для короткой проверки: `make g4-compare G4_COMPARE_MODE=system G4_COMPARE_ARGS='--episodes s1-original-01' G4_COMPARE_OUT=results/g4-smoke`.

C0/C4 сравнивает выполнение миссий при одинаковых настройках остальных групп. `g4-demo` также запускает полную систему с выбранным G4; это не изолированный FollowPath runner. Для последнего см. результаты `docs/G4_WEBOTS_RESULTS.md`.

Отчёты: `docs/G4_PPO_MATRIX_RESULTS.md`, `docs/G4_FAULT_INJECTION_RESULTS.md`, `docs/G4_WEBOTS_RESULTS.md`.

Общесистемные команды: `make system-eval G1_MODEL=/path/to/model.txt` (560 эпизодов, C0–C6) и `make system-demo SYSTEM_PROFILE=C0` (Webots, `SCENARIO=S1` по умолчанию). Для профилей C1/C6 требуется G1_MODEL. Перед системными испытаниями нужен собранный ROS workspace.
