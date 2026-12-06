# Основные команды используют Docker; g5-system-* и исходные команды флота работают в нативном ROS 2.
# `make` without arguments prints the list. PKG=<package> limits build/test to one package.

SHELL := /bin/bash
.DEFAULT_GOAL := help

export HOST_UID := $(shell id -u)
export HOST_GID := $(shell id -g)

COMPOSE := docker compose
PKG ?=
DEV_RUN := $(COMPOSE) run --rm dev bash -c
DEV_ENV := source /etc/capstone_dev.sh
BUILD_ARGS := --symlink-install $(if $(PKG),--packages-up-to $(PKG)) \
	--cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_CXX_COMPILER_LAUNCHER=ccache \
	-DCMAKE_EXPORT_COMPILE_COMMANDS=ON
TEST_ARGS := $(if $(PKG),--packages-select $(PKG))
TEST_RESULT_ARGS := $(if $(PKG),--test-result-base build/$(PKG))

.PHONY: help setup doctor images build test shell smoke sim sim-gui rqt-graph rqt rviz start g2-dataset g2-labels g2-dataset-splits g2-train g2-eval g2-model g3-dataset g3-train g3-eval g3-model g4-ml-test g4-faults-test g4-train g4-eval g4-model down clean dev-image dirs

help: ## Показать эту справку
	@echo "Команды проекта (PKG=имя_пакета ограничивает build/test одним пакетом):"
	@grep -E '^[a-z0-9-]+:.*## ' $(MAKEFILE_LIST) | awk 'BEGIN {FS = ":.*## "} {printf "  make %-17s %s\n", $$1, $$2}'

setup: ## Первый запуск: проверка компьютера, образы, сборка, тесты и проверка сцены Webots
	@scripts/setup_host.sh --check
	@$(MAKE) --no-print-directory images
	@$(MAKE) --no-print-directory build
	@$(MAKE) --no-print-directory test
	@$(MAKE) --no-print-directory smoke
	@echo
	@echo "ГОТОВО: окружение работает. Список команд: make"

doctor: ## Проверить компьютер и подсказать, что исправить
	@scripts/setup_host.sh --check

images: dirs ## Пересобрать все Docker-образы (обычно не нужно: make build делает это сам)
	$(COMPOSE) --profile dev build
	@scripts/dev_image.sh --mark

dev-image: dirs
	@scripts/dev_image.sh

dirs:
	@mkdir -p .cache/home .cache/ccache

build: dev-image ## Собрать код (быстро, собирается только изменённое)
	$(DEV_RUN) '$(DEV_ENV) && colcon build $(BUILD_ARGS)'

test: build ## Собрать код и запустить тесты
	$(DEV_RUN) '$(DEV_ENV) && colcon test $(TEST_ARGS) --event-handlers console_direct+ \
		&& colcon test-result --verbose $(TEST_RESULT_ARGS)'
	$(if $(PKG),,$(DEV_RUN) 'python3 -m unittest discover -s /workspace/ml/perception')
	$(if $(PKG),,$(DEV_RUN) 'python3 -m unittest discover -s /workspace/ml/mission')
	$(if $(PKG),,$(DEV_RUN) 'python3 -m unittest discover -s /workspace/tests -p "test_s3_s4*.py"')
	$(if $(PKG),,$(DEV_RUN) 'python3 -m unittest discover -s /workspace/tests -p "test_status_overlay*.py"')

shell: dev-image ## Открыть терминал в контейнере разработки (ros2, colcon)
	$(COMPOSE) run --rm dev bash

smoke: ## Проверка как в CI: сцена Webots загружается, /clock доходит до второго контейнера
	$(COMPOSE) build simulator autonomy
	@status=0; timeout 120s $(COMPOSE) up --abort-on-container-exit --exit-code-from autonomy || status=$$?; \
	$(COMPOSE) down --remove-orphans >/dev/null 2>&1; \
	if [ $$status -eq 0 ]; then echo "PASS: сцена Webots запустилась, /clock идёт"; \
	else echo "FAIL: проверка не прошла (код $$status), причина — в логе выше"; fi; exit $$status

start: ## G6: графический выбор методов G1-G5 и запуск системы
	python3 scripts/system_launcher.py

sim: ## Запустить симулятор без окна (остановка: Ctrl+C)
	$(COMPOSE) build simulator
	@status=0; $(COMPOSE) run --rm -v "$(CURDIR)/simulation:/opt/capstone/simulation:ro" simulator || status=$$?; \
	[ $$status -eq 0 ] || [ $$status -eq 130 ] || exit $$status

sim-gui: ## Открыть сцену в окне Webots
	@scripts/gui.sh simulator

rqt-graph: dev-image ## Граф узлов и топиков ROS (rqt_graph)
	@scripts/gui.sh gui rqt_graph

rqt: dev-image ## Инструменты rqt: изображения камеры, дерево TF, топики, логи
	@scripts/gui.sh gui rqt

rviz: dev-image ## RViz с конфигурацией проекта (rviz/capstone.rviz)
	@scripts/gui.sh gui bash /workspace/scripts/rviz_warehouse.sh

.PHONY: g2-rviz
g2-rviz: ## RViz для отдельного показа G2 без глобальной карты
	@scripts/gui.sh gui rviz2 -d /workspace/rviz/g2.rviz

# G2, method B: training data (ml/perception/README.md).
SAMPLES ?= 200
SEED ?= 0
LAYOUT ?=
RUN ?= $(if $(LAYOUT),$(LAYOUT),warehouse_seed$(SEED))

g2-dataset: ## G2: записать кадры RGB-D в data/g2/RUN (SAMPLES=200; LAYOUT=train_0 или SEED=0 для warehouse.wbt)
	$(COMPOSE) build simulator
	@mkdir -p data/g2
	$(COMPOSE) run --rm -u "$(HOST_UID):$(HOST_GID)" -e HOME=/tmp -e RUN="$(RUN)" -e LAYOUT="$(LAYOUT)" \
		-e GIT_COMMIT="$$(git rev-parse HEAD)" -e GIT_DIRTY="$$(test -z "$$(git status --porcelain)" && echo false || echo true)" \
		-v "$(CURDIR)/ml/perception:/opt/g2:ro" -v "$(CURDIR)/data/g2:/data" simulator \
		bash /opt/g2/run_recording.sh --samples $(SAMPLES) --seed $(SEED)

g2-labels: dev-image ## G2: разметить записанные кадры data/g2/RUN по чистой глубине
	$(DEV_RUN) 'cd /workspace/ml/perception && python3 label_dataset.py /workspace/data/g2/$(RUN)'

TRAIN_ARGS ?=
EVAL_ARGS ?=

g2-train: dirs ## G2: обучить CNN метода B на data/g2 (видеокарта, если есть nvidia-container-toolkit; TRAIN_ARGS=...)
	@files="-f compose.yml"; \
	if docker info --format '{{json .Runtimes}}' 2>/dev/null | grep -q nvidia; then files="$$files -f compose.gpu.yml"; \
	else echo ">>> nvidia-container-toolkit не найден: обучение на CPU"; fi; \
	$(COMPOSE) $$files --profile train build train && \
	$(COMPOSE) $$files --profile train run --rm train python3 train.py $(TRAIN_ARGS)

g2-eval: dirs ## G2: проверить data/g2/models/latest на тестовых складах (EVAL_ARGS=...)
	$(COMPOSE) --profile train build train
	$(COMPOSE) --profile train run --rm train python3 evaluate.py $(EVAL_ARGS)

g2-model: dirs ## G2: положить data/g2/models/latest в пакет capstone_perception (модель и эталон теста C++)
	$(COMPOSE) --profile train build train
	$(COMPOSE) --profile train run --rm train python3 release_model.py

g2-dataset-splits: ## G2: записать и разметить все планировки из ml/perception/splits.json (SAMPLES на каждую)
	@for layout in $$(python3 ml/perception/generate_layout.py --list); do \
		$(MAKE) --no-print-directory g2-dataset LAYOUT=$$layout RUN=$$layout SAMPLES=$(SAMPLES) && \
		$(MAKE) --no-print-directory g2-labels RUN=$$layout || exit 1; \
	done

G3_RUN := $(COMPOSE) --profile train run --rm -w /workspace/ml/planning train

g3-dataset: dirs ## G3: сгенерировать эпизоды и метки задержки в data/g3 (симулятор ml/planning/sim.py)
	$(COMPOSE) --profile train build train
	$(G3_RUN) python3 dataset.py

g3-train: dirs ## G3: обучить CNN-стоимость метода B и абляцию без истории (TRAIN_ARGS=...)
	$(COMPOSE) --profile train build train
	$(G3_RUN) python3 train.py $(TRAIN_ARGS)
	$(G3_RUN) python3 train.py --no-history $(TRAIN_ARGS)

g3-eval: build ## G3: сравнить A, B и B без истории в замкнутом цикле на тестовых складах data/g3/test
	$(DEV_RUN) '$(DEV_ENV) && cd ml/planning && python3 evaluate.py \
		--replay /workspace/install/capstone_planning/lib/capstone_planning/planning_replay $(EVAL_ARGS)'

g3-model: dirs ## G3: положить data/g3/models/latest в пакет capstone_planning (модель и эталон теста C++)
	$(COMPOSE) --profile train build train
	$(G3_RUN) python3 release_model.py

down: ## Остановить все контейнеры проекта
	$(COMPOSE) --profile dev --profile gui down --remove-orphans

# G4, method B: PPO training of the local controller (ml/control/README.md).
# git is not in the training image: the commit for manifest.json comes from the host, as for g2-dataset.
G4_RUN = $(COMPOSE) --profile train run --rm \
	-e GIT_COMMIT="$$(git rev-parse HEAD)" -e GIT_DIRTY="$$(test -z "$$(git status --porcelain)" && echo false || echo true)" \
	train-control
G4_SEEDS ?= 0 1 2

g4-ml-test: dirs ## G4: pytest среды и контракта наблюдения PPO (ml/control)
	$(COMPOSE) --profile train build train-control
	$(G4_RUN) python3 -m pytest -q

g4-faults-test: dirs ## G4: pytest инструментов fault suite и измерения торможения
	$(COMPOSE) --profile train build train-control
	$(G4_RUN) python3 -m pytest -q -p no:cacheprovider /workspace/ros2_ws/src/capstone_faults/tools

# System-level faults, not a G4-only demonstration. The ROS workspace must
# already be built (make build PKG=capstone_faults); no training is performed.
FAULT_ARGS ?=
.PHONY: system-faults
system-faults: dev-image ## 50 системных испытаний отказов C0/C6 (FAULT_ARGS=--config C0 ...)
	$(COMPOSE) build simulator
	python3 scripts/run_system_faults.py $(FAULT_ARGS)

g4-train: dirs ## G4: обучить PPO на сидах G4_SEEDS="0 1 2" (TRAIN_ARGS=--no-randomization для ablation)
	$(COMPOSE) --profile train build train-control
	@for s in $(G4_SEEDS); do $(G4_RUN) python3 train.py --seed $$s $(TRAIN_ARGS) || exit 1; done

g4-eval: dirs ## G4: оценить обученные политики на test/ood (EVAL_ARGS=--split ood ...)
	$(COMPOSE) --profile train build train-control
	$(G4_RUN) bash -c 'python3 evaluate.py ../../data/g4/models/*/best_model.zip $(EVAL_ARGS)'

g4-model: dirs ## G4: положить выбранную по val политику в capstone_control (CHECKPOINT=data/g4/models/seed_N/best_model.zip)
	@test -n "$(CHECKPOINT)" || { echo "укажите CHECKPOINT=data/g4/models/seed_N/best_model.zip"; exit 1; }
	$(COMPOSE) --profile train build train-control
	$(G4_RUN) python3 export_onnx.py /workspace/$(CHECKPOINT)

clean: ## Удалить результаты сборки (ros2_ws/build, install, log)
	rm -rf ros2_ws/build ros2_ws/install ros2_ws/log

# G5: обучение отдельно от C++ runtime; стенд не требует Webots или G1–G4.
G5_METHOD ?= classical
G5_EPISODES ?= 1000
G5_RESULTS ?= /workspace/results/g5-isolated
G5_MODELS := /workspace/ros2_ws/src/capstone_mission/models
G5_TRAIN := $(COMPOSE) --profile train-g5 run --rm train-g5
.PHONY: g5-ml-test g5-train g5-model g5-demo g5-eval g5-test

g5-ml-test: dirs ## G5: тесты offline среды и маскированного DQN
	$(COMPOSE) --profile train-g5 build train-g5
	$(G5_TRAIN) python3 -m unittest discover -s ml/mission -p 'test_*.py'

g5-train: dirs ## G5: обучение DQN и ablation на трёх seed (G5_EPISODES=1000)
	$(COMPOSE) --profile train-g5 build train-g5
	$(G5_TRAIN) python3 ml/mission/train.py --episodes $(G5_EPISODES) --out data/g5/training
	$(G5_TRAIN) python3 ml/mission/train.py --episodes $(G5_EPISODES) --no-congestion --out data/g5/ablation

g5-model: dirs ## G5: экспорт весов, SHA256, сценариев и Python/C++ эталона
	$(COMPOSE) --profile train-g5 build train-g5
	$(G5_TRAIN) python3 ml/mission/export.py --training data/g5/training --ablation data/g5/ablation

g5-demo: dev-image ## G5: отладочная ROS-симуляция доставки (G5_METHOD=classical|learned)
	$(MAKE) build PKG=capstone_debug_navigation
	$(DEV_RUN) '$(DEV_ENV) && ROS_DOMAIN_ID=75 ros2 launch capstone_debug_navigation demo.launch.py method:=$(G5_METHOD)'

g5-test: ## G5: C++ ядро, ROS actions, benchmark и offline тесты
	$(MAKE) test PKG=capstone_mission
	$(MAKE) test PKG=capstone_benchmark
	$(MAKE) test PKG=capstone_debug_navigation
	$(MAKE) g5-ml-test

g5-eval: dev-image ## G5: C++ сравнение на 100 test-сценариях, 3 seed и 3 ablations
	$(MAKE) build PKG=capstone_benchmark
	$(DEV_RUN) '$(DEV_ENV) && ros2 run capstone_benchmark dispatch_benchmark \
		--scenarios /workspace/ml/mission/scenarios/test --output $(G5_RESULTS) \
		--commit "$$(git -C /workspace rev-parse HEAD)" \
		--model seed0=$(G5_MODELS)/dqn_seed_0.json \
		--model seed1=$(G5_MODELS)/dqn_seed_1.json \
		--model seed2=$(G5_MODELS)/dqn_seed_2.json \
		--ablation ablation0=$(G5_MODELS)/dqn_no_congestion_seed_0.json \
		--ablation ablation1=$(G5_MODELS)/dqn_no_congestion_seed_1.json \
		--ablation ablation2=$(G5_MODELS)/dqn_no_congestion_seed_2.json \
		&& ros2 run capstone_benchmark aggregate_dispatch $(G5_RESULTS)/metrics.csv $(G5_RESULTS)/summary.csv'

G5_SMOKE_OUTPUT ?= /workspace/results/g5-ros-episode
.PHONY: g5-smoke
g5-smoke: dev-image ## G5: один ROS-эпизод с reset, остановкой, manifest и C++ метриками
	$(MAKE) build PKG=capstone_benchmark
	$(DEV_RUN) '$(DEV_ENV) && ros2 launch capstone_benchmark debug_episode.launch.py \
		method:=$(G5_METHOD) output:=$(G5_SMOKE_OUTPUT) commit:="$$(git -C /workspace rev-parse HEAD)"'

# Физическая интеграция: нативный ROS 2 Jazzy + Webots, Docker не требуется.
G5_SYSTEM_ARGS ?=
.PHONY: g5-system-setup g5-system-build g5-system-test
g5-system-setup: ## G5 + базовые G3/G4: скачать проверенный Webots и локальный Xvfb
	@scripts/setup_webots_native.sh

g5-system-build: ## Собрать физический стенд с Nav2 в установленном ROS 2 Jazzy
	@scripts/build_g5_system.sh

g5-system-test: ## Webots + Nav2 + G5; G5_METHOD=classical|learned, G5_SYSTEM_ARGS='--mode cancel'
	@scripts/run_g5_system.sh --method $(G5_METHOD) $(G5_SYSTEM_ARGS)

FLEET_METHOD ?= cbs
FLEET_DISPATCHER ?= hungarian
FLEET_ARGS ?=
FLEET_TRAIN_OUTPUT ?= results/fleet-dqn-training-$(shell date +%Y%m%d-%H%M%S)
.PHONY: fleet-dqn-train
fleet-dqn-train: ## Обучить 3 seeds DQN флота, локальные веса не входят в Git
	@OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /usr/bin/python3 ml/mission/train_fleet.py --episodes 600 --output "$(FLEET_TRAIN_OUTPUT)" --release ros2_ws/src/capstone_fleet_runtime/models

.PHONY: fleet-setup fleet-build fleet-test
fleet-setup: g5-system-setup ## Скачать Webots для физического испытания нескольких роботов

fleet-build: ## Собрать распределение заявок, CBS/ECBS, G4 и локализацию
	@scripts/build_g5_system.sh capstone_fleet_runtime

fleet-test: ## Испытать встречные доставки двух роботов; FLEET_METHOD=cbs|ecbs
	@scripts/run_fleet_system.sh --method $(FLEET_METHOD) --dispatcher $(FLEET_DISPATCHER) $(FLEET_ARGS)

.PHONY: fleet-warehouse
fleet-warehouse: ## Три TIAGo в общем складе main: Hungarian + CBS/ECBS, проверка конфликтов
	@scripts/run_fleet_system.sh --world warehouse-tiago --method $(FLEET_METHOD) --dispatcher $(FLEET_DISPATCHER) --manifest ros2_ws/src/capstone_fleet_runtime/scenarios/warehouse_three.yaml --require-conflict $(FLEET_ARGS)

DASHBOARD_RUN ?= results/warehouse-three-cbs-dev2
DASHBOARD_PORT ?= 8765
.PHONY: fleet-dashboard fleet-dashboard-live
fleet-dashboard: ## Локальная панель: воспроизведение физической записи DASHBOARD_RUN
	@/usr/bin/python3 scripts/fleet_dashboard.py --run "$(DASHBOARD_RUN)" --port $(DASHBOARD_PORT)

fleet-dashboard-live: ## Три TIAGo и панель с текущими координатами на localhost
	@scripts/run_fleet_system.sh --world warehouse-tiago --method $(FLEET_METHOD) --dispatcher $(FLEET_DISPATCHER) --manifest ros2_ws/src/capstone_fleet_runtime/scenarios/warehouse_three.yaml --interactive --dashboard --dashboard-port $(DASHBOARD_PORT) $(FLEET_ARGS)

.PHONY: g1-localization
G1_METHOD ?= classical
g1-localization: dev-image ## Запустить G1 с картой склада (G1_METHOD=classical|learned; веса включены в пакет)
	$(COMPOSE) run --rm dev bash -c '$(DEV_ENV) && exec ros2 launch capstone_localization warehouse_localization.launch.py method:=$(G1_METHOD)'

.PHONY: g2-classic g2-learned
g2-classic: G2_METHOD := classical
g2-learned: G2_METHOD := learned
g2-classic: ## Запустить классический метод G2
g2-learned: ## Запустить нейросетевой метод G2
g2-classic g2-learned: dev-image
	$(COMPOSE) run --rm dev bash -c '$(DEV_ENV) && exec ros2 launch capstone_perception perception.launch.py method:=$(G2_METHOD) target_frame:=odom'

FLEET_REGISTRY ?= ghcr.io/capstone-warehouse-2026/autonomous-robotics-masters-capstone-cpp-ru-fleet
FLEET_DEMO_ARGS = --world warehouse-tiago --method cbs --dispatcher hungarian \
  --manifest ros2_ws/src/capstone_fleet_runtime/scenarios/warehouse_yellow.yaml \
  --interactive --gui --rviz --dashboard --dashboard-port 8766 --input-timeout 10 $(FLEET_ARGS)

.PHONY: fleet-demo fleet-demo-build
fleet-demo: dirs ## Запустить демонстрацию G5 из готового образа GitHub
	@CAPSTONE_FLEET_PREBUILT=1 CAPSTONE_FLEET_IMAGE="$(FLEET_REGISTRY):$$(git rev-parse HEAD)" \
	  scripts/gui.sh fleet $(FLEET_DEMO_ARGS)

fleet-demo-build: dirs ## Собрать образ локально и запустить демонстрацию G5
	@scripts/gui.sh fleet $(FLEET_DEMO_ARGS)

.PHONY: scenario-s1
scenario-s1: ## Запустить разработческий S1 (один TIAGo, C0, headless)
	bash scripts/run_s1.sh

.PHONY: scenario-s1-gui
scenario-s1-gui: ## Запустить S1 в C0 и открыть Webots и RViz
	bash scripts/gui.sh scenario-s1

.PHONY: sim-edit
sim-edit: ## Открыть исходный мир Webots для редактирования (SIM_WORLD=warehouse.wbt)
	bash scripts/gui.sh sim-edit

.PHONY: s1-slam-manual
s1-slam-manual: ## Графическое построение карты S1 с ручным управлением TIAGo
	MAPPING_CONTROL=manual bash scripts/gui.sh mapping-s1

.PHONY: scenario-s1-series-gui
scenario-s1-series-gui: ## Последовательно запустить 20 эпизодов S1 в C0–C6 с Webots и RViz
	python3 scripts/run_s1_series.py --out results/s1-series

.PHONY: scenario-s2-gui
scenario-s2-gui: ## Графический разработческий S2 на второй сцене
	SCENARIO=S2 bash scripts/gui.sh scenario-s1

.PHONY: scenario-s1-s2-series-gui
scenario-s1-s2-series-gui: ## Запустить полный графический набор S1/S2 в C0–C6 и обновлять отчёт
	python3 scripts/run_s1_series.py --families S1 S2 --out results/s1-s2-series

.PHONY: scenario-s3-gui
scenario-s3-gui: ## Графический S3: проход закрывается после начала движения (SCENE=1|2, EPISODE=s3-…)
	SCENARIO=S3 bash scripts/gui.sh scenario-s1

.PHONY: scenario-s4-gui
scenario-s4-gui: ## Графический S4: проскальзывание колёс или шум/пропуски глубины (SCENE=1|2, EPISODE=s4-…)
	SCENARIO=S4 bash scripts/gui.sh scenario-s1

.PHONY: scenario-s3-s4-check
scenario-s3-s4-check: ## Проверить, что эпизоды S3/S4 воспроизводятся генератором и перекрытие S3 даёт объезд
	python3 scripts/prepare_s3_s4.py --check

.PHONY: scenario-all-series-gui
scenario-all-series-gui: ## Полная серия 7 × 4 × 20 = 560 прогонов S1–S4 в C0–C6 с отчётом
	python3 scripts/run_s1_series.py --families S1 S2 S3 S4 --out results/s1-s4-series

G5_ACCEPTANCE_ARGS ?=
G5_CLOSED_LOOP_OUTPUT ?= results/g5-c0-c5
.PHONY: g5-acceptance-check g5-acceptance g5-closed-loop
g5-acceptance-check: ## Проверить пять семейств G5, split и хеши моделей без Docker/симулятора
	bash scripts/run_g5_acceptance.sh --check

g5-acceptance: ## Docker/Jazzy: 700 изолированных эпизодов G5 и C++ доверительные интервалы
	bash scripts/run_g5_acceptance.sh $(G5_ACCEPTANCE_ARGS)

g5-closed-loop: ## Физическое сравнение G5 C0/C5 через Docker-стенд G6: S1–S4, 160 эпизодов
	python3 scripts/run_s1_series.py --families S1 S2 S3 S4 --profiles C0 C5 --no-rviz --out "$(G5_CLOSED_LOOP_OUTPUT)"

# Shared system evaluation and G4 comparison; existing scenario runners are reused.
SYSTEM_EVAL_OUT ?= results/system-eval
SYSTEM_EVAL_ARGS ?=
SYSTEM_PROFILE ?= C0
G4_COMPARE_OUT ?= docs/g4_results/results/g4-compare
G4_COMPARE_MODE ?= all
G4_COMPARE_ARGS ?=
METHOD ?= mpc
# Opt-in runtime PPO recovery; MPC and offline PPO evaluation are unchanged.
export PPO_RECOVERY ?= 0
# G4_METHOD is retained as an alias for the earlier documentation.
G4_METHOD ?= $(METHOD)
.PHONY: system-eval system-demo g4-compare g4-demo
system-eval: ## S1–S4 × C0–C6, headless (G1_MODEL=path/to/model.txt)
	@test -f "$(G1_MODEL)" || { echo "Укажите G1_MODEL для C1/C6" >&2; exit 2; }
	@test -f ros2_ws/install/setup.bash && test -x ros2_ws/build/capstone_mission/mission_node || { echo "Сначала make build" >&2; exit 2; }
	$(MAKE) --no-print-directory dev-image
	$(COMPOSE) build simulator
	G1_MODEL="$(G1_MODEL)" python3 scripts/run_s1_series.py --families S1 S2 S3 S4 --profiles C0 C1 C2 C3 C4 C5 C6 --headless --no-rviz --out "$(SYSTEM_EVAL_OUT)" $(SYSTEM_EVAL_ARGS)

system-demo: ## Webots: полная система (SYSTEM_PROFILE=C0..C6, SCENARIO=S1..S4)
	CONFIG="$(SYSTEM_PROFILE)" G1_MODEL="$(G1_MODEL)" bash scripts/gui.sh scenario-s1

g4-compare: dirs ## G4: матрица PPO и парная серия C0/C4 (G4_COMPARE_MODE=all|matrix|system)
	bash scripts/run_g4_compare.sh "$(G4_COMPARE_OUT)" "$(G4_COMPARE_MODE)" $(G4_COMPARE_ARGS)

g4-demo: ## G4: Webots в C0 (MPC) или C4 (PPO), METHOD=mpc|ppo PPO_RECOVERY=0|1
	@case "$(G4_METHOD)" in \
	  mpc) profile=C0 ;; ppo) profile=C4 ;; \
	  *) echo "METHOD должен быть mpc или ppo" >&2; exit 2 ;; esac; \
	  CONFIG="$$profile" bash scripts/gui.sh scenario-s1
.PHONY: g3-demo-sim g3-demo-sim-gui g3-demo-offline g3-report-plots
g3-demo-sim: ## G3: запустить 2 headless-симуляции (C0 classical vs C3 learned) на одном эпизоде
	bash scripts/run_g3_demo.sh --headless

g3-demo-sim-gui: ## G3: запустить 2 графические симуляции Webots+RViz (C0 classical vs C3 learned)
	bash scripts/run_g3_demo.sh --gui

g3-demo-offline: dev-image ## G3: тесты, C++ бенчмарк A vs B и replay-сравнение на фикстуре
	$(MAKE) test PKG=capstone_planning
	$(DEV_RUN) '$(DEV_ENV) && mkdir -p /workspace/results/g3-release && \
		ros2 run capstone_planning planning_benchmark 100 \
			--model /workspace/ros2_ws/src/capstone_planning/models/planning_cost.onnx \
			--threads 1 --csv /workspace/results/g3-release/benchmark_scenarios.csv && \
		ros2 run capstone_planning planning_replay \
			/workspace/ros2_ws/src/capstone_planning/fixtures/warehouse_replay \
			/workspace/results/g3-release/replay_classical.txt classical && \
		ros2 run capstone_planning planning_replay \
			/workspace/ros2_ws/src/capstone_planning/fixtures/warehouse_replay \
			/workspace/results/g3-release/replay_learned.txt learned \
			/workspace/ros2_ws/src/capstone_planning/models/planning_cost.onnx'

g3-report-plots: ## G3: перегенерировать графики отчёта из CSV и JSON результатов
	python3 scripts/plot_g3_results.py
