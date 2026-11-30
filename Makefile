# Everyday commands; everything runs inside Docker, so the host needs only git, make and Docker.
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

.PHONY: g1-localization
g1-localization: dev-image ## Запустить классическую локализацию G1 с фиксированной картой склада
	$(COMPOSE) run --rm dev bash -c '$(DEV_ENV) && exec ros2 launch capstone_localization warehouse_localization.launch.py'

.PHONY: g2-classic g2-learned
g2-classic: G2_METHOD := classical
g2-learned: G2_METHOD := learned
g2-classic: ## Запустить классический метод G2
g2-learned: ## Запустить нейросетевой метод G2
g2-classic g2-learned: dev-image
	$(COMPOSE) run --rm dev bash -c '$(DEV_ENV) && exec ros2 launch capstone_perception perception.launch.py method:=$(G2_METHOD) target_frame:=odom'
