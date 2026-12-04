# Индивидуальный вклад — G3 (Глобальное планирование)

Сокращения раскрыты при первом употреблении; [полный словарь терминов](GLOSSARY.md).

- **Студент:** `<ФИО>` (`@<github_login>`)
- **Группа:** G3 (глобальное планирование)
- **Роль:** `<например: разработчик классического и обучаемого планировщика, интеграция и отчёт G3>`
- **Ветка сдачи:** `g3/release`

| Задача | Issue / PR / commit | Собственный вклад | Проверка / результат | Reviewer |
|---|---|---|---|---|
| 1. Map fusion, TF и inflation | `9fa92e7` / `<PR #>` | `map_fusion.cpp`, `cost_map.cpp`, Felzenszwalb–Huttenlocher distance transform, единая hard mask `0.322 м` | `test_planning_algorithms` (23/23), `test_planning_g1_map` (4/4) | `<@reviewer>` |
| 2. A\*, cancel, no-path, replanning | `9fa92e7` / `<PR #>` | `grid_search.cpp`, `planner.cpp`, `planning_node.cpp`, action `/planning/compute_path`, детекция блокировки пути | A\* = Dijkstra на 60 картах, `test_planning_node` (11/11) | `<@reviewer>` |
| 3. Данные, обучение CNN, C++ inference и fallback | `366bc45` / `<PR #>` | `ml/planning/*`, `CostNet` (10 177 param.), `learned_cost.cpp` (ONNX Runtime 1.31.0), fallback | `test_learned_cost`, golden tensor, 1 200 тестовых запросов | `<@reviewer>` |
| 4. C++ бенчмарк A vs B, replay fixture, 2 симуляции и отчёт G3 | `g3/release` | `planning_benchmark.cpp` (A vs B + CSV), `scripts/run_g3_demo.sh`, `scripts/compare_g3_runs.py`, `scripts/plot_g3_results.py`, `docs/G3_REPORT.md`, `MODEL_CARD.md` | `benchmark_scenarios.csv`, `closed_loop_summary.csv`, `replay_fixture_comparison.csv`, 3 графика | `<@reviewer>` |

- **Реализованный cross-group contract/test:** интеграция action `/planning/compute_path` (`nav2_msgs/action/ComputePathToPose`) между G5 и G3, совместимость шага пути ($\le 0.071\text{ м}$) с контроллерами G4, обработка `/perception/obstacles` от G2 в `odom` через TF `map <- odom` от G1 (`test_planning_node.cpp`, `test_g1_map.cpp`).
- **Review чужой группы или исправленный integration defect:** `<указать номер PR / описание проверенного интеграционного дефекта с G1/G2/G4/G5/G6>`
- **Эксперимент, выполненный лично, и ссылка на manifest:** C++ бенчмарк 8 сценариев (A vs B, 100 повторов), replay-оценка на unseen test layout 2000, замкнутый цикл (100 эпизодов, 1 200 запросов) и парный прогон 2 симуляций `C0` vs `C3` — [results/g3-release/experiment_manifest.json](../results/g3-release/experiment_manifest.json).
- **Раздел отчёта и воспроизведённый результат:** полный отчёт [docs/G3_REPORT.md](G3_REPORT.md), карточка модели [MODEL_CARD.md](../ros2_ws/src/capstone_planning/MODEL_CARD.md), таблицы `results/g3-release/*.csv` и графики `results/g3-release/figures/*.png`.
- **Что могу объяснить о классическом и обучаемом методах:**
  - Классический метод A: map fusion с 3×3 проекцией, Felzenszwalb–Huttenlocher distance transform, формула стоимости и допустимость/согласованность octile-эвристики, запрет corner cutting, явные коды отказа.
  - Обучаемый метод B: 6-канальный вход `CostNet`, взвешенная MSE (почему не L1/Huber), `unobserved_prior = 0.145`, сохранение hard collision mask и допустимости эвристики, причины роста числа раскрытых узлов A\* и разбор 3 failure cases.
- **Демонстрация диагностики, подготовленная к защите:** запуск `make g3-demo-sim-gui` (2 симуляции Webots + RViz: `C0` vs `C3`) и `make g3-demo-offline` (A vs B на сценариях и replay fixture) с просмотром `/diagnostics` (`method`, `latency_p50/p95/p99_ms`, `deadline_misses`, `path_blocked_events`, `learned_fallbacks`).
