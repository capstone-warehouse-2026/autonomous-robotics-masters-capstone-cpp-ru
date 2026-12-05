# G6: матрица приёмки

Сокращения раскрыты при первом употреблении; [полный словарь](../GLOSSARY.md).
Задание: [projects/06_integration.md](../projects/06_integration.md). Ветка: `g6/integration`.
Дата среза: 29.11.2026. Автор: Волков Андрей (`buigbvns`), G6 — один человек.

Статусы: **пройдено**, **не пройдено**, **не проверено**. «Не проверено» не считается успехом.

| # | Требование | Сценарий / проверка | Команда воспроизведения | Ожидаемый результат | Фактический результат | Журнал | Статус |
|---|---|---|---|---|---|---|---|
| 1 | Чистая сборка всех компонентов | `make build` в Docker | `make build` | 17 пакетов, 0 ошибок | 17 пакетов, только warning в G1 | лог сборки | **пройдено** |
| 2 | Тесты компонентов | `make test PKG=...` | G1 17, G2 37, G3 45, G4 safety 54, G5 mission 49, benchmark 24, system_test 7, bringup 8, integration 60 | 0 падений | все 0 падений | `build/*/test_results` | **пройдено** |
| 3 | Интерфейсы по `INTERFACES.md` | `graph_audit` на живом стеке | `ros2 run capstone_integration graph_audit` | все контракты зелёные | `/sensors/scan` frame `lidar_link` вместо `base_link`; `/localization/pose` 41 Гц; `/perception/obstacles` 6.4 Гц | `results/real-1/audit.json` | **не пройдено** |
| 4 | Готовность входов до старта миссии | `system_readiness` ждёт clock/odom/pose/obstacles/map/actions | `ros2 launch capstone_bringup system.launch.py config:=C0` | `SYSTEM READY` | в обоих прогонах C0: `SYSTEM READY: clock=advancing odom=ok pose=ok obstacles=ok map=present actions=planning/control` | лог launch | **пройдено** |
| 5 | C0–C6 без правки исходников | профили методов в bringup | `config:=C0..C6` | методы переключаются параметрами | C0 запускается; C4/C6 предупреждают, что ROS-узла G4 нет | лог launch | **не проверено** (C4/C6), C0 — см. п. 6 |
| 6 | Полный цикл заявки (S1, C0) | миссия 6 заявок с настоящими G1/G2/G3 и safety | `system.launch.py config:=C0` | 6/6 доставок в каждом эпизоде | `c0-s1`: `SUCCESS`, 6/6 вовремя, 208.784 с, 76.97 м; `c0-s1b`: `TIMEOUT`, 0/6, `COLLISION_RISK` | `docs/results/c0_s1_success.csv`, `c0_s1_timeout.csv` | **не пройдено** (1 из 2; нет воспроизводимости) |
| 7 | Обнаружение препятствия и остановка | safety по лидару | реальный прогон | остановка без столкновения | `halt: COLLISION_RISK`, робот остановлен | лог safety | **пройдено** |
| 8 | Перепланирование | G3 после обновления карты | реальный прогон | новый путь | G3 опубликовал «last planned path is blocked, replanning needed»; миссия не запросила новый путь | лог G3 | **не пройдено** (нет recovery у G5-заглушки) |
| 9 | Отказ: пропадание датчика | инжектор | `tools/run_faults.sh` | стоп ≤ 300 мс, `STALE_SCAN` | 0.347 с, `STALE_SCAN`, восстановление | `docs/results/faults.csv` | **пройдено** |
| 10 | Отказ: устаревшая команда | инжектор | `tools/run_faults.sh` | стоп ≤ 300 мс, `STALE_CMD` | 0.203 с, `STALE_CMD`, восстановление | `docs/results/faults.csv` | **пройдено** |
| 11 | Отказ: падение контроллера | инжектор | `tools/run_faults.sh` | стоп, без восстановления | 0.153 с, `STALE_CMD`, восстановления нет | `docs/results/faults.csv` | **пройдено** |
| 12 | Отказ: повреждённая модель | `check_manual_faults.sh` | восприятие с несуществующей ONNX | fallback, узел жив | 4 сообщения `classical fallback` за 20 с | `docs/results/faults.csv` | **пройдено** |
| 13 | Отказ: остановка времени симуляции | `check_manual_faults.sh` | `docker pause` симулятора | стоп, `STALE_CMD` | `/cmd_vel` остался `0.4999`, новых `halt` нет | `docs/results/faults.csv` | **не пройдено** (дефект G4) |
| 14 | Повторный запуск после сброса | серия с рестартом контейнера | `tools/run_series.sh 20` | 20 отдельных эпизодов | 20/20 успешно, состояние не переносится (перезапуск) | `docs/results/series_audit_20.csv` | **пройдено** (через restart) |
| 15 | Reset без перезапуска узлов | in-process reset | — | очистка фильтров/TF/команд | не реализовано | — | **не проверено** |
| 16 | Полнота 560 прогонов | C0–C6 × S1–S4 × 20 | — | 560 строк | 20 строк (скелет, один сценарий) | `docs/results/summary_series20.csv` | **не проверено** |
| 17 | Полнота 50 испытаний отказов | 5 × 5 × C0/C6 | — | 50 строк | 5 строк (по одному повтору) | `docs/results/faults.csv` | **не проверено** |
| 18 | Пересчёт таблиц из журналов | `benchmark_aggregate` | `ros2 run capstone_integration benchmark_aggregate results` | совпадение с отчётом | пересчёт 20 эпизодов совпадает: 20/20, CI 0.84–1.00 | `docs/results/summary_series20.csv` | **пройдено** |
| 19 | Отсутствие подписки runtime на GT | `graph_audit` | аудит | нет подписчиков | `ground_truth_leak OK` | `results/real-1/audit.json` | **пройдено** |
| 20 | Один издатель `/cmd_vel` | `graph_audit` | аудит | ровно 1 | ровно 1 (safety) | `results/real-1/audit.json` | **пройдено** |
| 21 | Docker и запуск без окна | `make sim` + launch | `make sim`, `system.launch.py` | работает headless | прогоны выполнялись без GUI | логи | **пройдено** |
| 22 | CI | GitHub Actions | `make setup` на Ubuntu 22.04/24.04 | зелёный | настроен в репозитории; прогон G6 не приложен | `.github/workflows/ci.yml` | **не проверено** (нет run) |

## Что это значит

- Инженерная часть G6 готова: сборка, тесты, аудит, профили C0–C6, готовность, серия,
  агрегатор, стенд отказов, документы.
- **C0 S1 прошёл один раз полностью** (6/6, 208.8 с) с настоящими картой, G1, G2, G3 и safety.
  Второй прогон остановился `COLLISION_RISK` и не восстановился — воспроизводимости нет.
- Системная приёмка не достигнута по трём причинам, и все они вне G6:
  1. нестабильная локализация/остановка C0 (эпизодически);
  2. нет ROS-узла G4 (FollowPath) — C4/C6 невозможны;
  3. safety не обнаруживает заморозку `/clock` — одно из пяти обязательных испытаний не проходит.
- Пункты «560 прогонов» и «50 отказов» нельзя закрыть без исправления 1–3; в матрице они
  честно стоят как «не проверено».

## Следующие шаги (с владельцами)

| Дефект | Владелец | Воспроизведение |
|---|---|---|
| Дрейф локализации ~4 м | G1 | `docs/INTEGRATION_MERGE_NOTES.md` |
| frame скана `lidar_link` вместо `base_link` | G1 | `graph_audit` |
| `/localization/pose` 41 Гц вместо 10 | G1 | `graph_audit` |
| Нет ROS-узла FollowPath | G4 | `capstone_control` (stub) |
| Заморозка `/clock` не ловится | G4 | `check_manual_faults.sh` |
| Нет recovery после остановки | G5 | заглушка миссии |
