# ADR 0008: DQN оценки пар и совместное назначение флота

Статус: реализовано в рабочей ветке; перед main нужен review G5 издателя и
потребителя панели/оценщика по CODEOWNERS.

Пользователь запросил DQN распределения между тремя роботами, сохранив CBS/G4.
Одиночные DQN веса G5 не описывают такую задачу. Вводится отдельный feature
contract `g5-fleet-v1`, shared network и maximum-cardinality Hungarian matching
по learned Q advantages. Обучение использует совместные маски и переходы;
классическая политика по расстоянию остаётся доступной и используется как
явный fallback. Нейросеть не публикует команды движения и не меняет safety.

Новый retained topic `/fleet/assignment` (`FleetAssignment`, reliable,
transient-local, depth1) публикует последнее назначение: robot_ids/job_ids,
row-major pickup_costs/costs, observations [robots,32], q_values [robots,5],
job_indices [robots] (−1 idle), dispatcher/fallback/reason. Отрицательная
стоимость — запрещённая пара; learned costs имеют единицу 0.001 Q. Пустые
observations/Q у обычного Hungarian допустимы. Header использует simulation
time и frame `map`; assignment_id растёт внутри эпизода.

В `/fleet/state` добавлены dispatcher и dispatch_fallbacks. Издатель и панель
требуют совместной пересборки ROS interfaces, это изменение wire schema.
Полный журнал назначений хранится evaluator/runtime, топик хранит только
последнее. Событие dispatch_fallback также доступно в `/fleet/events`.

Контракт и ограничения обучения: [FLEET_DQN.md](../../ml/mission/FLEET_DQN.md).
Проверки: Python/C++ golden, независимый assignment oracle, маски, schema
rejection, live ROS telemetry и отдельная физическая демонстрация. Результат
с fallback не выдаётся за успешный DQN inference; обучение на surrogate не
выдаётся за физический A/B и не доказывает превосходство над Hungarian.
