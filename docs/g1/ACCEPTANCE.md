# G1: матрица шести задач и границы приёмки

Состояние на 4 декабря 2026 года. Ответственный за подготовку этой поставки:
DarkDoll (`DarkDo11`). Чистый экспорт кода: `e26a698d2a65e4a246dcc68da0c898483a69b197`. Я сопоставляю имеющиеся материалы с исходным заданием;
не приписываю себе или другим участникам авторство неподтверждённой работы.

Источник требований: `Yazan-pyth/autonomous-robotics-masters-capstone-cpp-ru`,
read-only commit `98b304b0040341a587e7e271355dcaacd3fc7409`,
`projects/01_localization.md`, `docs/INTERFACES.md`, `docs/EXPERIMENTS.md`,
`docs/GRADING.md`. Provenance документов сохраняется в
`UPSTREAM_REQUIREMENTS.json`. Статус «подтверждено исторически» относится
к указанным старым артефактам, а не автоматически к новому commit.

| № | Задача G1 | Что предъявлено | Статус и оставшаяся проверка |
|---|---|---|---|
| 1 | Differential drive, wheel odometry, IMU, LiDAR, RGB-D и TF | Assets `simulation/`, `capstone_sim`, `capstone_sim_rgbd`; sensor TF и API в `docs/INTERFACES.md`; исторические live contract checks A/B | Свежие mock/real/replay пройдены. Текущий Webots A/B достиг двух точек, с 166 коррекциями у каждого метода и без fallback. RGB-D отдельно покрыт контрактом и исторической общей сценой; короткое G1 demo его отключает. Sensor geometry замороженных сцен не подменяет общую сцену. |
| 2 | Общая occupancy map, SLAM, loop closure, artifacts | PGM/YAML, config, route и provenance в `integration/g1_v1/mapping/qualified-artifact`; SHA больших posegraph/data указаны отдельно; четыре реальных loop events; все шесть станций доступны | **Квалифицированный картографический артефакт с ограничениями.** 43 цели достигнуты как 22+21 на одном SLAM после ручного продолжения. IoU 0.686639 — согласие с прошлой SLAM-картой, не независимая истина. Полный непрерывный проезд финального контроллера не заявлен. |
| 3 | Fusion, timestamp synchronization, gating, covariance, модели движения/измерений | Общая C++ библиотека `estimator.cpp`/`localization.cpp`, ROS node и replay; Joseph update, yaw wrap, outlier gate; формулы в отчёте | **Свежие package tests прошли:** localization 6 CTest, colcon 27 entries без ошибок/пропусков; benchmark 5 CTest, 27 gtests. Включены rewind без wheel, пропавший scan, 10 Гц loss, exact-time RPE и неполные пары. Свежий пересчёт 100 эпизодов / 420 выходов и строгий temporal-support guard прошли. |
| 4 | Раздельные train/validation/test, обучение и экспорт MLP | 3 train layout + 1 val + 2 test; 563/169 train/val matches; frozen model SHA; 100 test episodes, 20 на случай; seed7 rerun 4 декабря | **Повтор обучения подтверждён:** 500 эпох, прежние выбранные 43/42, паритет весов/ковариаций в допуске; history, cost, environment сохранены. Один training seed явно ограничивает выводы. Test не использован повторно для подбора. |
| 5 | C++ preprocessing/inference, validate model, NaN/fallback | Формат `G1_MLP_V1`, 91 параметр; bounds, фиксированный fallback; C++/Python parity в свежем ML suite 19/19 | **Свежие C++ и ML tests прошли.** Реальный Docker filesystem probe показал `gt_accessible: []` при inference и GT только в scoring; один реальный компонентный эпизод выполнен. Все 100 эпизодов / 420 выходов проверены новым driver. |
| 6 | Общий TF и bags для G2/G3/G4 | `integration/g1_v1`, mock/real/replay contract; внешний bundle с отдельными inputs/truth; partial map G3 с SHA; portable/demo инструменты | Чистый Git-export собран; package tests и mock/real/replay прошли; фактический межгрупповой review заполняют реальные участники. Фикстура не проверяет замкнутый контур или полную миссию. |

## Какие результаты уже имеют свидетельства

- Внешний архив: SHA-256
  `1cf67ac8912fb4b6d7dc9671b0f4f22fc01ab29cc68599ddb87637f6fcc8ce70`.
  Свежая проверка 4 декабря подтвердила все 2956 файлов; manifest SHA
  `f0e85760041ad119312a8d108d7f85eb4f08f3e18b3a12f2dff83f2b05879ff1`,
  `dataset-verification.json` в `.cache/g1-prerelease-20261204`.
  Модели и проверка
  разделения описаны в [MODEL_CARD.md](MODEL_CARD.md).
- Исторические C++ результаты: `.cache/g1-validation/full-replay/results/`.
  Сто эпизодов × три метода с intact/gap контролями дают 420 replay.
  `replay-comparison.json` сохраняет точное совпадение 8316 нетайминговых
  численных значений с архивом в пределах установленного сравнения.
- Свежая локальная проверка 4 декабря: `.cache/g1-prerelease-20261204/training/tests.log`,
  19 ML tests, 0 failures, 0 skips. Это включает ROS-bag fixtures и отдельную
  C++ inference parity; синтетические fixtures не являются экспериментами.
- `.cache/g1-prerelease-20261204/training/comparison.json`: обе модели после
  500 эпох seed7 численно воспроизведены на train/validation; frozen веса не
  заменены. CSV кривых и cost metadata сохранены рядом.
- Свежие package test logs: `node-green.log` и
  `metrics-tests/{RESULTS.md,green-benchmark-full.log}` в том же каталоге.
  Это проверки текущих исходников, не живой Webots-проезд.
- `isolation-tests/wrapper-yqq7iy74-probe.json`: реальный контейнер не
  видит вложенные truth/raw и build sources во время inference; scoring
  имеет свой read-only GT. Отдельный `component-replay-20261203T220630Z.log`
  подтверждает один эпизод с новой сборкой. Метка каталога — технический
  timestamp контейнера; дата этой приёмки — 4 декабря 2026 года.

## Границы полной сдачи

1. Package tests, GT-negative probes, три smoke, вся матрица A/B и
   сборка Git-export прошли. Итоги и SHA доказательств —
   `VERIFICATION.json`; полные журналы остаются вне Git.
2. Код зафиксирован коммитом e26a698, оформление отчёта идёт следующим
   коммитом без изменения runtime. Публичный релиз данных доступен.
   Исторические `a14ab58`/`7c0095e` не являются SHA новой ревизии.
3. Карта имеет оговорённое ручное продолжение; independent-reference
   геометрические показатели и сравнение с прошлой SLAM-картой нельзя
   объединять в одну «точность карты».
4. Реальные личные роли, межгрупповой review и внешнее human review отчёта
   подтверждают люди. Пользовательская правка одного абзаца вывода от
   4 декабря получена и внесена; она не подменяет review всего отчёта.
5. Общая миссия G1–G5, C0…C6, системная матрица и fault suite — отдельная
   интеграционная оценка. Короткое демо G1, `/clock` smoke и offline A/B
   не являются её завершением.

## Отчёт и редактура

[Исходник отчёта](../reports/G1_REPORT.md) разбит на 11 логических страниц
и собран в PDF на 11 A4 страниц; рядом редактируемый DOCX. Его физическая
пагинация Word не измерена; нужен шрифт DejaVu Sans.
[Журнал редакторских изменений](../reports/G1_EDITORIAL_CHANGES.md) содержит
конкретные before → after, смысл и источник каждой правки. Это проверяемая
редактура инструмента и отдельная реальная пользовательская правка вывода,
без утверждения о состоявшемся внешнем human review всего отчёта.
Исходный исторический PDF сохраняется отдельно.

## Технический итог и сохранённые ограничения

Все шесть задач G1 имеют реализацию и предъявляемые материалы. Сводка
чистого экспорта — `VERIFICATION.json`. Первая attached-проверка cleanup
real не подтвердилась при функциональном PASS; неуспех сохранён, повтор
all прошёл. В clean-проверке исправлен путь фикстуры теста и дополнен
экспорт пропущенными fixture assets; исходные ошибки не удалены из логов.

Driver проверяет пять семейств по 20 эпизодов, баланс 10+10, уникальные
primary input hashes внутри случая и полные W/S timestamps. Один case
создаёт diagnostic context без summary. Первичные метрики и CI считает C++.
ATE, NEES/NIS, p95, loss и fallback совпали с историческим контролем;
RPE уточнён до t+1 с. Legacy GT bracket — 200 мс, новый benchmark — 40 мс;
output gap limit — 200 мс. Разрывы потери цензурируются.

Небольшие артефакты поздней карты входят в Git. Полный исторический
posegraph/data и журналы остаются вне Git с SHA и требуют отдельного
комплекта для глубокого аудита; он не опубликован от лица группы.
C++ повтор к независимым приближённым footprint-маскам test_0/test_1 дал
IoU 0.06576/0.11576 при jointly-known 0.4760/0.4053; mapping pass
66.5/73.176 с sim time. Это иной reference, чем старая SLAM-карта.

Текущий короткий Webots demo: 2/2 точки, 14.06 с sim / 16.295 с wall,
166 коррекций A/B, fallback 0. Текущий C++ G1 наложен на существующий
frozen simulator/safety image. Это компонентный показ, не полная миссия.
