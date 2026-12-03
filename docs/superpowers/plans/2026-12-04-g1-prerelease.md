# G1 Prerelease Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans. Steps use checkbox syntax for tracking.

**Goal:** Подготовить G1 к честной воспроизводимой сдаче по исходному заданию.

**Architecture:** Сохранить C++ EKF/ICP и замороженную MLP, исправить доказанные
ошибки локальными регрессиями. Отделить build/inference/scoring и сформировать
отчёт из проверенных артефактов без доступа inference к GT.

**Tech Stack:** C++17, ROS 2 Jazzy, Ubuntu 24.04 Docker, Python для данных и отчётов.

**Spec:** `docs/superpowers/specs/2026-12-04-g1-prerelease-design.md`.

## Global Constraints

- Upstream `98b304b0040341a587e7e271355dcaacd3fc7409` — только чтение.
- Не удалять чужие изменения и не менять чужие процессы/контейнеры.
- Не менять test split, модели и правила отбора после просмотра результатов.
- Все изменения формата интерфейсов требуют отдельного согласования; здесь
  сохраняются существующие сообщения, топики и владельцы TF.
- Большие данные, веса, логи и сборки не коммитятся.

## Review Focus

- Поток поз 10 Гц не должен скрывать длительную потерю локализации.
- Обрезанные A/B выходы не должны считаться полными парными эпизодами.
- GT внутри `.cache` checkout не должен попадать в inference-контейнер.
- Малый rewind `/clock` и пропадание датчиков требуют reset/диагностики.
- Старые результаты и реальная ручная редактура должны быть отделены от
  свежих проверок и внешнего human review.

### Task 1: Зафиксировать требования и исходное состояние

**Files:** этот план, design, `docs/g1/UPSTREAM_REQUIREMENTS.json`.
**Interfaces:** immutable upstream SHA, SHA-256 прочитанных документов.

- [x] Создать и активировать `g1_prerelease`, сохранить dirty baseline.
- [x] Проверить шесть задач G1 и локальные отличия требований.
- [x] Сохранить provenance требований и конкретную матрицу приёмки.

### Task 2: Исправить оценку непрерывной потери и полноты A/B

**Files:** G1 eval/batch и localization_metrics в `capstone_benchmark`, их тесты.
**Interfaces:** прежние CSV/JSON и CLI; определения метрик исходного задания.

- [x] Добавить RED-регрессии для 10 Гц, длинного gap и обрезанной пары.
- [x] Разделить GT interpolation gap и cadence выходного ряда; запретить
  формальную полноту для неполных A/B эпизодов.
- [x] Выполнить узкие и полные тесты benchmark в Jazzy Docker.

### Task 3: Изолировать воспроизведение и инструменты показа

**Files:** `integration/g1_v1/evaluate_course.sh`, тесты wrapper и README.
**Interfaces:** прежний `evaluate_course.sh DATASET OUTPUT [args]`.

- [x] Добавить RED-проверку dataset/truth внутри checkout.
- [x] Отдельно собирать из минимального source export; inference монтирует
  только входы, модели, executable/driver и результаты. GT — только score.
- [x] Проверить негативный GT probe, shell syntax и компонентный replay.

### Task 4: Проверить runtime reset и живую диагностику

**Files:** `capstone_localization` node/core и ROS-тесты.
**Interfaces:** сохранить `/clock`, pose/odom/TF и `/diagnostics`.

- [x] Воспроизвести малый rewind и диагностику при отсутствии scan.
- [x] Исправить подтверждённые дефекты без изменения моделей A/B.
- [x] Выполнить тесты localization и mock/real/replay contracts.

### Task 5: Подготовить отчёт и проверяемый release

**Files:** `docs/g1/`, `docs/reports/`, `docs/G1_INTEGRATION.md`,
`ml/localization/g1_course_submission.md`.
**Interfaces:** матрица 6 задач, фактические SHA и результаты, source report.

- [x] Проверить SHA данных/моделей/карт, training split и исходные результаты.
- [x] Составить отчёт по шаблону с A/B, CI, ablation, стоимостью, тремя
  неуспехами и точными ограничениями SLAM/общей системы.
- [x] Внести конкретные редакторские правки и сохранить их журнал.
- [x] Перепроверить выводы свежими тестами, выполнить независимый review.
- [x] При подтверждённом авторстве закоммитить только относящиеся к задаче
  файлы; подготовить `g1/release` и команды показа без публикации upstream.

## Ход работы

- 2026-12-04: ветка создана от `49bff17cd28353c7e46487de25a7080563a16c9a`.
  Dirty baseline: четыре tracked integration-скрипта и untracked G1 tools,
  report builder, DOCX. Их происхождение сохранено, общего `git add .` нет.
- 2026-12-04: подтверждены дефекты cadence/loss, неполной пары и mount всего
  checkout в inference. Docker Desktop запущен штатной CLI-командой;
  доступность engine и тесты проверяются отдельно.
- 2026-12-04: имя/email для Git запрошены у пользователя; пока коммитов нет.

- 2026-12-04: подпись подтверждена историей коммитов/VS Code и сообщена
  пользователю до настройки: DarkDoll / GitHub noreply. Runtime/tools
  зафиксированы в 3aed005, артефакты LF в 34c2a05, тест read-only в e26a698.
- 2026-12-04: чистый export e26a698 сверён побайтово с 213 Git blobs;
  59 colcon entries, ML36 (3 optional skips), integration20 (2 opt-in skips),
  demo20, mapping6 и три smoke прошли. Renderer7 отдельно прошёл с deps.
- 2026-12-04: 100 эпизодов / 420 replay, строгая матрица и timing support;
  модели seed7 воспроизведены без замены. Текущий Webots A/B прошёл2точки,
  166 коррекций каждого метода, fallback0. Отчёт11PDFстраниц и DOCX.
- 2026-12-04: реальная пользовательская правка вывода внесена; исходные
  отрицательные результаты сохранены в профильных разделах. Автоматический
  review четырёх важных дефектов закрыт RED→GREEN. Human peer review и
  общая система не объявляются выполненными этим компонентным показом.
- 2026-12-04: branch g1/release создан; финальный указатель включает
  отчёт/матрицу/provenance. Рабочей остаётся g1_prerelease. Большие данные
  и исходный пользовательский DOCX сохранены вне новых Git commits.
