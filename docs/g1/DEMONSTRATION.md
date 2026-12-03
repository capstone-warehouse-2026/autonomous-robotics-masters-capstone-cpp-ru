# Показ G1 преподавателю

Исходное задание зафиксировано в [UPSTREAM_REQUIREMENTS.json](UPSTREAM_REQUIREMENTS.json).
Его репозиторий используется только для чтения. Проверяемая рабочая версия —
`g1_prerelease`; `g1/release` служит фиксированным снимком показа. Различать
два алгоритма отдельными ветками не требуется: оба выбираются конфигурацией
и выполняются на одном входе. После обновления показываемой версии следует
снова записать SHA, а не считать имя ветки идентификатором эксперимента.

## Данные и окружение

Ubuntu 24.04 / ROS 2 Jazzy в Docker Linux amd64, CPU; GPU для replay не нужен.
Из чистой копии сначала получить внешний `g1_hw1_replay.tar.zst` по
[инструкции сдачи](../../ml/localization/g1_course_submission.md). SHA-256
архива: `1cf67ac8912fb4b6d7dc9671b0f4f22fc01ab29cc68599ddb87637f6fcc8ce70`.
Данные, веса и исторические PDF не хранятся в Git. Распаковать архив и задать:

```bash
dataset=/absolute/path/to/bundle
(cd "$dataset" && sha256sum --quiet -c SHA256SUMS)
git branch --show-current
git rev-parse HEAD
docker compose --profile dev build dev
```

В Git Bash на Windows перед командами Docker:

```bash
export MSYS_NO_PATHCONV=1 MSYS2_ARG_CONV_EXCL='*'
```

Использовать настоящий Git Bash, а не alias `bash` на отсутствующий WSL
Ubuntu. `evaluate_course.sh` сам преобразует bind source через `cygpath`.
Образ `capstone-dev:local` должен быть собран для текущих зависимостей;
`G1_COURSE_IMAGE` позволяет выбрать иной уже проверенный Jazzy dev image.

## Последовательность показа

1. Открыть [матрицу шести задач](ACCEPTANCE.md),
   [отчёт](../reports/G1_REPORT.md), [карточку модели](MODEL_CARD.md) и
   [журнал авторских правок](../reports/G1_EDITORIAL_CHANGES.md).
   Показать математику, контракт TF и provenance записей.
2. Запустить тесты и контракт без Webots:

   ```bash
   make test PKG=capstone_localization
   make test PKG=capstone_benchmark
   bash integration/g1_v1/check_course_smoke.sh all
   ```

   Ожидаются три `PASS G1 v1`, естественное завершение контейнеров с кодом 0
   и `cleanup=yes`. Это контракт синтетики, а не результат эксперимента.
3. Предложить выбрать любой эпизод из `inputs/index.json`. Например:

   ```bash
   bash integration/g1_v1/evaluate_course.sh "$dataset" ./g1-selected \
     --case g1-test_0-slip-extra-00
   ```

   Показать `predictions/*/*/{A,B,B-no-history}.csv`, SHA карты/моделей,
   `results/per-episode.json`, принятие ICP, R, NIS и fallback. Вывод
   `Scored 1 held-out episodes using C++` означает оценку одного эпизода,
   а не полный A/B. Сетевой доступ отключён, GT не монтируется.
4. Показать все 100 эпизодов и абляцию:

   ```bash
   bash integration/g1_v1/evaluate_course.sh "$dataset" ./g1-all --jobs 3
   ```

   На проверенной машине это занимает несколько минут со сборкой. В
   `results/summary.json` по 20 пар на каждый из пяти случаев. Для dropout
   первичная ошибка считается в заранее заданном окне; controls intact/gap
   сохранены. Все эпизоды и неуспехи остаются в наборе. Поле
   `diagnostic_only` у старого `--paired` сообщает, что именно этот CLI
   не проверяет идентичность эпизодов; provenance пары находится в индексе
   набора. Самостоятельную строгую проверку ряда предоставляет G1 batch
   evaluator пакета benchmark.
5. Разобрать три ошибки и SLAM отдельно. В отчёте указаны case IDs и
   защитные остановки. Для карты показать PGM/YAML, параметры, posegraph,
   четыре реальные петли и ручное продолжение после остановки. IoU к
   прежней SLAM-карте и приближённая оценка к геометрии имеют разные reference.

Каждый повтор требует нового каталога результатов. Сохранить SHA кода,
image ID, source/driver hashes и журналы. Веса и selection по test не менять.

## Графический показ

Отдельная [Webots-демонстрация](../../integration/g1_v1/webots-demo/README.md)
показывает A/B на одном роботе; [памятка RViz](../../rviz/G1_VIEWER.md)
объясняет слои. Она использует ограниченный тестовый контроллер и G4 safety,
не заменяет миссию G1–G5. Сначала убедиться, что на хосте нет чужой сцены.
Windows требует отдельной настройки X11/WSLg; offline replay работает без GUI.

## Что подтверждается людьми

Автор текущих коммитов — `DarkDoll` / `DarkDo11`. Конкретная человеческая
правка к выводу отчёта получена 4 декабря 2026 года и сохранена в журнале.
Это не внешнее межгрупповое review. Фактические роли, review другого
участника и индивидуальную защиту нельзя заменить автоматическим чек-листом.
Общая миссия, C0…C6 и системная серия относятся к интеграционной приёмке.
