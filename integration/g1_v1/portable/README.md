# G1 в Docker

Образ `g1-localization:hw1-v1` воспроизводит сравнение локализации A/B по записям Webots. Он содержит собранный пакет C++ для ROS 2 Jazzy, модели, карты и 100 тестовых эпизодов. По умолчанию показывается один проезд с проскальзыванием колёс; отдельно доступны полный пересчёт и проверка интерфейсов ROS 2.

## Запуск готового образа

Нужен работающий Docker с Linux-контейнерами amd64. Проверенная платформа — Linux x86-64 с процессором CPU. Устанавливать ROS 2, Webots, Git и распаковывать данные для этого запуска отдельно не требуется. В Linux с пользовательским Docker без привилегий root используйте уже настроенный контекст. Если он ещё не выбран, задайте адрес своего сокета Docker.

Скачайте `g1_localization_hw1_linux_amd64.tar.gz` и выполните команды из каталога, где он находится:

```bash
docker load -i g1_localization_hw1_linux_amd64.tar.gz
docker run --rm --network none g1-localization:hw1-v1
```

Ожидаемая строка для демонстрационного проезда:

```text
g1-test_0-slip-extra-00 [observed]: ATE A = 30.798 mm, B = 30.895 mm, B-A = +0.097 mm
```

Команда после имени образа выбирает режим. Режим `list` перечисляет эпизоды, `case` принимает идентификатор из списка, `scenario` пересчитывает один из пяти сценариев. Режим `all` выводит таблицу для всех 100 эпизодов. Режим `ros-smoke` проверяет узел C++ на тестовых входах и завершается после проверки 10 топиков, 6 связей TF и продвижения `/clock`.

```bash
docker run --rm --network none g1-localization:hw1-v1 list
docker run --rm --network none g1-localization:hw1-v1 case g1-test_0-slip-extra-00
docker run --rm --network none g1-localization:hw1-v1 scenario slip
docker run --rm --network none g1-localization:hw1-v1 all
docker run --rm --network none g1-localization:hw1-v1 ros-smoke
```

Чтобы оставить CSV, JSON, свежие траектории и журналы на компьютере, подключите каталог вывода. Каждый повтор создаёт отдельный подкаталог `g1.*`. Основные файлы — `results/per-episode.json` и `results/summary.json`. В режиме `all` таблицы содержат 20 пар на сценарий. Задержки ядра алгоритма зависят от машины и её нагрузки.

```bash
mkdir -p g1-output
docker run --rm --network none \
  --mount "type=bind,source=$PWD/g1-output,target=/out" \
  -e G1_OUTPUT_DIR=/out g1-localization:hw1-v1 all
```

## Сборка из Git

Архив находится в `docs/g1_hw1_replay.tar.zst`. Все команды ниже выполняются на хосте из корня репозитория; архив распаковывается в `.cache/g1-validation/dataset/bundle`. Нужны Git, Docker с BuildKit и `tar` с поддержкой `zstd`. Первая сборка загружает официальный базовый образ ROS 2 Jazzy с зафиксированным идентификатором содержимого. Dockerfile собирает пакет в режиме Release и выполняет его тесты. Состав методов, источник архива для нового клона и результаты описаны в [методе A](../../../docs/G1_METHOD_A.md) и [методе B](../../../docs/G1_METHOD_B.md).

```bash
mkdir -p .cache/g1-validation/dataset
tar --zstd -xf docs/g1_hw1_replay.tar.zst -C .cache/g1-validation/dataset
dataset="$(realpath .cache/g1-validation/dataset/bundle)"
(cd "$dataset" && sha256sum --quiet -c SHA256SUMS)
bash integration/g1_v1/portable/build.sh "$dataset"
docker run --rm --network none g1-localization:hw1-v1
```

Для воспроизведения исходной версии из комплекта `Mobile-robot` доступна команда `git clone --branch g1-hw1-docker-v1 g1_hw1_docker_source.bundle g1-source`. Этот тег относится к исходной версии G1; для работы с общей системой используйте текущий проект.

Методы A и B получают одинаковые сенсорные события, начальную позу и карту. Процесс локализации в готовом контейнере запускается от отдельного пользователя без доступа к эталонным позам. Полный протокол с раздельными контейнерами вывода модели и оценивания описан в [методе B](../../../docs/G1_METHOD_B.md). Образ предназначен для компонентной проверки G1 на сохранённых сенсорах и отдельной проверки ROS-интерфейса. Живая сцена Webots и командная миссия G1–G5 запускаются на другом интеграционном стенде.
