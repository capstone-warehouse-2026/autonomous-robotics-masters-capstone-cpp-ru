# `capstone_perception` — G2: восприятие препятствий и локальная карта

Сокращения раскрыты при первом употреблении; [полный словарь терминов](../../../docs/GLOSSARY.md).

Задание: [projects/02_perception.md](../../../projects/02_perception.md), контракты: [docs/INTERFACES.md](../../../docs/INTERFACES.md), камера: [ADR 0003](../../../docs/adr/0003-g2-rgbd-camera.md).

[Демонстрация G2 в RViz](#демонстрация-g2-в-rviz) · [Запуск с записанными кадрами](#демонстрация-в-rviz-без-webots) · [Материалы эксперимента](#материалы-эксперимента-и-проверка-метрик) · [Технический отчёт G2](../../../docs/Отчет.docx)

## Как устроен узел

```
/sensors/rgb ─┐
/sensors/depth ├─ синхронизация по метке времени ─► RgbdFrame ─► PixelClassifier ─► классы пикселей ─► GridBuilder ─► /perception/obstacles
/sensors/camera_info ┘                  (+ TF камеры)        A: GeometricClassifier                    (общий для A и B)
                                                             B: CnnClassifier ─(ошибка)─► A
```

Оба метода отвечают на один вопрос — **чем является каждый пиксель** — через общий интерфейс [`PixelClassifier`](include/capstone_perception/pixel_classifier.hpp). Всё остальное общее: синхронизация входов, TF, проверка ответа, проекция в сетку, публикация и диагностика. Поэтому сравнение A и B честное: отличается только классификация.

| Файл | Кто ведёт | Что внутри |
|---|---|---|
| [`rgbd_frame.hpp`](include/capstone_perception/rgbd_frame.hpp) | общий | `RgbdFrame`: `rgb` (`CV_8UC3`, RGB), `depth` (`CV_32FC1`, м, `NaN` — нет измерения), `camera` (fx, fy, cx, cy), `base_from_camera` (поза `camera_optical_frame` в `base_link`), `stamp` |
| [`pixel_classifier.hpp`](include/capstone_perception/pixel_classifier.hpp) | общий | интерфейс и `validate_labels()` |
| [`geometric_classifier.*`](src/geometric_classifier.cpp) | **участник 1, метод A** | 3D-точки из глубины, поиск пола методом RANSAC, классификация по высоте и фильтрация шумовых кластеров |
| [`cnn_classifier.*`](src/cnn_classifier.cpp) | **участник 2, метод B** | CNN в ONNX Runtime: подготовка входа, сеть, классы пикселей; без модели узел переходит на A |
| [`models/perception_cnn.onnx`](models/perception_cnn.json) | **участник 2, метод B** | обученная модель и её карточка (данные, метрики, SHA256); кладётся `make g2-model` |
| [`grid_builder.*`](src/grid_builder.cpp) | общий | проекция классов в окно 10 × 10 м по 0.05 м |
| [`perception_node.*`](src/perception_node.cpp) | общий | подписки, TF, резервный переход, публикация, `/diagnostics` |

Изменения общих файлов — через PR с review второго участника.

## Контракт классификатора

```cpp
class PixelClassifier {
 public:
  virtual std::string name() const = 0;                     // "classical" или "learned"
  virtual cv::Mat classify(const RgbdFrame &frame) = 0;     // CV_8UC1 размера depth
};
enum class PixelClass : std::uint8_t { kFree = 0, kObstacle = 1, kUnknown = 255 };
```

- Значения — только 0, 1 или 255. Пиксель с `NaN` в глубине обязан быть `kUnknown`: свободное место без геометрии не объявляется. Узел проверяет это для каждого кадра (`validate_labels`).
- Если кадр нельзя классифицировать — бросить `std::runtime_error`. У метода B это включает резервный переход на A (счётчик `fallbacks` в `/diagnostics`); у метода A кадр пропускается, и устаревшая карта не публикуется.
- Свои параметры метод объявляет в конструкторе на узле с префиксом `classical.` или `learned.` и добавляет в [config/perception.yaml](config/perception.yaml).
- Классификатор не знает про ROS-топики и TF: всё нужное есть в `RgbdFrame`. Его можно тестировать на картинках без симулятора.

## Как из классов получается сетка

`GridBuilder` берёт каждый `pixel_stride`-й пиксель с классом `kFree` или `kObstacle` и конечной глубиной, переводит его в точку (`X = (u − cx)·z/fx`, `Y = (v − cy)·z/fy`, `Z = z`), затем через TF в `target_frame` и отдаёт голос клетке. Клетка — `100`, если голосов «препятствие» не меньше `grid.min_obstacle_points`, иначе `0`, если голосов «свободно» не меньше `grid.min_free_points`, иначе `−1`. Окно центрировано на роботе, `origin` кратен шагу сетки, препятствия не раздуваются.

## Демонстрация G2 в RViz

Стенд запускает три компонента. Webots публикует RGB, глубину, параметры камеры и её положение относительно робота. Узел G2 строит локальную карту `/perception/obstacles`. RViz показывает изображения с камеры, облако точек и карту. Координаты карты задаются относительно робота в `base_link`, поэтому для показа достаточно симулятора и пакета `capstone_perception`. Робот может стоять перед видимыми препятствиями.

Нужны Docker с Compose, Make и графический сеанс для RViz. Команды `make` выполняются **на хосте из корня репозитория**, в каталоге с `Makefile`. Команды `ros2` ниже выполняются **внутри** `make shell`. На первом запуске сборка образов может занять время. Обученная ONNX-модель B уже находится в пакете и устанавливается при сборке.

### Терминал 1. Webots

```bash
make sim-gui
```

Дождитесь загрузки склада и убедитесь, что симуляция запущена. Если окно Webots не нужно, команду можно заменить на `make sim` для фонового запуска того же источника кадров.

### Терминал 2. Классический метод A

```bash
make build PKG=capstone_perception
make shell
```

В открывшемся контейнере:

```bash
source /workspace/ros2_ws/install/setup.bash
ros2 launch capstone_perception perception.launch.py method:=classical target_frame:=base_link
```

### Терминал 3. RViz

```bash
make rviz
```

В поставляемой конфигурации **Global Options → Fixed Frame** установлен в `base_link`. Покажите преподавателю изображение **RGB**, карту глубины **Depth**, облако **Depth cloud** и слой **Obstacles** с сеткой `/perception/obstacles`. Для вида сверху можно повернуть камеру RViz или выбрать представление **TopDownOrtho** в панели Views. Сетка занимает 10 × 10 м с шагом 5 см. Значения клеток `0`, `100` и `−1` означают соответственно свободное место, препятствие и неизвестную область.

### Переключение на нейросеть B

В терминале 2 остановите узел A через `Ctrl+C`. Оставьте источник камеры и RViz работать. В том же контейнере запустите:

```bash
ros2 launch capstone_perception perception.launch.py method:=learned target_frame:=base_link
```

Карта B появляется в том же слое **Obstacles**. В логе должна появиться строка `learned: model ... perception_cnn.onnx`. Чтобы убедиться, что карту действительно строит сеть, откройте дополнительный `make shell` и выполните:

```bash
ros2 topic echo --once /diagnostics
```

В записи `perception` проверьте `method: learned`, `frames` больше нуля и `fallbacks: 0`. Увеличение счётчика `fallbacks` означает, что при ошибке B карта для кадра строилась методом A. Для A аналогично проверьте `method: classical` и рост `frames`.

### Если карта не появилась

- Если RGB и глубина пусты, проверьте, что симулятор запущен или источник replay публикует кадры. Если карта пустая при наличии изображений, проверьте `Fixed Frame = base_link` и вывод `ros2 topic echo --once /diagnostics`.
- Чтобы проверить публикацию независимо от окна RViz, выполните в дополнительном контейнере `ros2 topic hz /perception/obstacles`, пока источник кадров работает.
- При ошибке загрузки ONNX проверьте наличие `ros2_ws/src/capstone_perception/models/perception_cnn.onnx` на хосте и повторите сборку пакета. Для демонстрации B убедитесь, что после запуска есть кадры и `fallbacks: 0`.
- Открывайте Webots и RViz из графического сеанса на компьютере с Docker. Если окно Webots недоступно, используйте записанные кадры. Если графический вывод недоступен целиком, используйте сравнение через `grid_replay`.

## Демонстрация в RViz без Webots

Сохранённая запись `.rgbd` может выступать источником кадров. Скрипт воспроизводит камеру, её преобразования координат и часы симуляции. Для этого запуска используются те же команды G2 и RViz, что выше.

1. Остановите Webots и любой другой источник камеры и `/clock` для этой сессии.
2. Запустите узел A и RViz. Дождитесь, пока оба откроются.
3. Вместо терминала Webots выполните `make shell` и запустите плеер внутри контейнера:

```bash
python3 /workspace/ml/perception/play_replay.py /workspace/data/g2/grid_replay/clean.rgbd --limit 200
```

При частоте 10 кадров/с это до 20 секунд воспроизведения. После окончания остановите A и запустите B. Когда B загрузит модель, повторите команду плеера с **тем же файлом и тем же лимитом**. Так оба метода получат одну и ту же последовательность RGB-D. Плеер завершает работу по достижении лимита или конца файла.

На машине эксперимента есть также короткая запись `/workspace/data/g2/m7_smoke_replay/clean.rgbd` на 20 кадров. Записи в `data/g2` хранятся отдельно от Git. После клонирования положите готовый `clean.rgbd` в `data/g2/grid_replay/` или подготовьте запись по [инструкции экспорта](../../../ml/perception/README.md#сравнение-методов-по-клеткам-карты).

## Проверка обоих методов без графического интерфейса

При наличии собранного пакета и записанного `.rgbd` из `make shell` можно запустить оба классификатора напрямую. Оценщик обработает кадры, построит карты и выведет сводные метрики. Например, для короткой записи с шумом:

```bash
source /workspace/ros2_ws/install/setup.bash
replay=/workspace/data/g2/m7_smoke_replay/depth_noise.rgbd
output=$(mktemp -d)
ros2 run capstone_perception grid_replay "$replay" "$output/demo_A.csv" \
  --ros-args -p method:=classical
ros2 run capstone_perception grid_replay "$replay" "$output/demo_B.csv" \
  --ros-args -p method:=learned
```

Если подготовлен только полный replay, используйте `/workspace/data/g2/grid_replay/depth_noise.rgbd` вместо короткого файла. Оба прогона должны получить один и тот же файл. Для показа результата откройте [отчёт G2](../../../docs/Отчет.docx) и сравните карты **«эталон / A / B»** на кадре с шумом глубины. Фиолетовые клетки обозначают ложные препятствия. Демонстрация показывает работу восприятия. Столкновения и выполнение миссии оцениваются в отдельных совместных заездах.

## Материалы эксперимента и проверка метрик

Основная серия содержит **600 кадров с двух планировок**. Методы A (`classical`) и B (`learned`) обработали четыре варианта этих кадров и отдельный поднабор из **105 кадров с видимыми тонкими стойками**. Материалы опубликованы вместе с подробным разбором формул. [Разбор эксперимента](../../../docs/g2/README.md) · [Отчёт G2 в Word](../../../docs/Отчет.docx)

| Что показать | Где открыть |
|---|---|
| Карты эталона и обоих методов на одинаковом входе | [Исходный кадр](../../../docs/g2/images/case_clean.png) · [Слабый свет](../../../docs/g2/images/case_low_light.png) · [Шум глубины](../../../docs/g2/images/case_depth_noise.png) · [Пропуски глубины](../../../docs/g2/images/case_depth_holes.png) · [Кадр со стойками](../../../docs/g2/images/case_thin_obstacles.png) |
| Исходные RGB-ракурсы и пример эталона | [300 ракурсов test_0](../../../docs/g2/images/test_0_gallery.jpg) · [300 ракурсов test_1](../../../docs/g2/images/test_1_gallery.jpg) · [RGB, глубина и разметка пикселей](../../../docs/g2/images/reference_pixels.png) |
| Качество, ошибки, задержка и память | [IoU и false-free](../../../docs/g2/images/quality_by_scenario.png) · [Матрицы ошибок](../../../docs/g2/images/confusion_matrices.png) · [Ошибки по дальности](../../../docs/g2/images/errors_by_distance.png) · [Задержка по кадрам](../../../docs/g2/images/latency_clean.png) · [p95 и Peak RSS](../../../docs/g2/images/runtime_by_scenario.png) |
| Числа для проверки | [Сводка десяти прогонов](../../../docs/g2/data/metrics_summary.csv) · [Покадровые счётчики, манифесты и дальность](../../../docs/g2/data/runs/) · [Экспортированные клетки карт](../../../docs/g2/data/cases/) |

Для проверки при защите откройте рисунок с шумом глубины. У кадра `test_0/frame_000018` индекс `frame=18` в replay. В столбце `gt_free_pred_obstacle` у A **3 300**, у B **337**. Это клетки, которые эталон считает свободными, а алгоритм отметил занятыми. Их выделили фиолетовым на рисунке. [Список кадров](../../../docs/g2/data/runs/depth_noise.json) · [Покадровый CSV A](../../../docs/g2/data/runs/depth_noise.classical.csv) · [Покадровый CSV B](../../../docs/g2/data/runs/depth_noise.learned.csv)

Для повторного запуска используются исходные бинарные записи из локальных `data/g2/grid_replay/` и `data/g2/grid_replay_thin/`. В `docs/g2/` находятся компактные материалы для проверки метрик. Подготовка записей описана в [инструкции экспорта replay](../../../ml/perception/README.md#сравнение-методов-по-клеткам-карты).

## Метод B: CNN

`method:=learned` загружает [models/perception_cnn.onnx](models/perception_cnn.json) из пакета (или файл из `learned.model_path`) и выполняет его на CPU через ONNX Runtime (`learned.threads` потоков; ONNX Runtime 1.31.0 установлен в образе разработки). На кадр 640 × 480:

1. **Вход сети** `network_input()` — тензор 5 × 240 × 320: среднее RGB блока 2 × 2 / 255, глубина / 8 м из левого верхнего пикселя блока, маска наличия глубины. Это буквальная копия [preprocess.py](../../../ml/perception/preprocess.py), на которой сеть обучалась.
2. **Сеть** `CnnModel::run()` — логиты 3 × 240 × 320 (свободно, препятствие, неизвестно); буферы выделяются один раз при загрузке.
3. **Классы** `labels_from_logits()` — класс с наибольшим логитом переносится на свой блок 2 × 2; где глубины нет, всегда `kUnknown`. Нечисловые логиты — исключение.

Если модели нет, файл повреждён или вход/выход другой формы, узел не падает: ошибка пишется при запуске, а каждый кадр уходит в резервный классический метод (`fallbacks` в `/diagnostics`). Время кадра — `processing_ms` в `/diagnostics` (≈ 40 мс вместе с проекцией в сетку).

Как модель обучена и проверена — [ml/perception/README.md](../../../ml/perception/README.md); обновить модель в пакете — `make g2-model`.

## Тесты

```bash
make test PKG=capstone_perception
```

[test_grid_builder.cpp](test/test_grid_builder.cpp) проверяет проекцию на синтетических кадрах: клетка препятствия, `NaN` и `kUnknown` без голосов, приоритет препятствия, пороги, выравнивание окна, проверку ответа классификатора. Свои тесты метода добавлять в `test/` и в `CMakeLists.txt`.

[test_cnn_classifier.cpp](test/test_cnn_classifier.cpp) сверяет метод B на C++ с Python на эталоне из [test/data](test/data) — кадре тестового склада, который `make g2-model` прогнал через ту же модель в Python: вход сети должен совпасть до бита, логиты — до 10⁻³, классы пикселей — не более чем в 0.1 % пикселей. Ещё проверяется, что отсутствующая или повреждённая модель и кадр другого размера дают исключение (то есть резервный метод), а не падение узла. После замены модели эталон обновляется той же командой `make g2-model`.
