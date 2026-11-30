# `capstone_perception` — G2: восприятие препятствий и локальная карта

Сокращения раскрыты при первом употреблении; [полный словарь терминов](../../../docs/GLOSSARY.md).

Задание: [projects/02_perception.md](../../../projects/02_perception.md), контракты: [docs/INTERFACES.md](../../../docs/INTERFACES.md), камера: [ADR 0003](../../../docs/adr/0003-g2-rgbd-camera.md).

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
| [`geometric_classifier.*`](src/geometric_classifier.cpp) | **участник 1, метод A** | сейчас заглушка: все пиксели `kUnknown` |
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

## Запуск

Симулятор в одном терминале (`make sim` или `make sim-gui`), в другом:

```bash
make build PKG=capstone_perception
make shell
```

В контейнере (пока G1 не публикует `odom`, сетка строится в `base_link`):

```bash
ros2 launch capstone_perception perception.launch.py method:=classical target_frame:=base_link
```

RGB, глубина и CameraInfo по-прежнему синхронизируются по точной метке времени.
Синхронизированный набор передаётся отдельному потоку обработки. Пока он занят,
хранится только один ожидающий набор: каждый новый полный набор заменяет его.
В `/diagnostics` счётчик `superseded_frames` показывает такие замены,
а `dropped_frames` — кадры, отклонённые при обработке.

Проверка: `ros2 topic hz /perception/obstacles`, `ros2 topic echo /diagnostics`, карта — в `make rviz` (дисплей «Obstacles»). Пока метод A — заглушка, с `method:=classical` вся сетка `−1`.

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
