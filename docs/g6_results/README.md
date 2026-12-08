# Артефакты серии S3/S4 `s3-s4-final3`

Серия выполнена на ноутбуке G6 в headless Webots R2025a + ROS 2 Jazzy в Docker.
Исходники: ревизия `fb66a1d`, образы `capstone-autonomy:local` и
`capstone-simulator:local`. Манифест с хешами каталога и исходного дерева —
`s3_s4_final3_manifest.json`.

Постановка: S3 и S4, по 10 тестовых эпизодов `test_0`, профили C0, C2, C3, C4, C5;
300 с симуляционного времени на эпизод; порядок перемешан `random.Random(1701)`. Итог —
61/100 успешных эпизодов.

## Файлы

| Файл | Размер | Что внутри |
|---|---:|---|
| `s3_s4_final3_report.md` | 2.6 КБ | отчёт агрегатора: успех, Wilson CI, доставки, путь, столкновения |
| `s3_s4_final3_episodes.csv` | 12 КБ | 100 строк: исход, причина, доставки, столкновения, путь, время |
| `s3_s4_final3_summary.csv` | 1.1 КБ | сводка по сценарию и профилю + строка ALL |
| `s3_s4_final3_outcomes.json` | 38 КБ | те же 100 исходов в JSON, как их записал раннер |
| `s3_s4_final3_manifest.json` | 13 КБ | commit, хеши, список 100 прогонов, headless |
| `figures/` | 70 КБ | графики успеха и причин отказов для отчёта |
| `s3_s4_final3_full.tar.xz` | 25 МБ | все 100 каталогов эпизодов: `autonomy.log`, `events.csv`, `mission.json`, `physical.csv`, `g1-performance.csv`, `g4-performance.csv`, `diagnostics.yaml`, `blockage.csv` и т.д. |

Сырые каталоги без сжатия (325 МБ) лежат в `results/s3-s4-final3/` и в git не входят
(`results/*` в `.gitignore`). Архив — полная сжатая копия этих каталогов.

## Контрольные суммы

```text
994157c3665fd61f5cd12a7d42589a791c22b896bfb0b9bff8ca0b011dcbfb75  s3_s4_final3_full.tar.xz
e171ef0749523c288bf7cd944962ef4dd064175fcb44c2e55a7544ec59a3cd17  s3_s4_final3_outcomes.json
895396d95301d208fc1b0cb5979f558db56d9ddc2d6e24f9cc36099b5b0b3411  s3_s4_final3_episodes.csv
6865a31ff6756b24dc4d8fadcb55c28b75c7af8de9be6f14d38d81788acb7841  s3_s4_final3_summary.csv
0ba6fd3173737d97eb2ac7a27055a035a8019a37c7732776028c29ced5e53eca  s3_s4_final3_manifest.json
d8abbda9eaa2d232c1f0ddd16e3c697dfe4d77f9928b8d70836dab233f533284  s3_s4_final3_report.md
```

## Как воспроизвести

Полный отчёт: [INTEGRATION_REPORT.md](../INTEGRATION_REPORT.md) и [.docx](../INTEGRATION_REPORT.docx). Коротко:

```bash
python3 scripts/run_s1_series.py --out results/s3-s4-final3 \
  --families S3 S4 --profiles C0 C2 C3 C4 C5 \
  --episodes s3-test_0-01 ... s4-test_0-10 --headless --no-rviz
```

## Оговорки

- Серия один раз прервалась перезагрузкой хоста на 16-м прогоне; неполный эпизод
  перезапущен, готовые исходы не пересчитывались.
- C1 и C6 не входили в эту серию: она ограничена профилями C0, C2–C5. Обученная локализация G1 (MLP-ковариация) описана отдельно.
- C4 использует обученный PPO (`ppo_policy.onnx`); 0/20 и 3 столкновения — свойство
  политики, а не заглушка.
- Столкновения считаются по физической записи Webots: новое касание выше 4 см от пола.
