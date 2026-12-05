# Отчёт G5

- [Редактируемый Word](G5_Report.docx).
- [PDF для просмотра](G5_Report.pdf).
- [Текст и таблицы](report.md), [генератор Word](build_report.py).
- [Сценарии, Docker и физическая серия](../../integration/g5_acceptance/README.md).
- [Контрольные суммы использованных материалов](evidence.json).

Подготовлено 4 декабря 2026 года на основе `88550cc`, рабочая ветка
`g5/scenarios-report`. В отчёте 12 страниц: задача, EDD и дерево поведения,
DQN и обучение, пять семейств сценариев, метрики, результаты, ablation,
три неуспешных эпизода, физическая интеграция, воспроизведение и источники.
ФИО, вуз, группа, преподаватель и персональный вклад оставлены для заполнения.

## Что проверено

Нативная сборка текущих C++ исходников прошла 24 проверки алгоритмов и эпизодов,
16 проверок CLI расчёта ledger и 8 проверок полноты матрицы. Повторены 700
эпизодов: EDD, три DQN и три переобученных варианта без congestion на 100
замороженных test-сценариях. Входные хеши совпали; скрытого fallback нет.
Все поля 700 строк совпали с сохранённой серией, кроме измеряемой latency.
Артефакты повтора находятся в
`results/g5-acceptance-native-final-20261204/` и не включаются в Git.

Docker на машине подготовки отсутствует. Dockerfile и Compose подготовлены,
но их сборка и исполнение не подтверждены. Webots в этой работе не запускался;
физические числа взяты из сохранённых ноябрьских демонстраций. Команда для
160 физических эпизодов C0/C5 использует существующий стенд G6; она не означает,
что серия выполнена. Общая системная приёмка и полнота метрик G6 ещё не закрыты.

## Запуск

Из корня репозитория, после установки Docker Engine и Compose v2:

```bash
make g5-acceptance-check
# Проверка незакоммиченных изменений для разработки:
make g5-acceptance G5_ACCEPTANCE_ARGS='--allow-dirty --output results/g5-dev-01'
# После review и коммита — итоговый запуск из чистого рабочего дерева:
make g5-acceptance G5_ACCEPTANCE_ARGS='--output results/g5-release-01'
```

Каталог результата должен быть новым. Данные, модели, исходники и двоичные
файлы идентифицируются SHA256, а контейнер — image ID. Подробные требования,
нативная проверка и команды физического smoke приведены в инструкции сценариев.

## Откуда взяты числа

| Материал | Источник |
|---|---|
| Первичные результаты, события, интервалы | [isolated-v1](../../experiments/g5/isolated-v1/) |
| Split и хеши сценариев | [manifest.json](../../ml/mission/scenarios/manifest.json) |
| Выбор checkpoint, хеши шести моделей, обучение | [model_card.json](../../ros2_ws/src/capstone_mission/models/model_card.json) и CSV в том же каталоге |
| Подробный прежний разбор реализации | [G5_METHOD_B.md](../../docs/G5_METHOD_B.md) |
| Повторная проверка, CPU, RSS и latency | `results/g5-acceptance-native-final-20261204/` |
| DQN/CBS, 5 доставок | `results/warehouse-main-5b27337-dqn-cbs-20261130/physical/audit.yaml` |
| Hungarian/ECBS, 4 прибытия | `results/warehouse-main-5b27337-hungarian-ecbs-20261130/physical/audit.yaml` |
| Станции 1–6 | `results/warehouse-numbered-stations-20261130/physical/audit.yaml` |

Каталог `results` локальный и игнорируется Git. Для передачи проверяющему
артефакты нужно передавать отдельно, сохраняя их контрольные суммы. Новая
версия отчёта после нового эксперимента должна ссылаться на его фактические
артефакты, а не переименованные старые результаты.

## Источники задания и литература

1. [Оригинальное задание G5](https://github.com/Yazan-pyth/autonomous-robotics-masters-capstone-cpp-ru/blob/main/projects/05_mission.md).
2. [Протокол экспериментов](https://github.com/Yazan-pyth/autonomous-robotics-masters-capstone-cpp-ru/blob/main/docs/EXPERIMENTS.md)
   и [требования к отчёту](https://github.com/Yazan-pyth/autonomous-robotics-masters-capstone-cpp-ru/blob/main/templates/REPORT.md).
3. [Mnih et al., Human-level control through deep reinforcement learning, 2015](https://doi.org/10.1038/nature14236).
4. [Colledanchise, Ögren, Behavior Trees in Robotics and AI](https://arxiv.org/abs/1709.00084).
5. [Sharon et al., Conflict-Based Search for Optimal Multi-Agent Path Finding, 2012](https://cdn.aaai.org/ocs/ws/ws0839/5239-22791-1-PB.pdf).

Для редакторской проверки просмотрен
[Humanizer Codex](https://github.com/CaiCheng-Li/humanizer-codex/blob/main/SKILL.md).
Применены рекомендации по удалению шаблонных оборотов и сохранению фактов и
ограничений. Сторонний код не устанавливался. Это помощь в редактировании,
а не подтверждение авторства или обещание результата проверки детектором.

## Обновление документа

Изменяйте `report.md`, затем собирайте Word. Генератор использует `python-docx`
и существующие графики серии; он не рассчитывает метрики заново.

```bash
python3 reports/g5/build_report.py
# При установленном LibreOffice, после сборки Word:
libreoffice -env:UserInstallation=file:///tmp/g5-report-lo \
  --headless --convert-to pdf --outdir /tmp/g5-report-pdf reports/g5/G5_Report.docx
```

Проверяйте страницы нового PDF до замены сдаваемого файла. В этой сессии
использованы Python и LibreOffice из Codex document runtime, `render_docx.py`
из навыка `documents`, с просмотром PNG каждой страницы. Для воспроизведения
макета нужен Liberation Serif. При изменении таблиц проверьте переносы строк,
заголовки, подписи графиков и итоговый объём 8–12 страниц без приложений.
