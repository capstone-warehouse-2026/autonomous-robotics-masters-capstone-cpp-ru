"""Render matched S1–S4 comparisons from saved outcomes."""
import json
import math
import random


def success(result):
    if result["terminal"] != "episode_completed":
        return 0
    if "collision_count" not in result or "delivered" not in result:
        return None
    return int(result["terminal"] == "episode_completed"
               and result["delivered"] == result.get("expected_jobs", 6) and result["collision_count"] == 0)


def wilson(values):
    n = len(values)
    if not n:
        return "—"
    z = 1.95996398454
    mean = sum(values) / n
    scale = 1 + z * z / n
    center = (mean + z * z / (2 * n)) / scale
    half = z * math.sqrt(mean * (1 - mean) / n + z * z / (4 * n * n)) / scale
    return f"{sum(values)}/{n} [{100 * (center - half):.1f}%; {100 * (center + half):.1f}%]"


def paired(values):
    if not values:
        return "—"
    n = len(values)
    delta = f"{100 * sum(values) / n:+.1f} п.п. (n={n})"
    if n == 20:
        rng = random.Random(1702)
        samples = sorted(100 * sum(rng.choices(values, k=n)) / n for _ in range(10_000))
        delta += f" [{samples[249]:+.1f}; {samples[9749]:+.1f}]"
    return delta


def render(directory, destination):
    spec = json.loads((directory / "series.json").read_text())
    runs = {}
    for episode, profile in spec["runs"]:
        record = directory / f"{episode}-{profile}.json"
        if record.is_file():
            runs[episode, profile] = json.loads(record.read_text())
    lines = [
        "# Сравнение C0–C6 на сценариях S1–S4",
        "",
        f"Записано исходов **{len(runs)} из {len(spec['runs'])}**.",
        "",
        "Успех означает выполнение всех заявок и отсутствие зарегистрированных столкновений. "
        "Доли приведены с 95% интервалом Уилсона. Δ рассчитана по совпадающим эпизодам "
        "с C0. Для двадцати пар дан 95% парный bootstrap-интервал.",
        "",
        "Столкновения и расстояние рассчитаны на прогонах с физической записью Webots. "
        "Новое касание выше 4 см от пола считается одним событием. Пропуски измерений "
        "указаны отдельно. Клиренс, задержки компонентов и число вмешательств защиты "
        "в эту сводку пока не входят.",
        "",
    ]
    if spec["dirty"]:
        lines.extend(["Серия запущена из рабочей копии с незакоммиченными изменениями.", ""])
    for family in ("s1", "s2", "s3", "s4"):
        entries = [(ep, c) for ep, c in spec["runs"] if ep.startswith(family + "-")]
        if not entries:
            continue
        lines.extend([
            f"## {family.upper()}",
            "",
            "| Профиль | Исходы | Успех [95% ДИ] | Δ к C0 | Доставлено в срок / выпущено | "
            "Столкновения | Путь, среднее м | Таймауты | Без физической записи |",
            "|---|---:|---|---|---:|---:|---:|---:|---:|",
        ])
        for i in range(7):
            profile = f"C{i}"
            ids = [ep for ep, c in entries if c == profile]
            if not ids:
                continue
            observed = {ep: runs[ep, profile] for ep in ids if (ep, profile) in runs}
            scores = [score for run in observed.values() if (score := success(run)) is not None]
            reference = [(success(run), success(runs[ep, "C0"]))
                         for ep, run in observed.items() if (ep, "C0") in runs]
            diffs = [a - b for a, b in reference if a is not None and b is not None]
            physical = [run for run in observed.values() if "collision_count" in run]
            deliveries = [run for run in observed.values() if "on_time" in run]
            collisions = str(sum(run["collision_count"] for run in physical)) if physical else "—"
            distance = f"{sum(run['distance_m'] for run in physical) / len(physical):.2f}" if physical else "—"
            due = (f"{sum(run['on_time'] for run in deliveries)}/{sum(run['released'] for run in deliveries)}"
                   if deliveries else "—")
            delta = paired(diffs) if i else "—"
            timeouts = sum("timeout" in run["terminal"] or "timeout" in run.get("reason", "")
                           for run in observed.values())
            lines.append(f"| {profile} | {len(observed)}/{len(ids)} | {wilson(scores)} | "
                         f"{delta} | {due} | {collisions} | {distance} | {timeouts} | {len(observed)-len(physical)} |")
        lines.append("")
    lines.extend(encounters(spec, runs))
    lines.extend(degradation_vs_s1(spec, runs))
    lines.append("Исходы, журналы и манифест серии сохранены рядом с отчётом.")
    temporary = destination.with_suffix(".tmp")
    temporary.write_text("\n".join(lines) + "\n", encoding="utf-8")
    temporary.replace(destination)


def degradation_vs_s1(spec, runs):
    """S4 against its S1 twin: same layout, seed, stations and jobs, one disturbance added."""
    pairs = [(ep, c) for ep, c in spec["runs"] if ep.startswith("s4-")]
    if not pairs:
        return []
    lines = [
        "## Падение качества S4 относительно S1",
        "",
        "Каждый эпизод S4 повторяет эпизод S1 с тем же номером, но с возмущением: "
        "01–05 — проскальзывание и отклонение модели движения, 06–10 — шум и пропуски "
        "глубины. Δ — разность долей успеха S4 − S1 по совпадающим парам.",
        "",
        "| Профиль | Возмущение | Пары | Успех S1 | Успех S4 | Δ S4 − S1 | Доставки в срок S1 → S4 |",
        "|---|---|---:|---:|---:|---|---|",
    ]
    for i in range(7):
        profile = f"C{i}"
        for kind in ("motion", "depth"):
            matched = []
            for ep, c in pairs:
                twin = "s1-" + ep[3:]
                if c != profile or (ep, c) not in runs or (twin, c) not in runs:
                    continue
                if runs[ep, c].get("disturbance") != kind:
                    continue
                matched.append((runs[twin, c], runs[ep, c]))
            if not matched:
                continue
            base = [success(a) for a, _ in matched]
            hit = [success(b) for _, b in matched]
            diffs = [b - a for a, b in zip(base, hit) if a is not None and b is not None]
            def share(values):
                values = [v for v in values if v is not None]
                return f"{sum(values)}/{len(values)}" if values else "—"
            def due(runs_):
                return f"{sum(r.get('on_time', 0) for r in runs_)}/{sum(r.get('released', 0) for r in runs_)}"
            label = "движение" if kind == "motion" else "глубина"
            lines.append(f"| {profile} | {label} | {len(matched)} | {share(base)} | {share(hit)} | "
                         f"{paired(diffs)} | {due([a for a, _ in matched])} → {due([b for _, b in matched])} |")
    lines.append("")
    return lines


# Centre distance below which the S2 box counts as met: robot radius 0.272 m + box half
# diagonal 0.37 m + 0.86 m of reaction space. Fixed before the test runs.
ENCOUNTER_DISTANCE_M = 1.5


def encounters(spec, runs):
    """S2 and S3 only prove something if the robot actually meets the box or the barrier."""
    lines = []
    for family, key, title in (
            ("s2", "min_robot_obstacle_distance_m", "S2: встреча с движущимся коробом"),
            ("s3", "robot_barrier_distance_at_closure_m", "S3: положение робота при перекрытии")):
        rows = []
        for i in range(7):
            profile = f"C{i}"
            values = [runs[ep, c][key] for ep, c in spec["runs"]
                      if c == profile and ep.startswith(family + "-") and (ep, c) in runs
                      and key in runs[ep, c]]
            if not values:
                continue
            if family == "s2":
                met = sum(v < ENCOUNTER_DISTANCE_M for v in values)
                rows.append(f"| {profile} | {len(values)} | {met}/{len(values)} | {min(values):.2f} | "
                            f"{sorted(values)[len(values) // 2]:.2f} |")
            else:
                rows.append(f"| {profile} | {len(values)} | — | {min(values):.2f} | "
                            f"{sorted(values)[len(values) // 2]:.2f} |")
        if not rows:
            continue
        header = ("Встреча — минимальное расстояние между центрами робота и короба меньше "
                  f"{ENCOUNTER_DISTANCE_M} м. Эпизоды без встречи остаются в статистике, но "
                  "показывают, что для этой конфигурации S2 не отличается от S1."
                  if family == "s2" else
                  "Расстояние от центра робота до центра барьера в момент перекрытия. "
                  "Барьер не должен появляться на роботе.")
        lines.extend([f"## {title}", "", header, "",
                      "| Профиль | Эпизоды | Встреча | Мин., м | Медиана, м |",
                      "|---|---:|---:|---:|---:|", *rows, ""])
    return lines
