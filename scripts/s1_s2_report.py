"""Render matched S1/S2 comparisons from saved outcomes."""
import json
import math
import random


def success(result):
    if result["terminal"] != "episode_completed":
        return 0
    if "collision_count" not in result or "delivered" not in result:
        return None
    return int(result["terminal"] == "episode_completed"
               and result["delivered"] == 6 and result["collision_count"] == 0)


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
        "# Сравнение C0–C6 на S1 и S2",
        "",
        f"Записано исходов **{len(runs)} из {len(spec['runs'])}**.",
        "",
        "Успех означает шесть доставок и отсутствие зарегистрированных столкновений. "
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
    for family in ("s1", "s2"):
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
    lines.append("Исходы, журналы и манифест серии сохранены рядом с отчётом.")
    temporary = destination.with_suffix(".tmp")
    temporary.write_text("\n".join(lines) + "\n", encoding="utf-8")
    temporary.replace(destination)
