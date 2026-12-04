"""Text of the Webots status overlay: one line per course group, from what the nodes publish.

Pure Python, no Webots or ROS imports, so tests/test_status_overlay.py can check it.
The overlay only reads topics; it never publishes and never reads ground truth.
"""

import math
import threading

# A group whose last message is older than this (real seconds) is shown as silent.
STALE_S = 3.0
SILENT = 0xFF3333
WAITING = 0x9A9A9A
HEADER = 0xFFFFFF

# Group, title, line colour. Red is reserved for silence and errors.
GROUPS = (
    ("G1", "Локализация", 0x4DA6FF),
    ("G2", "Восприятие", 0xFFA64D),
    ("G3", "Планирование", 0x5CD65C),
    ("G4", "Управление", 0xFFE14D),
    ("G5", "Миссия", 0xD98CFF),
)

# DiagnosticStatus.name of each node (see the publish_diagnostics functions of the packages).
SOURCES = {
    "g1_localization": "G1",
    "perception": "G2",
    "planning": "G3",
    "capstone_control/control_node": "G4",
    "capstone_safety/safety_monitor": "safety",
    "capstone_mission/mission": "G5",
}
ERROR = 2


def method_letter(method):
    if not method:
        return "?"
    return "A" if method == "classical" else "B"


def configuration(letters):
    """C0…C6 of README: C0 all A, C1…C5 one B in G1…G5, C6 all B; anything else is mixed."""
    if "?" in letters:
        return "C?"
    learned = [i for i, letter in enumerate(letters) if letter == "B"]
    if not learned:
        return "C0"
    if len(learned) == len(letters):
        return "C6"
    if len(learned) == 1:
        return f"C{learned[0] + 1}"
    return "смешанная"


def number(values, key, digits=0):
    try:
        value = float(values[key])
    except (KeyError, TypeError, ValueError):
        return "—"
    if not math.isfinite(value):
        return "—"
    return f"{value:.{digits}f}"


def _level(level):
    # rclpy gives the msg/byte field as a one-byte bytes object.
    return int.from_bytes(level, "little") if isinstance(level, bytes) else int(level)


class Board:
    """Latest data per source. ROS callbacks write it from their thread, the controller reads it."""

    def __init__(self):
        self._lock = threading.Lock()
        self._sources = {}
        self._pose_stamps = []
        self._pose_sigma = None
        self._pose_wall = None

    def diagnostics(self, statuses, wall):
        with self._lock:
            for status in statuses:
                source = SOURCES.get(status.name)
                if source is None:
                    continue
                values = {pair.key: pair.value for pair in status.values}
                previous = self._sources.get(source, {}).get("values", {})
                # G1 reports only on state changes: keep the method between reports.
                self._sources[source] = {"wall": wall, "level": _level(status.level),
                                         "message": status.message, "values": {**previous, **values}}

    def pose(self, stamp_s, covariance, wall):
        with self._lock:
            self._pose_stamps = [s for s in self._pose_stamps if stamp_s - 2.0 < s < stamp_s] + [stamp_s]
            variance = (covariance[0] + covariance[7]) / 2.0
            self._pose_sigma = math.sqrt(variance) if variance >= 0.0 else None
            self._pose_wall = wall

    def snapshot(self):
        with self._lock:
            stamps = self._pose_stamps
            rate = (len(stamps) - 1) / (stamps[-1] - stamps[0]) if len(stamps) > 2 and stamps[-1] > stamps[0] else None
            return ({key: dict(value) for key, value in self._sources.items()},
                    {"rate_hz": rate, "sigma_m": self._pose_sigma, "wall": self._pose_wall})


def _g1(source, pose):
    rate = "—" if pose["rate_hz"] is None else f"{pose['rate_hz']:.0f}"
    sigma = "—" if pose["sigma_m"] is None else f"{pose['sigma_m']:.2f}"
    text = f"поза {rate} Гц (время сима), σ {sigma} м"
    if source and source.get("level", 0) and source.get("message"):
        text += f" | {source['message']}"
    return text


def _g2(values):
    # "пропущено", not "отброшено": Webots R2025a draws a changing label with "кадров …, отброшено …"
    # as garbage (checked in the GUI); every other wording tried is drawn correctly.
    text = (f"кадров {number(values, 'frames')}, пропущено {number(values, 'dropped_frames')}, "
            f"{number(values, 'processing_ms')} мс")
    if number(values, "fallbacks") not in ("0", "—"):
        text += f", резерв A: {number(values, 'fallbacks')}"
    return text


def _g3(values):
    text = (f"путь {number(values, 'last_path_length_m', 1)} м, запросов {number(values, 'requests')}, "
            f"перекрытий {number(values, 'path_blocked_events')}")
    if number(values, "learned_fallbacks") not in ("0", "—"):
        text += f", резерв A: {number(values, 'learned_fallbacks')}"
    return text


def _g4(values, safety):
    text = f"v {number(values, 'out_v', 2)} м/с, ω {number(values, 'out_w', 2)} рад/с, {values.get('reason', '—')}"
    if safety:
        text += f" | safety: {safety.get('message') or '—'}"
    return text


def _g5(source, values):
    job = values.get("job_id") or "—"
    return (f"{source.get('message', '—')}: заявка {job}, доставлено {number(values, 'delivered')}"
            f" из {number(values, 'released')} выданных, до цели {number(values, 'distance_to_goal', 1)} м")


def lines(board, wall_now, sim_now):
    """Header and one (text, colour) line per group."""
    sources, pose = board.snapshot()
    letters = []
    rows = []
    for group, title, colour in GROUPS:
        source = sources.get(group)
        method = (source or {}).get("values", {}).get("method", "")
        letter = method_letter(method)
        letters.append(letter)
        last = (source or {}).get("wall")
        if group == "G1" and pose["wall"] is not None:
            last = max(last or pose["wall"], pose["wall"])
        prefix = f"{group} {title:<12} [{letter}] "
        if last is None:
            rows.append((prefix + "ожидание данных", WAITING))
            continue
        if wall_now - last > STALE_S:
            rows.append((prefix + f"нет данных {wall_now - last:.0f} с", SILENT))
            continue
        values = (source or {}).get("values", {})
        if group == "G1":
            text = _g1(source, pose)
        elif group == "G2":
            text = _g2(values)
        elif group == "G3":
            text = _g3(values)
        elif group == "G4":
            text = _g4(values, sources.get("safety"))
        else:
            text = _g5(source, values)
        error = source is not None and source.get("level", 0) >= ERROR
        if error and group != "G5" and source.get("message"):
            text += f" | {source['message']}"
        rows.append((prefix + text, SILENT if error else colour))
    episode = sources.get("G5", {}).get("values", {}).get("episode_id") or "—"
    header = (f"{episode} · {configuration(letters)} · время сима {sim_now:.0f} с", HEADER)
    return [header, *rows]
