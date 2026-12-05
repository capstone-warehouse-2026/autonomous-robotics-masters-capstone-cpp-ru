"""Generate the fixed S3 (passage closure) and S4 (degraded sensing/motion) test episodes.

Both families reuse the workloads of the S1 test episodes, so every S3/S4 episode has
an S1 twin with the same seed and job order:

* S3 keeps the S1 jobs, places the stations along the same aisle 0/4/10/12 m from the start
  and closes the aisle between the 4 m and 10 m stations a few seconds after the first
  departure. Before writing, the script checks on the committed SLAM map that the
  first delivery's open route crosses the barrier, that a detour exists for every pair of
  stations, and that the robot cannot be at the barrier when it closes. The result is
  saved as s3/verification.json.
* S4 is an exact copy of the S1 episode plus a disturbance: episodes 01-05 of each layout
  get wheel slip / motion-model deviation (signs alternate, 5 negative and 5 positive in
  total), episodes 06-10 noisy depth with missing pixels.

All limits below are fixed before any S3/S4 test run. Usage from the repository root:
    python3 scripts/prepare_s3_s4.py           # write episodes and catalogs
    python3 scripts/prepare_s3_s4.py --check   # verify committed files are reproducible
"""

import argparse
import hashlib
import heapq
import json
import math
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[1]
SCENARIOS = ROOT / "ros2_ws/src/capstone_bringup/scenarios"
LAYOUTS = ("original", "test_0")

# Shared robot geometry (capstone_planning/config/planning.yaml): radius + inflation margin.
ROBOT_RADIUS_M = 0.272 + 0.05
V_MAX_M_S = 0.6  # capstone_safety/config/safety.yaml, the fastest any configuration may drive

# S3. The barrier spans the station aisle from rack to rack, inside the rack column that
# lies between the 4 m and 10 m stations. Measured on the committed SLAM maps.
S3 = {
    "original": {"center_map_xy": [5.2, 0.55], "box_size_m": [0.6, 2.4, 1.0]},
    "test_0": {"center_map_xy": [5.6, 0.625], "box_size_m": [0.6, 2.85, 1.0]},
}
S3_WEST = [4.0]
S3_EAST = [10.0, 12.0]
S3_CLOSE_S = [5.0, 5.25, 5.5, 5.75, 6.0]
S3_MIN_ACTIVATION_GAP_M = 1.0
# The first job is loaded at the start station for its pickup_service (2 s) before the robot
# may leave, so the barrier closes at least 3 s after the earliest departure.
S3_EARLIEST_DEPARTURE_S = 2.0

# S4. Disturbance window in simulation time; the mission horizon is 300 s.
S4_WINDOW_S = [8.0, 300.0]
S4_MOTION_DEVIATION = 0.15   # body moves 15% less (slip) or 15% more than the model expects
S4_MOTION_ASYMMETRY = 0.03   # one wheel deviates 3 percentage points less: induces heading drift
S4_DEPTH = {"sigma0_m": 0.01, "sigma_rel": 0.02, "pixel_dropout": 0.05,
            "holes": 6, "hole_size": 0.18}
# Sign of the motion deviation for episodes 01-05; the other layout uses the opposite signs.
S4_SIGNS = {"original": [-1, 1, -1, 1, -1], "test_0": [1, -1, 1, -1, 1]}


def relative(path):
    return str(path.relative_to(ROOT))


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def dump(value):
    return json.dumps(value, ensure_ascii=False, indent=2) + "\n"


def read_pgm(path):
    data = path.read_bytes()
    fields, offset = [], 0
    while len(fields) < 4:
        while data[offset:offset + 1].isspace():
            offset += 1
        if data[offset:offset + 1] == b"#":
            offset = data.index(b"\n", offset) + 1
            continue
        end = offset
        while not data[end:end + 1].isspace():
            end += 1
        fields.append(data[offset:end])
        offset = end
    if fields[0] != b"P5" or int(fields[3]) > 255:
        raise ValueError(f"{path}: expected an 8-bit binary PGM")
    width, height = int(fields[1]), int(fields[2])
    pixels = data[offset + 1:offset + 1 + width * height]
    return width, height, pixels


def read_map(yaml_path):
    meta = {}
    for line in yaml_path.read_text().splitlines():
        key, _, value = line.partition(":")
        meta[key.strip()] = value.strip()
    origin = [float(v) for v in meta["origin"].strip("[]").split(",")[:2]]
    width, height, pixels = read_pgm(yaml_path.parent / meta["image"])
    # Only clearly free pixels are free: unknown counts as an obstacle, as in G3.
    occupied = [[pixels[row * width + col] < 250 for col in range(width)] for row in range(height)]
    return {"resolution": float(meta["resolution"]), "origin": origin,
            "width": width, "height": height, "occupied": occupied}


class Grid:
    def __init__(self, grid_map, box=None):
        self.r = grid_map["resolution"]
        self.ox, self.oy = grid_map["origin"]
        self.w, self.h = grid_map["width"], grid_map["height"]
        occupied = [row[:] for row in grid_map["occupied"]]
        if box is not None:
            (x0, x1), (y0, y1) = box
            r0, c0 = self.cell(x0, y1)
            r1, c1 = self.cell(x1, y0)
            for row in range(max(0, r0), min(self.h, r1 + 1)):
                for col in range(max(0, c0), min(self.w, c1 + 1)):
                    occupied[row][col] = True
        reach = math.ceil(ROBOT_RADIUS_M / self.r)
        disk = [(dr, dc) for dr in range(-reach, reach + 1) for dc in range(-reach, reach + 1)
                if math.hypot(dr, dc) * self.r <= ROBOT_RADIUS_M]
        self.blocked = [[False] * self.w for _ in range(self.h)]
        for row in range(self.h):
            for col in range(self.w):
                if occupied[row][col]:
                    for dr, dc in disk:
                        rr, cc = row + dr, col + dc
                        if 0 <= rr < self.h and 0 <= cc < self.w:
                            self.blocked[rr][cc] = True

    def cell(self, x, y):
        return self.h - 1 - math.floor((y - self.oy) / self.r), math.floor((x - self.ox) / self.r)

    def point(self, cell):
        row, col = cell
        return self.ox + (col + 0.5) * self.r, self.oy + (self.h - 1 - row + 0.5) * self.r

    def free(self, x, y):
        row, col = self.cell(x, y)
        return 0 <= row < self.h and 0 <= col < self.w and not self.blocked[row][col]

    def shortest(self, start, goal):
        """8-connected A* between map points; returns (length m, list of points) or None."""
        s, g = self.cell(*start), self.cell(*goal)
        if not (self.free(*start) and self.free(*goal)):
            return None
        best, parent, queue = {s: 0.0}, {}, [(0.0, s)]
        while queue:
            _, u = heapq.heappop(queue)
            if u == g:
                break
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    v = (u[0] + dr, u[1] + dc)
                    if (dr or dc) and 0 <= v[0] < self.h and 0 <= v[1] < self.w \
                            and not self.blocked[v[0]][v[1]]:
                        cost = best[u] + math.hypot(dr, dc) * self.r
                        if cost < best.get(v, math.inf):
                            best[v], parent[v] = cost, u
                            heuristic = math.hypot(v[0] - g[0], v[1] - g[1]) * self.r
                            heapq.heappush(queue, (cost + heuristic, v))
        if g not in best:
            return None
        path = [g]
        while path[-1] != s:
            path.append(parent[path[-1]])
        return best[g], [self.point(c) for c in reversed(path)]


def barrier_box(layout):
    (cx, cy), (sx, sy, _) = S3[layout]["center_map_xy"], S3[layout]["box_size_m"]
    return (cx - sx / 2, cx + sx / 2), (cy - sy / 2, cy + sy / 2)


def verify_s3(layout, map_path):
    grid_map = read_map(map_path)
    open_grid, closed_grid = Grid(grid_map), Grid(grid_map, barrier_box(layout))
    (bx0, bx1), (by0, by1) = barrier_box(layout)
    stations = [0.0, *S3_WEST, *S3_EAST]
    pairs = []
    for a in stations:
        for b in stations:
            if a == b:
                continue
            opened = open_grid.shortest((a, 0.0), (b, 0.0))
            closed = closed_grid.shortest((a, 0.0), (b, 0.0))
            if opened is None or closed is None:
                raise SystemExit(f"S3 {layout}: no route {a} -> {b} m (open or closed)")
            crosses = any(bx0 <= x <= bx1 and by0 <= y <= by1 for x, y in opened[1])
            pairs.append({"from_x": a, "to_x": b, "open_m": round(opened[0], 2),
                          "closed_m": round(closed[0], 2), "open_route_crosses_barrier": crosses})
            if (a < bx0) != (b < bx0) and not crosses:
                raise SystemExit(f"S3 {layout}: open route {a} -> {b} m avoids the barrier")
    if not all(closed_grid.free(x, 0.0) for x in stations):
        raise SystemExit(f"S3 {layout}: a station is inside the inflated barrier")
    # The robot starts at x = 0, leaves after loading and cannot drive faster than V_MAX_M_S.
    worst_gap = bx0 - ROBOT_RADIUS_M - V_MAX_M_S * (max(S3_CLOSE_S) - S3_EARLIEST_DEPARTURE_S)
    if worst_gap < S3_MIN_ACTIVATION_GAP_M:
        raise SystemExit(f"S3 {layout}: the robot could reach the barrier before it closes")
    return {
        "map": relative(map_path), "map_sha256": sha256(map_path),
        "occupancy_sha256": sha256(map_path.with_suffix(".pgm")),
        "robot_radius_with_margin_m": ROBOT_RADIUS_M, "barrier_box_map": [[round(v, 3) for v in side] for side in barrier_box(layout)],
        "worst_case_gap_at_closure_m": round(worst_gap, 2),
        "routes": pairs,
    }


def verify_barrier_in_world(layout, entry):
    """The barrier must reach into the racks on both sides of the aisle in the Webots world."""
    spawn_x, spawn_y, _ = entry["spawn_world_xy_yaw"]
    (bx0, bx1), (by0, by1) = barrier_box(layout)
    text = (ROOT / entry["world"]).read_text(encoding="utf-8")
    below, above = -math.inf, math.inf
    for match in re.finditer(r"WarehouseRack \{(.*?)\n\}", text, re.DOTALL):
        body = match.group(1)
        if "rotation" in body:
            raise SystemExit(f"S3 {layout}: rotated racks are not supported by this check")
        x, y = (float(v) - o for v, o in zip(
            re.search(r"translation (\S+) (\S+)", body).groups(), (spawn_x, spawn_y)))
        size = re.search(r"size (\S+) (\S+)", body)
        length, depth = (float(size.group(1)), float(size.group(2))) if size else (4.0, 0.9)
        if x - length / 2 <= bx0 and bx1 <= x + length / 2:
            if y < 0:
                below = max(below, y + depth / 2)
            else:
                above = min(above, y - depth / 2)
    margin = 0.05
    if not (by0 <= below - margin and above + margin <= by1):
        raise SystemExit(f"S3 {layout}: barrier y {by0:.2f}..{by1:.2f} does not close the aisle "
                         f"{below:.2f}..{above:.2f} in {entry['world']}")
    return [round(below, 3), round(above, 3)]


def s1_episodes(catalog, layout):
    for entry in catalog[layout]["episodes"]:
        path = ROOT / entry["path"]
        if sha256(path) != entry["sha256"]:
            raise SystemExit(f"S1 episode changed since its catalog: {path}")
        yield json.loads(path.read_text(encoding="utf-8"))


def s3_episode(layout, index, s1):
    first_drop = s1["jobs"][0]["dropoff"]
    first = s1["jobs"][0]
    if (first["pickup"] != s1["initial_station"] or first["release_time"] != 0
            or first["pickup_service"] < S3_EARLIEST_DEPARTURE_S):
        raise SystemExit(f"{s1['episode_id']}: the first job must be loaded at the start at t = 0")
    east = S3_EAST[index % 2]  # alternate the far station of the first delivery
    others = iter([*S3_WEST, *(x for x in S3_EAST if x != east)])
    positions = {s1["initial_station"]: 0.0, first_drop: east}
    for station in sorted(s["id"] for s in s1["stations"]):
        if station not in positions:
            positions[station] = next(others)
    episode_id = f"s3-{layout}-{index + 1:02}"
    return {
        "schema_version": 1, "episode_id": episode_id, "split": "test",
        "family": "passage_blockage", "layout_id": layout, "seed": s1["seed"],
        "paired_s1_episode": s1["episode_id"], "horizon": s1["horizon"],
        "initial_station": s1["initial_station"],
        "stations": [{"id": sid, "x": positions[sid], "y": 0.0, "yaw": 0.0}
                     for sid in sorted(positions)],
        "jobs": s1["jobs"],
        "blockage": {"close_sim_s": S3_CLOSE_S[index % len(S3_CLOSE_S)], **S3[layout]},
    }


def s4_episode(layout, index, s1):
    episode = dict(s1, episode_id=f"s4-{layout}-{index + 1:02}", family="degraded_sensing_motion",
                   paired_s1_episode=s1["episode_id"])
    start, end = S4_WINDOW_S
    if index < 5:
        sign = S4_SIGNS[layout][index]
        main = 1 + sign * S4_MOTION_DEVIATION
        other = 1 + sign * (S4_MOTION_DEVIATION - S4_MOTION_ASYMMETRY)
        left, right = (main, other) if index % 2 == 0 else (other, main)
        episode["disturbance"] = {"type": "motion", "start_sim_s": start, "end_sim_s": end,
                                  "sign": sign, "left_ratio": round(left, 4),
                                  "right_ratio": round(right, 4)}
    else:
        episode["disturbance"] = {"type": "depth", "start_sim_s": start, "end_sim_s": end,
                                  **S4_DEPTH, "seed": s1["seed"]}
    return episode


def build():
    s1_catalog = json.loads((SCENARIOS / "s1/catalog.json").read_text(encoding="utf-8"))
    files, catalogs, verification = {}, {"s3": {}, "s4": {}}, {}
    for layout in LAYOUTS:
        map_path = ROOT / s1_catalog[layout]["map"]
        verification[layout] = verify_s3(layout, map_path)
        verification[layout]["world"] = s1_catalog[layout]["world"]
        verification[layout]["world_sha256"] = s1_catalog[layout]["world_sha256"]
        verification[layout]["world_aisle_y_map"] = verify_barrier_in_world(layout, s1_catalog[layout])
        for index, s1 in enumerate(s1_episodes(s1_catalog, layout)):
            for family, make in (("s3", s3_episode), ("s4", s4_episode)):
                episode = make(layout, index, s1)
                path = SCENARIOS / family / f"{episode['episode_id']}.json"
                text = dump(episode)
                files[path] = text
                catalogs[family].setdefault(layout, []).append(
                    {"path": relative(path), "sha256": hashlib.sha256(text.encode()).hexdigest()})
    for family, catalog in catalogs.items():
        files[SCENARIOS / family / "catalog.json"] = dump(catalog)
    files[SCENARIOS / "s3/verification.json"] = dump(verification)
    return files


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--check", action="store_true", help="fail if committed files differ")
    args = parser.parse_args()
    files = build()
    if args.check:
        stale = [relative(p) for p, text in files.items()
                 if not p.is_file() or p.read_text(encoding="utf-8") != text]
        if stale:
            print("Stale S3/S4 files:", *stale, sep="\n  ", file=sys.stderr)
            return 1
        print(f"S3/S4 scenarios are reproducible ({len(files)} files).")
        return 0
    for path, text in files.items():
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8")
    print(f"Wrote {len(files)} files.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
