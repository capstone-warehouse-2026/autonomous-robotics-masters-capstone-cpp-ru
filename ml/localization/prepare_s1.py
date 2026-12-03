"""Materialize the S1 test worlds, reference maps and mission manifests."""
import hashlib
import itertools
import json
import math
import random
import re
from pathlib import Path

from prepare_capture_worlds import ROOT, build_layout, prepare, route_clearance, top_level_nodes

WORLD_DIR = ROOT / "simulation/worlds"
MAP_DIR = ROOT / "ros2_ws/src/capstone_localization/maps/s1"
EPISODE_DIR = ROOT / "ros2_ws/src/capstone_bringup/scenarios/s1"
RESOLUTION = 0.05
RELEASE_TIMES = (0, 20, 50, 80, 120, 160)
STATION_SPACING = 1.0
REQUIRED_CLEARANCE = 0.65


def json_file(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n")


def relative(path):
    return path.relative_to(ROOT).as_posix()


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def station_row(nominal, rects, half_x, half_y):
    offsets = sorted(itertools.product(range(-30, 31), repeat=2),
                     key=lambda pair: pair[0] ** 2 + pair[1] ** 2)
    for i, j in offsets:
        x, y = round(nominal[0] + i / 10, 4), round(nominal[1] + j / 10, 4)
        for dx, dy in ((1, 0), (0, 1), (-1, 0), (0, -1)):
            sites = [(round(x + dx * k * STATION_SPACING, 4),
                      round(y + dy * k * STATION_SPACING, 4)) for k in range(4)]
            clearance = route_clearance(sites, rects, half_x, half_y)
            if clearance >= REQUIRED_CLEARANCE:
                return sites, clearance
    raise ValueError("no corridor for four S1 stations at the required clearance")


def write_map(path, half_x, half_y, rects, spawn):
    width = math.ceil(2 * half_x / RESOLUTION) + 2
    height = math.ceil(2 * half_y / RESOLUTION) + 2
    origin_x, origin_y = -half_x - RESOLUTION, -half_y - RESOLUTION
    pixels = bytearray()
    pad = RESOLUTION / 2
    for row in range(height - 1, -1, -1):
        y = origin_y + (row + 0.5) * RESOLUTION
        for col in range(width):
            x = origin_x + (col + 0.5) * RESOLUTION
            occupied = (abs(x) + pad >= half_x or abs(y) + pad >= half_y or any(
                left - pad <= x <= right + pad and bottom - pad <= y <= top + pad
                for left, bottom, right, top in rects
            ))
            pixels.append(0 if occupied else 254)
    path.write_bytes(f"P5\n{width} {height}\n255\n".encode() + pixels)
    metadata = path.with_suffix(".yaml")
    json_file(metadata, {
        "image": path.name, "mode": "trinary", "resolution": RESOLUTION,
        "origin": [origin_x - spawn[0], origin_y - spawn[1], 0.0],
        "negate": 0, "occupied_thresh": 0.65, "free_thresh": 0.196,
    })
    return metadata


def make_jobs(scenario_seed):
    rng = random.Random(scenario_seed)
    current = 0
    jobs = []
    for index, release in enumerate(RELEASE_TIMES, 1):
        drop = rng.choice([station for station in range(4) if station != current])
        jobs.append({
            "id": f"job_{index}", "pickup": f"station_{current}", "dropoff": f"station_{drop}",
            "release_time": release, "due_time": release + 120,
            "pickup_service": 2, "dropoff_service": 2,
        })
        current = drop
    return jobs


def write_episodes(layout_id, first_seed, stations):
    episodes = []
    signatures = set()
    for index in range(10):
        episode_id = f"s1-{layout_id}-{index + 1:02}"
        seed = first_seed + index
        jobs = make_jobs(seed)
        signature = tuple(job["dropoff"] for job in jobs)
        if signature in signatures:
            raise ValueError(f"duplicate workload in {episode_id}")
        signatures.add(signature)
        path = EPISODE_DIR / f"{episode_id}.json"
        json_file(path, {
            "schema_version": 1, "episode_id": episode_id, "split": "test",
            "family": "static_warehouse", "layout_id": layout_id, "seed": seed,
            "horizon": 300, "initial_station": "station_0",
            "stations": stations,
            "jobs": jobs,
        })
        episodes.append({"path": relative(path), "sha256": sha256(path)})
    return episodes


def main():
    template = (WORLD_DIR / "warehouse.wbt").read_text()
    arena = dict(top_level_nodes(template)[1])["RectangleArena"]
    width, depth = map(float, re.search(r"floorSize ([\d.]+) ([\d.]+)", arena).groups())
    wall = float(re.search(r"wallThickness ([\d.]+)", arena).group(1))
    half_x, half_y = width / 2 - wall / 2 - 0.05, depth / 2 - wall / 2 - 0.05
    MAP_DIR.mkdir(parents=True, exist_ok=True)
    EPISODE_DIR.mkdir(parents=True, exist_ok=True)
    catalog = {}
    for layout_id, (world, info) in prepare(template, "../protos").items():
        if info["split"] != "test":
            continue
        rects = build_layout(info["layout_seed"], half_x, half_y).rects
        sites, clearance = station_row(info["spawn_world_xy_yaw"], rects, half_x, half_y)
        x, y = sites[0]
        robot = dict(top_level_nodes(world)[1])["TiagoBase"]
        positioned_robot = re.sub(r"(?m)^  translation \S+ \S+( \S+)$",
                                  lambda match: f"  translation {x} {y}{match[1]}", robot, count=1)
        world_path = WORLD_DIR / f"s1_{layout_id}.wbt"
        map_path = MAP_DIR / f"{layout_id}.pgm"
        provenance = map_path.with_suffix(".slam.json")
        if not provenance.exists():
            generated_world = world.replace(robot, positioned_robot, 1)
            if world_path.exists() and world_path.read_text() != generated_world:
                raise ValueError(f"Edited world {world_path} requires a matching saved SLAM map")
            world_path.write_text(generated_world)
        if provenance.exists():
            survey = json.loads(provenance.read_text())
            map_yaml = map_path.with_suffix(".yaml")
            if (survey["world_sha256"] != sha256(world_path)
                    or survey["slam_params_sha256"] != sha256(ROOT / "ml/localization/slam_humble.yaml")
                    or survey["map_sha256"] != sha256(map_yaml)
                    or survey["occupancy_sha256"] != sha256(map_path)):
                raise ValueError(f"SLAM map provenance mismatch for {layout_id}")
            map_source = "slam_toolbox"
        else:
            map_yaml = write_map(map_path, half_x, half_y, rects, sites[0])
            map_source = "geometry_reference_pending_slam_comparison"
        stations = [
            {"id": f"station_{k}", "x": round(sx - x, 4),
             "y": round(sy - y, 4), "yaw": 0.0}
            for k, (sx, sy) in enumerate(sites)
        ]
        episodes = write_episodes(
            layout_id, 2000 + 10 * (info["layout_seed"] - 2000), stations,
        )
        catalog[layout_id] = {
            "layout_seed": info["layout_seed"], "spawn_world_xy_yaw": [x, y, 0.0],
            "station_row_clearance_m": round(clearance, 3),
            "map_source": map_source,
            "world": relative(world_path), "world_sha256": sha256(world_path),
            "map": relative(map_yaml), "map_sha256": sha256(map_yaml),
            "occupancy_sha256": sha256(map_path), "episodes": episodes,
        }
    world_path = WORLD_DIR / "warehouse.wbt"
    map_yaml = MAP_DIR.parent / "warehouse-map.yaml"
    stations = [{"id": f"station_{k}", "x": float(k), "y": 0.0, "yaw": 0.0}
                for k in range(4)]
    catalog["original"] = {
        "spawn_world_xy_yaw": [-8.0, 0.0, 0.0],
        "map_source": "slam_toolbox",
        "world": relative(world_path), "world_sha256": sha256(world_path),
        "map": relative(map_yaml), "map_sha256": sha256(map_yaml),
        "occupancy_sha256": sha256(map_yaml.with_suffix(".pgm")),
        "episodes": write_episodes("original", 2020, stations),
    }
    json_file(EPISODE_DIR / "catalog.json", catalog)


if __name__ == "__main__":
    main()
