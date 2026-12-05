"""Копируем выбранный отложенный мир и его проверенные карту и модель."""
import hashlib
import json
import math
from pathlib import Path
import re
import sys

CASE = 'g1-test_0-nominal-06'


def verified(source, expected):
    blob = source.read_bytes()
    if hashlib.sha256(blob).hexdigest() != expected:
        raise ValueError(f'Unexpected SHA-256 for {source.name}')
    return blob


def translation(node, description):
    """Читаем сдвиг датчика в замороженной сцене TIAGo, где крепление не задаёт поворота."""
    rotation = re.search(r'^\s*rotation\s+([^\n]+)', node, re.MULTILINE)
    if rotation and float(rotation[1].split('#')[0].split()[-1]) != 0:
        raise ValueError(f'Unsupported rotated {description}')
    match = re.search(r'^\s*translation\s+([^\n]+)', node, re.MULTILINE)
    values = [float(value) for value in match[1].split('#')[0].split()] if match else [0., 0., 0.]
    if len(values) != 3 or not all(map(math.isfinite, values)):
        raise ValueError(f'Invalid {description} translation')
    return values


def lidar_translation(world, proto):
    sensor = re.search(r'\blidarSlot\s*\[\s*Lidar\s*\{([^{}]*)\}', world)
    mount = re.search(r'\bDEF\s+LIDAR\s+Pose\s*\{([^{}]*)\}', proto)
    if not sensor or not re.search(r'\bname\s+"capstone lidar"', sensor[1]):
        raise ValueError('Expected the capstone LiDAR in the frozen world')
    if not mount or not re.search(r'\bchildren\s+IS\s+lidarSlot\b', mount[1]):
        raise ValueError('Expected the TIAGo LiDAR slot mounting')
    local = translation(sensor[1], 'LiDAR')
    parent = translation(mount[1], 'LiDAR slot')
    return ' '.join(f'{a + b:.12g}' for a, b in zip(local, parent))


def main(bundle, destination, urdf, proto):
    index = json.loads((bundle / 'inputs/index.json').read_text())
    scale = index.get('classical_scale')
    if (isinstance(scale, bool) or not isinstance(scale, (int, float))
            or not math.isfinite(scale) or scale <= 0):
        raise ValueError('Expected a finite positive frozen classical_scale')
    case = next(entry for entry in index['cases'] if entry['id'] == CASE)
    provenance = bundle / 'provenance' / CASE
    params = json.loads((provenance / 'route.json').read_text())
    destination.mkdir(parents=True, exist_ok=True)
    world = verified(provenance / 'world.wbt', params['world_sha256']).decode()
    world = world.replace('  basicTimeStep 4\n', '  basicTimeStep 4\n  FPS 20\n', 1)
    camera = 'Viewpoint {\n  orientation -0.59720087 0.30447033 0.74205723 2.41823227\n  position -6.19500000 1.13500000 3.66000000\n}'
    world, replacements = re.subn(r'Viewpoint \{[^}]+\}', camera, world, count=1)
    if replacements != 1:
        raise ValueError('The selected world must have a camera viewpoint')
    (destination / 'g1-demo.wbt').write_text(world)
    route = {key: params[key] for key in ('capture_id','world_sha256','reference_route_world_xy','candidate_map_from_world_xy_yaw')}
    route['classical_scale'] = float(scale)
    (destination / 'route.json').write_text(json.dumps(route, indent=2) + '\n')
    (destination / 'map.txt').write_bytes(verified(bundle / 'inputs' / CASE / 'observed/map.txt', case['variants']['observed']['hashes']['map.txt']))
    (destination / 'model.txt').write_bytes(verified(bundle / 'models/B/model.txt', index['model_hashes']['B']))
    robot, count = re.subn(r'    <plugin type="capstone_sim_rgbd::RgbdCamera">[\s\S]*?</plugin>\n', '', urdf.read_text(), count=1)
    if count != 1:
        raise ValueError('Expected the RGB-D plugin in the stock robot description')
    # В сохранённой сцене положение LiDAR может отличаться от текущей складской сцены.
    # Сохраняем её геометрию и карту; адаптируем только описание, создаваемое для этой демонстрации.
    sensor_translation = lidar_translation(world, proto.read_text())
    robot, count = re.subn(r'<lidarTranslation>[^<]*</lidarTranslation>',
                          f'<lidarTranslation>{sensor_translation}</lidarTranslation>', robot)
    if count != 1:
        raise ValueError('Expected one LiDAR transform in the robot description')
    robot = re.sub(r'<!-- TiagoBase lidarSlot pose[^>]*-->',
                   '<!-- LiDAR translation matches the frozen world and TIAGo PROTO. -->', robot)
    (destination / 'tiago_base.urdf').write_text(robot)


if __name__ == '__main__':
    main(*map(Path, sys.argv[1:]))
