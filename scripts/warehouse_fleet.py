"""Derive a fleet world from the main warehouse without replacing its static geometry."""
import hashlib
from pathlib import Path
import re
import shutil

import yaml


ROOT = Path(__file__).resolve().parents[1]


def warehouse_display_stations(navigation_stations=()):
    text = (ROOT / 'simulation/worlds/warehouse.wbt').read_text()
    pattern = r'DEF STATION_(\d+) Solid\s*\{\s*translation\s+([-\d.]+)\s+([-\d.]+)'
    navigable = {station['id'] for station in navigation_stations}
    return [{'id': f'station_{number}', 'display_name': f'Станция {number}',
             'x': float(x), 'y': float(y)} for number, x, y in re.findall(pattern, text)
            if f'station_{number}' not in navigable]


def prepare_warehouse(output, scenario, controller='nav2', display_fps=None):
    if controller not in ('nav2', 'g4'):
        raise ValueError('controller must be nav2 or g4')
    if display_fps is not None and (not isinstance(display_fps, int) or not 1 <= display_fps <= 60):
        raise ValueError('display_fps must be an integer in 1..60')
    source = ROOT / 'simulation/worlds/warehouse.wbt'
    text = source.read_text()
    marker = '\nTiagoBase {'
    if text.count(marker) != 1:
        raise ValueError('main warehouse must contain exactly one TiagoBase template')
    static, robot = text.split(marker)
    robot = 'TiagoBase {' + robot
    stations = {station['id']: station for station in scenario['stations']}
    names = [item['id'] for item in scenario['robots']]
    if len(names) != 3 or len(set(names)) != 3 or any(
            not re.fullmatch(r'[a-zA-Z_][a-zA-Z0-9_]*', name) for name in names):
        raise ValueError('warehouse demonstration requires three distinct ROS robot names')
    instances = []
    for spec in scenario['robots']:
        station = stations[spec['initial_station']]
        instance, count = re.subn(
            r'\n  translation [^\n]+',
            f'\n  translation {station["x"]} {station["y"]} 0.095\n'
            f'  rotation 0 0 1 {station.get("yaw", 0.0)}', robot, count=1)
        if count != 1 or 'name "tiago_base"' not in instance:
            raise ValueError('main TiagoBase template changed')
        instances.append(instance.replace('name "tiago_base"', f'name "{spec["id"]}"', 1))
    inputs = output / 'inputs'
    inputs.mkdir()
    world = inputs / 'warehouse-three-tiago.wbt'
    # The generated file lives in results; resolve the repository-specific PROTO explicitly.
    static = static.replace('"../protos/WarehouseRack.proto"',
                            '"' + str(ROOT / 'simulation/protos/WarehouseRack.proto') + '"')
    if display_fps is not None:
        begin = static.index('WorldInfo {')
        end = static.index('\n}', begin)
        info = static[begin:end]
        if re.search(r'(?m)^\s*FPS\s+', info):
            info = re.sub(r'(?m)^\s*FPS\s+[^\n]+', f'  FPS {display_fps}', info)
        else:
            info = info.replace('WorldInfo {', f'WorldInfo {{\n  FPS {display_fps}', 1)
        static = static[:begin] + info + static[end:]
    world.write_text(static + '\n' + '\n'.join(instances))
    # Hide inactive RGB-D device overlays in the actual Webots screenshots.
    perspectives = ['Webots Project File version R2025a', 'textFiles: -1',
                    'centralWidgetVisible: 1']
    for name in names:
        for device in ['Astra rgb', 'Astra depth', 'capstone lidar']:
            perspectives.append(f'renderingDevicePerspectives: {name}:{device};0;1;0;0')
    (inputs / '.warehouse-three-tiago.wbproj').write_text('\n'.join(perspectives) + '\n')
    map_source = ROOT / 'ros2_ws/src/capstone_localization/maps/warehouse-map.yaml'
    map_data = yaml.safe_load(map_source.read_text())
    image_source = map_source.parent / map_data['image']
    shutil.copyfile(image_source, inputs / 'warehouse-map.pgm')
    map_data['image'] = 'warehouse-map.pgm'
    # Main map(0,0) is Webots(-8,0). Fleet map uses Webots world axes.
    map_data['origin'][0] -= 8.0
    map_path = inputs / 'warehouse-map.yaml'
    map_path.write_text(yaml.safe_dump(map_data, sort_keys=False))
    (inputs / 'world_contract.yaml').write_text(yaml.safe_dump({
        'source_world': str(source.relative_to(ROOT)),
        'source_world_sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
        'generated_world_sha256': hashlib.sha256(world.read_bytes()).hexdigest(),
        'source_map_image_sha256': hashlib.sha256(image_source.read_bytes()).hexdigest(),
        'source_map_yaml_sha256': hashlib.sha256(map_source.read_bytes()).hexdigest(),
        'geometry': 'unchanged main warehouse; original TiagoBase cloned three times',
        'map_to_webots_translation': [-8.0, 0.0, 0.0],
        'robots': names,
        'display_fps_limit': display_fps,
        'localization': 'AMCL on main warehouse map; encoder odometry',
        'controller': ('G4 Pure Pursuit' if controller == 'g4' else 'Nav2 RPP') +
                      ' with independent safety monitor per robot',
    }, sort_keys=False))
    return world, map_path


def seed_asset_cache(cache_root):
    """Seed the offline asset layout used by docker/Dockerfile."""
    assets = cache_root / 'Cyberbotics/Webots/assets'
    assets.mkdir(parents=True, exist_ok=True)
    vendor = ROOT / 'simulation/webots_assets'
    for source in sorted((vendor / 'projects').rglob('*')):
        if not source.is_file():
            continue
        url = 'https://raw.githubusercontent.com/cyberbotics/webots/R2025a/' + str(
            source.relative_to(vendor))
        target = assets / hashlib.sha1(url.encode()).hexdigest()
        if not target.exists():
            shutil.copyfile(source, target)
