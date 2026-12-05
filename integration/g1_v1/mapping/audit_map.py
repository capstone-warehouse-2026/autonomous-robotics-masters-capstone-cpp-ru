#!/usr/bin/env python3
"""Аудит карты для разработчика. Геометрия доступна только оценщику и не подаётся локализатору."""
from collections import deque
from pathlib import Path
import argparse
import hashlib
import json
import math
import re
import numpy as np
import yaml


def read_pgm(path):
    blob = path.read_bytes()
    header = re.match(rb'P5\s+(?:#[^\n]*\n\s*)*(\d+)\s+(\d+)\s+255\s', blob)
    if not header:
        raise ValueError('Expected 8-bit binary PGM (P5)')
    width, height = map(int, header.groups())
    return np.frombuffer(blob[header.end():], np.uint8).reshape(height, width)[::-1]


def inflate(blocked, radius, resolution):
    conservative = radius + resolution / math.sqrt(2)
    cells = math.ceil(conservative / resolution)
    height, width = blocked.shape
    padded = np.pad(blocked, cells, constant_values=True)
    safe = np.ones_like(blocked, bool)
    for dy in range(-cells, cells + 1):
        for dx in range(-cells, cells + 1):
            if math.hypot(dx, dy) * resolution <= conservative:
                safe &= ~padded[cells+dy:cells+dy+height, cells+dx:cells+dx+width]
    return safe


def component(safe, start):
    height, width = safe.shape
    x, y = start
    reached = np.zeros_like(safe, bool)
    if not (0 <= x < width and 0 <= y < height and safe[y, x]):
        return reached
    queue = deque([(x, y)])
    reached[y, x] = True
    while queue:
        x, y = queue.popleft()
        for dx, dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(-1,1),(1,-1),(-1,-1)):
            nx, ny = x + dx, y + dy
            if not (0 <= nx < width and 0 <= ny < height) or reached[ny, nx] or not safe[ny, nx]:
                continue
            if dx and dy and (not safe[y, nx] or not safe[ny, x]):
                continue
            reached[ny, nx] = True
            queue.append((nx, ny))
    return reached


def rectangles(world):
    defaults = {'WarehouseRack': (4., .9), 'CardboardBox': (.6, .6),
                'WoodenBox': (.6, .6), 'PlasticCrate': (.6, .4),
                'WoodenPallet': (1.2, .8), 'WoodenPalletStack': (1.3, 1.0)}
    result = []
    pattern = r'^(WarehouseRack|CardboardBox|WoodenBox|PlasticCrate|WoodenPallet|WoodenPalletStack)\s*\{(.*?)^\}'
    for kind, body in re.findall(pattern, world, re.M | re.S):
        x, y, _ = map(float, re.search(r'^\s*translation\s+([^\n]+)', body, re.M)[1].split())
        size = re.search(r'^\s*(?:size|palletSize)\s+([^\n]+)', body, re.M)
        sx, sy = list(map(float, size[1].split()))[:2] if size else defaults[kind]
        rotation = re.search(r'^\s*rotation\s+([^\n]+)', body, re.M)
        yaw = float(rotation[1].split()[-1]) if rotation else 0.
        rx = (abs(math.cos(yaw))*sx + abs(math.sin(yaw))*sy) / 2
        ry = (abs(math.sin(yaw))*sx + abs(math.cos(yaw))*sy) / 2
        result.append((x-rx,y-ry,x+rx,y+ry))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', type=Path, required=True)
    parser.add_argument('--world', type=Path, required=True)
    parser.add_argument('--mapio-grid', type=Path,
                        help='Raw row-major signed int8 produced by map_nav_check')
    parser.add_argument('--map-from-world', nargs=3, type=float, default=[8.,0.,0.],
                        metavar=('X','Y','YAW'), help='Explicit evaluator transform; default spawn contract')
    parser.add_argument('--clearance', type=float, default=.622,
                        help='Robot radius .272 + margin .35, meters')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    meta = yaml.safe_load(args.map.read_text())
    pgm = args.map.parent / meta['image']
    pixels = read_pgm(pgm)
    resolution = float(meta['resolution'])
    origin = np.array(meta['origin'][:2], float)
    height, width = pixels.shape
    assert float(meta['origin'][2]) == 0., 'Rotated grid origins need explicit implementation'
    assert meta.get('mode', 'trinary') == 'trinary' and int(meta['negate']) == 0
    # Явный контракт кодирования сохранённой карты, независимый от реализации Nav2.
    assert set(np.unique(pixels)).issubset({0,205,254})
    expected = np.full(pixels.shape, -1, np.int8)
    expected[pixels == 254] = 0
    expected[pixels == 0] = 100
    grid = expected
    if args.mapio_grid:
        grid = np.frombuffer(args.mapio_grid.read_bytes(), np.int8).reshape(height, width)
        assert np.array_equal(grid, expected), 'Nav2 changed free/occupied/unknown PGM semantics'
    else:
        assert (255-205)/255 >= float(meta['free_thresh']), 'PGM205 would become free in Nav2'
    tx, ty, yaw = args.map_from_world
    c, s = math.cos(yaw), math.sin(yaw)
    def map_point(world_xy):
        x,y=world_xy
        return np.array([tx+c*x-s*y,ty+s*x+c*y])
    def cell(map_xy):
        return tuple(np.floor((np.array(map_xy)-origin)/resolution).astype(int))
    reachable = component(inflate(grid != 0, args.clearance, resolution), cell(map_point((-8,0))))
    world_text = args.world.read_text()
    floor_size = re.search(r'^\s*floorSize\s+([^\n]+)', world_text, re.M)
    assert floor_size and tuple(map(float, floor_size[1].split())) == (20., 20.), 'Coverage geometry currently supports the 20x20m warehouse only'
    stations = []
    for sid, xyz in re.findall(r'DEF STATION_(\d+) Solid\s*\{\s*translation\s+([^\n]+)', world_text):
        xy = list(map(float, xyz.split()[:2]))
        mapped = map_point(xy)
        x, y = cell(mapped)
        inside = 0 <= x < width and 0 <= y < height
        stations.append({'id':int(sid),'world_xy':xy,'map_xy':mapped.tolist(),
                         'cell_value':int(grid[y,x]) if inside else None,
                         'reachable_unknown_blocked':bool(reachable[y,x]) if inside else False})
    # Знаменатель покрытия — позиции центра робота в геометрии мира, связанные со стартом
    # после того же расширения на радиус и запас. Неизвестная область карты его не уменьшает.
    count = round(20/resolution)
    yy,xx = np.indices((count,count))
    wx,wy = -10+(xx+.5)*resolution,-10+(yy+.5)*resolution
    geometry = np.zeros_like(wx,bool)
    for x0,y0,x1,y1 in rectangles(world_text):
        geometry |= (wx >= x0)&(wx <= x1)&(wy >= y0)&(wy <= y1)
    geom_safe = inflate(geometry,args.clearance,resolution)
    spawn_geom = tuple(np.floor((np.array([-8.,0.])+10)/resolution).astype(int))
    geom_reached = component(geom_safe,spawn_geom)
    mapx,mapy=tx+c*wx-s*wy,ty+s*wx+c*wy
    cols=np.floor((mapx-origin[0])/resolution).astype(int)
    rows=np.floor((mapy-origin[1])/resolution).astype(int)
    inside=(cols>=0)&(cols<width)&(rows>=0)&(rows<height)
    values=np.full((count,count),-1,np.int8)
    values[inside]=grid[rows[inside],cols[inside]]
    denominator=int(geom_reached.sum())
    known=int((geom_reached & (values >= 0)).sum())
    free=int((geom_reached & (values == 0)).sum())
    result={'schema':1,'evidence_kind':'offline_map_consumer_and_geometry_audit',
            'mapio_binary_checked':args.mapio_grid is not None,
            'map_from_world_xy_yaw':args.map_from_world,
            'center_clearance_m':args.clearance,'unknown_blocked':True,
            'counts':{'free':int((grid==0).sum()),'occupied':int((grid==100).sum()),'unknown':int((grid==-1).sum())},
            'map_free_component_cells':int(reachable.sum()),'stations':stations,
            'coverage':{'denominator':f'warehouse geometry center positions connected to spawn after radius+margin inflation; {resolution:.6g}m samples; independent of observed map',
                        'accessible_center_cells':denominator,'accessible_center_area_m2':denominator*resolution**2,
                        'known_at_accessible_centers':known,'free_at_accessible_centers':free,
                        'known_fraction':known/denominator if denominator else None,
                        'free_fraction':free/denominator if denominator else None,
                        'caveat':'Conservative 2D object bounding rectangles; shelves/boxes represented by full XY projections. This is practical reachable-center coverage, not proof every visible wall or occluded surface was mapped.'},
            'hashes':{str(path):hashlib.sha256(path.read_bytes()).hexdigest() for path in (args.map,pgm,args.world)}}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({'counts':result['counts'],'stations':stations,'coverage':result['coverage']},indent=2))


if __name__=='__main__':
    main()
