"""Checks the station list against the saved map, without ROS or Gazebo.

    python3 -m pytest test/   (or: colcon test --packages-select autonomous_delivery_robot)

For every station it checks that the robot footprint fits on free space there,
and that every station can be reached from every other one on the map grown by
the robot's inscribed radius (the same rule the Nav2 planner uses).
"""
import math
import os
from collections import deque

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MAP_YAML = os.path.join(ROOT, 'maps', 'logistics_warehouse_recovered.yaml')
STATIONS_YAML = os.path.join(ROOT, 'config', 'stations.yaml')
NAV2_YAML = os.path.join(ROOT, 'config', 'nav2_params.yaml')


def read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    tokens, pos = [], 0
    while len(tokens) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            pos = data.index(b'\n', pos) + 1
            continue
        start = pos
        while not data[pos:pos + 1].isspace():
            pos += 1
        tokens.append(data[start:pos])
    assert tokens[0] == b'P5', 'expected binary PGM'
    width, height = int(tokens[1]), int(tokens[2])
    pixels = data[pos + 1:pos + 1 + width * height]
    return width, height, pixels


def load_map():
    with open(MAP_YAML) as f:
        meta = yaml.safe_load(f)
    width, height, pixels = read_pgm(os.path.join(os.path.dirname(MAP_YAML), meta['image']))
    # trinary map: dark = occupied, light = free, mid grey = unknown
    occ = [[False] * width for _ in range(height)]
    free = [[False] * width for _ in range(height)]
    for row in range(height):
        for col in range(width):
            p = pixels[row * width + col] / 255.0
            occ_prob = (1.0 - p) if not meta['negate'] else p
            occ[row][col] = occ_prob > meta['occupied_thresh']
            free[row][col] = occ_prob < meta['free_thresh']
    return meta, width, height, occ, free


def footprint():
    with open(NAV2_YAML) as f:
        params = yaml.safe_load(f)
    fp = params['global_costmap']['global_costmap']['ros__parameters']['footprint']
    return yaml.safe_load(fp)


def world_to_cell(meta, height, x, y):
    res = meta['resolution']
    col = int((x - meta['origin'][0]) / res)
    row = height - 1 - int((y - meta['origin'][1]) / res)
    return row, col


def load_stations():
    with open(STATIONS_YAML) as f:
        return yaml.safe_load(f)['stations']


def test_footprint_fits_at_every_station():
    meta, width, height, occ, free = load_map()
    fp = footprint()
    xs = [p[0] for p in fp]
    ys = [p[1] for p in fp]
    res = meta['resolution']
    for name, s in load_stations().items():
        c, si = math.cos(s['yaw']), math.sin(s['yaw'])
        x = min(xs)
        while x <= max(xs):
            y = min(ys)
            while y <= max(ys):
                wx = s['x'] + c * x - si * y
                wy = s['y'] + si * x + c * y
                row, col = world_to_cell(meta, height, wx, wy)
                assert 0 <= row < height and 0 <= col < width, f'{name} is off the map'
                assert free[row][col], f'robot at {name} overlaps a non-free cell ({wx:.2f}, {wy:.2f})'
                y += res / 2
            x += res / 2


def test_all_stations_reachable():
    meta, width, height, occ, free = load_map()
    fp = footprint()
    inscribed = min(min(abs(p[0]) for p in fp), min(abs(p[1]) for p in fp))
    r = int(math.ceil(inscribed / meta['resolution']))
    # grow obstacles (and unknown space) by the inscribed radius
    blocked = [[not free[row][col] for col in range(width)] for row in range(height)]
    grown = [row[:] for row in blocked]
    offsets = [(dr, dc) for dr in range(-r, r + 1) for dc in range(-r, r + 1) if dr * dr + dc * dc <= r * r]
    for row in range(height):
        for col in range(width):
            if blocked[row][col]:
                for dr, dc in offsets:
                    rr, cc = row + dr, col + dc
                    if 0 <= rr < height and 0 <= cc < width:
                        grown[rr][cc] = True

    stations = load_stations()
    cells = {n: world_to_cell(meta, height, s['x'], s['y']) for n, s in stations.items()}
    start = next(iter(cells.values()))
    assert not grown[start[0]][start[1]]
    seen = {start}
    queue = deque([start])
    while queue:
        row, col = queue.popleft()
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nxt = (row + dr, col + dc)
            if 0 <= nxt[0] < height and 0 <= nxt[1] < width and nxt not in seen \
                    and not grown[nxt[0]][nxt[1]]:
                seen.add(nxt)
                queue.append(nxt)
    for name, cell in cells.items():
        assert cell in seen, f'{name} cannot be reached from the other stations'


def test_spawn_matches_charging_station():
    with open(NAV2_YAML) as f:
        pose = yaml.safe_load(f)['amcl']['ros__parameters']['initial_pose']
    charging = load_stations()['charging']
    assert math.isclose(pose['x'], charging['x'])
    assert math.isclose(pose['y'], charging['y'])
    assert math.isclose(pose['yaw'], charging['yaw'], abs_tol=1e-3)
