"""Offline public-geometry analysis; never connects to ROS or a simulator.

Extracts the actual mapper and supervisor classes from their source AST, using
object in place of ROS Node. Only local grid/evidence/selection methods run.
The candidate files are read, never imported as applications or modified.
"""
import ast
from array import array
from collections import deque
import copy
import csv
import hashlib
import json
import math
from pathlib import Path
from types import SimpleNamespace as NS
import xml.etree.ElementTree as ET

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy import ndimage

HERE = Path(__file__).resolve().parent
WORK = HERE.parent
# Frozen read-only source copies make this experiment reproducible after the
# candidate is corrected. The original supervisor SHA-256 is checked below.
CANDIDATE = HERE / 'baffle-baseline'
WORLD = CANDIDATE / 'course_world.xml'
RESOLUTION = .05
SIZE = 1600
ORIGIN = -40.0
PHASES = [-.025, -.0125, 0., .0125, .025]
THRESHOLDS = [.30, .31, .32, .34]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def clock():
    return NS(now=lambda: NS(nanoseconds=10_000_000_000,
                            to_msg=lambda: NS(sec=10, nanosec=0)))


def grid_message():
    return NS(header=NS(stamp=None, frame_id=''), data=[],
              info=NS(resolution=0., width=0, height=0,
                      origin=NS(position=NS(x=0., y=0., z=0.),
                                orientation=NS(x=0., y=0., z=0., w=0.))))


def extracted_class(filename, name, replacement_clearance=None):
    tree = ast.parse(filename.read_text(encoding='utf-8-sig'))
    definitions = [copy.deepcopy(node) for node in tree.body
                   if isinstance(node, (ast.FunctionDef, ast.ClassDef))]
    for node in definitions:
        if isinstance(node, ast.ClassDef):
            node.bases = [ast.Name(id='object', ctx=ast.Load())]
            if replacement_clearance is not None and node.name == name:
                for method in node.body:
                    if isinstance(method, ast.FunctionDef) and method.name == 'select_target':
                        found = 0
                        for child in ast.walk(method):
                            if isinstance(child, ast.Constant) and child.value == .34:
                                child.value = replacement_clearance
                                found += 1
                        assert found == 1
    module = ast.fix_missing_locations(ast.Module(body=definitions, type_ignores=[]))
    namespace = dict(np=np, cv2=cv2, ndimage=ndimage, math=math, array=array,
                     deque=deque, OccupancyGrid=grid_message)
    exec(compile(module, str(filename), 'exec'), namespace)
    return namespace[name]


def read_geometry():
    result = []
    for model in ET.parse(WORLD).findall('.//world/model'):
        name = model.attrib['name']
        if not name.startswith('course_'):
            continue
        pose = np.array([float(x) for x in model.findtext('pose').split()])
        assert np.max(np.abs(pose[3:])) < 1e-9
        geometry = model.find('./link/collision/geometry')
        if geometry is None:
            continue
        if geometry.find('box') is not None:
            size = np.array([float(x) for x in geometry.findtext('box/size').split()])
            result.append(dict(name=name, kind='box', lo=(pose[:2]-size[:2]/2).tolist(),
                               hi=(pose[:2]+size[:2]/2).tolist(), pose=pose.tolist(), size=size.tolist()))
        elif geometry.find('cylinder') is not None:
            result.append(dict(name=name, kind='cylinder', center=pose[:2].tolist(),
                               radius=float(geometry.findtext('cylinder/radius'))))
    return result


def new_mapper(mapper_class, phase):
    mapper = mapper_class.__new__(mapper_class)
    mapper.resolution, mapper.size, mapper.origin = RESOLUTION, SIZE, ORIGIN
    mapper.evidence = np.zeros((SIZE, SIZE), np.float32)
    mapper.observed = np.zeros((SIZE, SIZE), bool)
    mapper.map_yaw = 0.
    mapper.map_offset = np.asarray(phase, float)
    mapper.poses = deque()
    mapper.get_clock = clock
    mapper.output = NS(publish=lambda message: setattr(mapper, 'published', message))
    return mapper


def ideal_evidence(mapper_class, geometry, phase, error_mode):
    mapper = new_mapper(mapper_class, phase)
    shift = np.asarray(phase)
    # A fully observed final corridor is a geometry bound, not a claimed live map.
    rows = np.arange(SIZE)
    xs = ORIGIN + (rows + .5)*RESOLUTION - shift[0]
    ys = ORIGIN + (rows + .5)*RESOLUTION - shift[1]
    mapper.observed[:] = ((ys[:, None] > -.5) & (ys[:, None] < .5)
                          & (xs[None, :] > 14.4) & (xs[None, :] < 23.8))
    occupied = np.zeros((SIZE, SIZE), bool)
    for item in geometry:
        if item['kind'] != 'box' or item['name'] not in {
                'course_wall_16', 'course_wall_18', 'course_wall_19',
                'course_baffle_0', 'course_baffle_1', 'course_baffle_2'}:
            continue
        lo, hi = np.array(item['lo']), np.array(item['hi'])
        if error_mode == 'baffle_tip_intrudes_one_cell' and 'baffle' in item['name']:
            if lo[1] > 0:
                lo[1] -= RESOLUTION
            else:
                hi[1] += RESOLUTION
        interior = ((ys[:, None] > lo[1]) & (ys[:, None] < hi[1])
                    & (xs[None, :] > lo[0]) & (xs[None, :] < hi[0]))
        mapper.observed[interior] = False
        # Dense exact boundary hits use the candidate's literal floor-to-pixels.
        horizontal = np.linspace(lo[0], hi[0], max(2, math.ceil((hi[0]-lo[0])/.002)+1))
        vertical = np.linspace(lo[1], hi[1], max(2, math.ceil((hi[1]-lo[1])/.002)+1))
        points = np.vstack([
            np.column_stack((horizontal, np.full_like(horizontal, lo[1]))),
            np.column_stack((horizontal, np.full_like(horizontal, hi[1]))),
            np.column_stack((np.full_like(vertical, lo[0]), vertical)),
            np.column_stack((np.full_like(vertical, hi[0]), vertical)),
        ]) + shift
        pixels = mapper.pixels(points)
        occupied[pixels[:, 1], pixels[:, 0]] = True
    if error_mode == 'all_faces_dilated_one_cell':
        occupied = ndimage.binary_dilation(occupied, structure=np.ones((3, 3)))
    mapper.evidence[occupied] = .85  # One hit exceeds the actual >.65 cutoff.
    mapper.observed[occupied] = True
    mapper.poses.append((1., np.array([15.5, 0., 0., 0., 0., 0., 1.])))
    mapper.publish_map()
    return mapper


def raycast(geometry, robot):
    angles = np.linspace(-3.1415926535897, 3.1415926535897, 720)
    direction = np.column_stack((np.cos(angles), np.sin(angles)))
    origin = np.asarray(robot) + [.22, 0.]
    ranges = np.full(720, np.inf)
    for item in geometry:
        if item['kind'] == 'box':
            lo, hi = np.array(item['lo']), np.array(item['hi'])
            with np.errstate(divide='ignore', invalid='ignore'):
                t1 = (lo-origin)/direction
                t2 = (hi-origin)/direction
            enter = np.min(np.maximum(t1, t2), axis=1)  # far slab
            near = np.max(np.minimum(t1, t2), axis=1)
            distance = np.where((enter >= np.maximum(near, 0.)) & (near > .12), near, np.inf)
        else:
            delta = origin-np.asarray(item['center'])
            linear = direction@delta
            discriminant = linear**2 - (delta@delta-item['radius']**2)
            distance = -linear-np.sqrt(np.maximum(discriminant, 0.))
            distance = np.where((discriminant >= 0) & (distance > .12), distance, np.inf)
        ranges = np.minimum(ranges, distance)
    ranges[ranges > 20.] = np.inf
    return NS(ranges=ranges, angle_min=float(angles[0]), angle_increment=float(angles[1]-angles[0]),
              range_min=.12, range_max=20., header=NS(stamp=NS(sec=1, nanosec=0)))


def raycast_evidence(mapper_class, geometry, phase):
    mapper = new_mapper(mapper_class, phase)
    # Viewpoints are analytic coverage samples, not a dynamics/control trajectory.
    for x in np.arange(15.2, 21.21, .2):
        y = sum(sign*.175*np.exp(-((x-center)/.6)**4)
                for center, sign in [(16.3, -1), (18.1, 1), (19.9, -1)])
        mapper.poses.clear()
        mapper.poses.append((1., np.array([x, y, 0., 0., 0., 0., 1.])))
        mapper.integrate(raycast(geometry, [x, y]))
    mapper.publish_map()
    return mapper


def analyze(mapper, classes, phase, scenario):
    message = mapper.published
    robot, goal = np.array([15.5, 0.])+phase, np.array([22.7, 0.])+phase
    grid = np.asarray(message.data, dtype=np.int8).reshape(SIZE, SIZE)
    observed = np.argwhere(grid >= 0)
    low = np.maximum(observed.min(axis=0)-2, 0)
    high = np.minimum(observed.max(axis=0)+3, grid.shape)
    crop = grid[low[0]:high[0], low[1]:high[1]]
    distances = ndimage.distance_transform_edt(crop < 50)*RESOLUTION
    cross_section = []
    for center_x in [16.3, 18.1, 19.9]:
        col = int(mapper.pixels(np.array([center_x+phase[0], 0.]))[0])-low[1]
        free_rows = crop[:, col] == 0
        cross_section.append(float(np.max(distances[free_rows, col], initial=0.)))
    row = dict(scenario=scenario, phase_x_m=float(phase[0]), phase_y_m=float(phase[1]),
               max_cross_section_clearance_m=cross_section)
    for threshold, cls in classes.items():
        supervisor = cls.__new__(cls)
        supervisor.map, supervisor.failed, supervisor.visited = message, [], []
        supervisor.get_clock = clock
        target = supervisor.select_target(goal, robot)
        row[f'connected_{threshold:.2f}'] = target is not None and bool(target[1])
        row[f'selected_{threshold:.2f}'] = None if target is None else dict(
            x=float(target[0][0]), y=float(target[0][1]), final=bool(target[1]))
    return row, (crop, distances, low)


def main():
    inputs = [WORLD, CANDIDATE/'t5/nav_map.py', CANDIDATE/'t5/nav_supervisor.py',
              CANDIDATE/'t5/nav_params.yaml']
    before = {str(p): digest(p) for p in inputs}
    assert digest(CANDIDATE/'t5/nav_supervisor.py') == '35a1a88c66b618927ca0349bf91b70fd827367cd8f4511deaf60ea7138705645'
    geometry = read_geometry()
    mapper_class = extracted_class(CANDIDATE/'t5/nav_map.py', 'OnlineMap')
    classes = {t: extracted_class(CANDIDATE/'t5/nav_supervisor.py', 'NavigationSupervisor',
                                 None if t == .34 else t) for t in THRESHOLDS}
    rows = []
    examples = {}
    modes = ['nominal_dense_boundary_hits', 'baffle_tip_intrudes_one_cell',
             'all_faces_dilated_one_cell']
    for mode in modes:
        for dx in PHASES:
            for dy in PHASES:
                phase = np.array([dx, dy])
                mapper = ideal_evidence(mapper_class, geometry, phase, mode)
                row, image = analyze(mapper, classes, phase, mode)
                rows.append(row)
                if dx == 0 and dy == 0:
                    examples[mode] = image
    # This second experiment executes the unmodified actual integrate() method.
    # A few phase choices suffice to distinguish dense geometry from sensing.
    for phase in [np.array([0., 0.]), np.array([.0125, .0125]), np.array([.025, .025])]:
        mapper = raycast_evidence(mapper_class, geometry, phase)
        row, image = analyze(mapper, classes, phase, 'noiseless_raycasts_actual_integrate')
        rows.append(row)
        if np.all(phase == 0):
            examples['noiseless_raycasts_actual_integrate'] = image
    aggregates = []
    for mode in modes+['noiseless_raycasts_actual_integrate']:
        group = [r for r in rows if r['scenario'] == mode]
        aggregates.append(dict(scenario=mode, phases=len(group),
                               pass_counts={f'{t:.2f}': sum(r[f'connected_{t:.2f}'] for r in group)
                                            for t in THRESHOLDS},
                               minimum_cross_section_clearance_m=min(
                                   min(r['max_cross_section_clearance_m']) for r in group),
                               maximum_cross_section_clearance_m=max(
                                   max(r['max_cross_section_clearance_m']) for r in group)))
    after = {str(p): digest(p) for p in inputs}
    assert before == after, 'Input changed during the read-only analysis'
    report = dict(scope='Offline public-geometry analysis only; no ROS, simulator, participant writes, or score',
                  input_sha256=before, resolution_m=RESOLUTION, origin_m=ORIGIN,
                  phase_values_m=PHASES, thresholds_m=THRESHOLDS,
                  baffles=[g for g in geometry if 'baffle' in g['name']],
                  physical_gap_m=.65, padded_footprint_width_m=.54, padded_footprint_length_m=.76,
                  physical_center_band_width_m=.11, physical_center_band_top_baffle_y_m=[-.23, -.12],
                  current_continuous_radius_diameter_m=.68,
                  maximum_yaw_rad_with_centered_rectangular_footprint=(
                      math.asin(.325/math.hypot(.38, .27))-math.atan2(.27, .38)),
                  aggregates=aggregates, cases=rows)
    (HERE/'baffle-results.json').write_text(json.dumps(report, indent=2)+'\n')
    fields=['scenario', 'phase_x_m', 'phase_y_m']+[f'connected_{t:.2f}' for t in THRESHOLDS]
    with (HERE/'baffle-table.csv').open('w', newline='') as target:
        writer=csv.DictWriter(target, fieldnames=fields)
        writer.writeheader()
        writer.writerows({field: row[field] for field in fields} for row in rows)
    fig, axes = plt.subplots(2, 2, figsize=(12, 5), constrained_layout=True)
    for ax, (name, (crop, clearance, low)) in zip(axes.flat, examples.items()):
        extent=[ORIGIN+low[1]*RESOLUTION, ORIGIN+(low[1]+crop.shape[1])*RESOLUTION,
                ORIGIN+low[0]*RESOLUTION, ORIGIN+(low[0]+crop.shape[0])*RESOLUTION]
        display=np.where(crop == 0, np.clip(clearance, 0, .4), np.nan)
        ax.imshow(display, origin='lower', extent=extent, cmap='viridis', vmin=0, vmax=.4,
                  interpolation='nearest', aspect='equal')
        ax.contour(clearance, levels=[.30, .34], origin='lower', extent=extent,
                   colors=['white', 'red'], linewidths=[.7, .7])
        ax.set(xlim=(15.2, 21), ylim=(-.65, .65), title=name.replace('_', ' '),
               xlabel='x, m', ylabel='y, m')
    fig.suptitle('Offline baffle clearance: white 0.30 m; red 0.34 m; 0.05 m grid')
    fig.savefig(HERE/'baffle-clearance.png', dpi=180)
    print(json.dumps(aggregates, indent=2))


if __name__ == '__main__':
    main()
