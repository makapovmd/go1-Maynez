"""Plot recorded T5 measurements; the world is used only by this offline report."""

import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon
import numpy as np


def vector(text, count=6):
    values = [float(value) for value in (text or '').split()]
    return np.array((values + [0.] * count)[:count])


def transform(points, pose):
    angle = pose[5]
    c, s = math.cos(angle), math.sin(angle)
    return points @ np.array([[c, s], [-s, c]]) + pose[:2]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--report', type=Path, required=True)
    parser.add_argument('--samples', type=Path, required=True)
    parser.add_argument('--world', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    report = json.loads(args.report.read_text(encoding='utf-8-sig'))
    samples = json.loads(args.samples.read_text(encoding='utf-8-sig'))
    truth = np.asarray(samples['truth'])
    odom = np.asarray(samples['odom'])
    start = report['started_sim_s']
    end = report['finished_sim_s']
    truth = truth[(truth[:, 0] >= start) & (truth[:, 0] <= end)]
    odom = odom[(odom[:, 0] >= start) & (odom[:, 0] <= end)]
    fig, axes = plt.subplots(2, 1, figsize=(12, 7.8),
                             gridspec_kw={'height_ratios': [2.4, 1.]},
                             constrained_layout=True)
    axis, timeline = axes
    markers = []
    known = set(report['known_marker_ids'])
    verified = set(report['verified_detected_ids'])
    world = ET.parse(args.world)
    for model in world.findall('.//world/model'):
        name = model.get('name', '')
        pose = vector(model.findtext('pose'))
        if name.startswith('aruco_'):
            identifier = int(name.split('_')[1])
            markers.append((identifier, pose[:2]))
            continue
        if name == 'ground_plane':
            continue
        for link in model.findall('link'):
            link_pose = vector(link.findtext('pose'))
            for collision in link.findall('collision'):
                collision_pose = vector(collision.findtext('pose'))
                radius = collision.findtext('geometry/cylinder/radius')
                if radius is not None:
                    center = transform(transform(transform(np.zeros((1, 2)), collision_pose), link_pose), pose)[0]
                    axis.add_patch(Circle(center, float(radius), facecolor='#d7dce1',
                                          edgecolor='#9ca5ad', linewidth=.6))
                    continue
                size = collision.findtext('geometry/box/size')
                if size is None:
                    continue
                dx, dy, _ = vector(size, 3)
                corners = np.array([[-dx, -dy], [-dx, dy], [dx, dy], [dx, -dy]]) / 2
                local = transform(corners, collision_pose)
                points = transform(transform(local, link_pose), pose)
                axis.add_patch(Polygon(points, facecolor='#d7dce1', edgecolor='#9ca5ad', linewidth=.6))
    axis.plot(truth[:, 1], truth[:, 2], color='#125ca5', linewidth=2, label='Фактическое движение')
    if len(odom):
        axis.plot(odom[:, 1], odom[:, 2], color='#d17720', linewidth=1.1,
                  linestyle='--', alpha=.85, label='Одометрия участника')
    for identifier, point in markers:
        color = '#2b8b57' if identifier in verified else '#bb4b45'
        axis.scatter(*point, s=18, c=color, zorder=4)
        axis.annotate(str(identifier), point, xytext=(3, 4), textcoords='offset points',
                      fontsize=7, color=color)
    goal = report['goal']
    axis.add_patch(Circle((goal['x'], goal['y']), .5, facecolor='#2b8b5715',
                          edgecolor='#2b8b57', linestyle='--', linewidth=1.2))
    axis.scatter([goal['x']], [goal['y']], marker='*', s=120, color='#2b8b57', label='Цель и допуск 0,5 м', zorder=5)
    axis.scatter([truth[0, 1]], [truth[0, 2]], marker='o', s=30, color='#125ca5', zorder=5)
    axis.set_aspect('equal', adjustable='datalim')
    axis.autoscale_view()
    axis.margins(.04)
    axis.set_xlabel('X, м')
    axis.set_ylabel('Y, м')
    axis.set_title('Т5 — локальное испытание на публичной трассе с проходами 1 м', loc='left', fontsize=13)
    axis.legend(loc='best', fontsize=8)
    axis.grid(alpha=.15)

    first = {}
    visible = samples['independently_visible']
    timestamps = {identifier: [] for identifier in known}
    for frame in visible:
        for identifier in frame['ids']:
            if identifier in timestamps:
                timestamps[identifier].append(frame['time_s'])
    timestamps = {identifier: np.sort(times) for identifier, times in timestamps.items()}
    for entry in samples['reported_detections']:
        for identifier in entry.get('ids', []):
            times = timestamps.get(identifier, np.array([]))
            index = np.searchsorted(times, entry['time_s'])
            near = times[max(0, index - 1):index + 1]
            if identifier in verified and len(near) and np.min(abs(near - entry['time_s'])) <= .4:
                first[identifier] = min(first.get(identifier, float('inf')), entry['time_s'])
    ordered = sorted(first.items(), key=lambda item: item[1])
    event_times = [max(0., time - start) for _, time in ordered]
    timeline.step([0., *event_times, end-start], [0, *range(1, len(ordered)+1), len(ordered)],
                  where='post', color='#2b8b57', linewidth=2)
    timeline.axhline(math.ceil(len(known)*.5), color='#9099a1', linestyle=':', label='50% меток')
    timeline.axhline(math.ceil(len(known)*.8), color='#9b6e16', linestyle='--', label='80% меток')
    for identifier, time in ordered:
        timeline.annotate(str(identifier), (max(0., time-start), ordered.index((identifier, time))+1),
                          xytext=(3, 3), textcoords='offset points', fontsize=7)
    timeline.set_xlim(0., max(.1, end-start))
    timeline.set_ylim(0., len(known)+1)
    timeline.set_xlabel('После отправки цели, с симуляционного времени')
    timeline.set_ylabel('Уникальные ID')
    timeline.grid(alpha=.15)
    timeline.legend(fontsize=8, loc='lower right')
    fig.savefig(args.output, dpi=160)
    plt.close(fig)
    print(json.dumps({'plot': str(args.output), 'verified_ids': len(verified),
                      'known_ids': len(known), 'goal_reached': report['physically_reached']}))


if __name__ == '__main__':
    main()
