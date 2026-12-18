"""draws the map, planned paths and actual trajectory of one flight"""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Rectangle
import numpy as np

PLAN_COLOR, TRACK_COLOR, OBSTACLE_COLOR = '#257de0', '#f47230', '#ec4647'
INK, MUTED = '#0b0b0b', '#898781'


def read_run(directory):
    events = [json.loads(line) for line in
              (directory / 'events.jsonl').read_text(encoding='utf-8').splitlines()]
    with open(directory / 'telemetry.csv', encoding='utf-8') as file:
        telemetry = [row for row in csv.DictReader(file) if float(row['z']) > 1.0]
    archive = np.load(directory / 'map.npz')
    return events, telemetry, archive


def draw(directory, output, view):
    events, telemetry, archive = read_run(directory)
    data, resolution, origin = archive['data'], float(archive['resolution']), archive['origin']
    figure, axes = plt.subplots(figsize=(8, 6), dpi=160)
    classes = np.where(data < 0, 0, np.where(data >= 50, 2, 1))
    extent = (origin[0], origin[0] + data.shape[1] * resolution,
              origin[1], origin[1] + data.shape[0] * resolution)
    axes.imshow(classes, origin='lower', extent=extent, vmin=0, vmax=2,
                cmap=ListedColormap(['#e1e0d9', '#ffffff', '#383835']),
                interpolation='nearest')
    plans = [e for e in events if e['event'] == 'plan' and e['found']]
    for index, plan in enumerate(plans):
        x, y = zip(*plan['points'])
        axes.plot(x, y, color=PLAN_COLOR, linewidth=1.6, linestyle=(0, (5, 2)),
                  label='Запланований шлях' if index == 0 else None)
    axes.plot([float(r['x']) for r in telemetry], [float(r['y']) for r in telemetry],
              color=TRACK_COLOR, linewidth=2, label='Фактична траєкторія')
    for event in events:
        if event['event'] == 'takeoff_completed':
            axes.plot(*event['start'], marker='s', color=INK, markersize=7)
            axes.annotate('Старт', event['start'], xytext=(6, -14),
                          textcoords='offset points', color=INK)
            for number, (x, y) in enumerate(event['targets'], 1):
                axes.plot(x, y, marker='o', color=INK, markersize=7,
                          markeredgecolor='white')
                axes.annotate(f'P{number}', (x, y), xytext=(6, 6),
                              textcoords='offset points', color=INK, weight='bold')
        elif event['event'] == 'dynamic_obstacle':
            x, y = event['position']
            axes.add_patch(Rectangle((x - 0.15, y - 0.15), 0.3, 0.3, fill=False,
                                     edgecolor=OBSTACLE_COLOR, linewidth=2,
                                     label='Динамічна перешкода'))
        elif event['event'] == 'stopped':
            row = min(telemetry, key=lambda r: abs(float(r['time']) - event['time']))
            axes.plot(float(row['x']), float(row['y']), marker='X', linestyle='',
                      color=OBSTACLE_COLOR, markersize=9, label='Зупинка')
    axes.set(xlim=view[:2], ylim=view[2:], xlabel='x, м', ylabel='y, м', aspect='equal')
    axes.tick_params(colors=MUTED)
    handles, labels = axes.get_legend_handles_labels()
    unique = dict(zip(labels, handles))
    axes.legend(unique.values(), unique.keys(), loc='upper center',
                bbox_to_anchor=(0.5, -0.1), ncol=4, frameon=False)
    figure.tight_layout()
    figure.savefig(output)
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--view', type=float, nargs=4, default=(-1.5, 10.5, -1.5, 7.5))
    options = parser.parse_args()
    output = options.directory / 'trajectory.png'
    draw(options.directory, output, options.view)
    print(output)


if __name__ == '__main__':
    main()
