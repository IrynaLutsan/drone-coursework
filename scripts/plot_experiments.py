"""builds the summary table and the speed comparison charts"""
import csv
import json
from pathlib import Path
from statistics import fmean

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

RESULTS = Path('results')
COLOR, INK, MUTED, GRID = '#257de0', '#191919', '#666666', '#e1e0d9'
PANELS = (('duration_s', 'Тривалість місії, с', 1),
          ('min_range_m', 'Мінімальна відстань до перешкод, м', 3),
          ('mean_error_m', 'Середня похибка точок, м', 3),
          ('travelled_m', 'Фактично пройдена відстань, м', 2))


def comma(value, _=None):
    return f'{value:.4g}'.replace('.', ',')


def read_summaries():
    return [json.loads(path.read_text(encoding='utf-8'))
            for path in sorted(RESULTS.glob('*/summary.json'))]


def write_table(summaries):
    with open(RESULTS / 'summary.csv', 'w', newline='', encoding='utf-8') as file:
        writer = csv.DictWriter(file, fieldnames=list(summaries[0]))
        writer.writeheader()
        writer.writerows(summaries)


def plot_speed(summaries):
    runs = [(float(s['label'].split('_')[1]), s) for s in summaries
            if s['label'].startswith('speed_') and s['success']]
    speeds = sorted({speed for speed, _ in runs})
    if len(speeds) < 3:
        print('Для графіка потрібні успішні польоти щонайменше з трьома швидкостями')
        return
    figure, axes = plt.subplots(2, 2, figsize=(9, 6.5), dpi=160)
    for axis, (key, title, digits) in zip(axes.flat, PANELS):
        # points are single flights, the line is the mean
        values = [summary[key] for _, summary in runs]
        means = [fmean(summary[key] for speed, summary in runs if speed == group)
                 for group in speeds]
        axis.plot(speeds, means, color=COLOR, linewidth=2, label='Середнє')
        axis.plot([speed for speed, _ in runs], values, color=COLOR, marker='o',
                  markersize=8, alpha=0.5, linestyle='', markeredgecolor='white',
                  label='Окремий політ')
        for x, y in zip(speeds, means):
            axis.annotate(f'{y:.{digits}f}'.replace('.', ','), (x, y), xytext=(0, 12), ha='center',
                          textcoords='offset points', color=INK)
        axis.set_title(title, color=INK, fontsize=11)
        axis.set(xlabel='Гранична швидкість, м/с', xticks=speeds,
                 ylim=(0, max(values) * 1.25), xlim=(0.24, 0.76))
        axis.xaxis.set_major_formatter(comma)
        axis.yaxis.set_major_formatter(comma)
        axis.grid(axis='y', color=GRID, linewidth=0.8)
        axis.tick_params(colors=MUTED)
        axis.spines[['top', 'right']].set_visible(False)
    handles, labels = axes.flat[0].get_legend_handles_labels()
    figure.legend(handles, labels, loc='lower center', ncol=2, frameon=False)
    figure.tight_layout(rect=(0, 0.05, 1, 1))
    figure.savefig(RESULTS / 'speed_comparison.png')


def main():
    summaries = read_summaries()
    if not summaries:
        raise SystemExit('У results/ немає польотів')
    write_table(summaries)
    plot_speed(summaries)


if __name__ == '__main__':
    main()
