"""Plot the measured trajectories and print the summary table."""

import argparse
import csv
import json
from pathlib import Path
import statistics

from ament_index_python.packages import get_package_share_directory
import matplotlib
from PIL import Image
import yaml

matplotlib.use('Agg')
from matplotlib import pyplot as plt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('results', nargs='?', type=Path, default=Path('results'))
    args = parser.parse_args()
    reports = sorted(args.results.glob('run_*/result.json'))
    if len(reports) != 5:
        parser.error('Для итогового рисунка нужны результаты пяти запусков')
    map_dir = Path(get_package_share_directory('practice06')) / 'maps'
    metadata = yaml.safe_load((map_dir / 'reference.yaml').read_text())
    image = Image.open(map_dir / metadata['image'])
    x, y, _ = metadata['origin']
    resolution = metadata['resolution']
    bounds = (x, x + image.width * resolution, y, y + image.height * resolution)
    figure, axes = plt.subplots(2, 3, figsize=(15, 9), layout='constrained')
    results = []
    print('| Проезд | Итог | Столкновения | Время, с |')
    print('| --- | --- | ---: | ---: |')
    for axis, report in zip(axes.flat, reports):
        run = json.loads(report.read_text())
        results.append(run)
        with (report.parent / 'trajectory.csv').open() as stream:
            trajectory = list(csv.DictReader(stream))
        axis.imshow(image, cmap='gray', extent=bounds, origin='upper', vmin=0, vmax=255)
        gx, gy = zip(*run['route'])
        axis.plot(gx, gy, 'o--', color='#d86212', linewidth=1.2, label='Цели и маршрут')
        for index, (px, py) in enumerate(run['route'], 1):
            axis.annotate(str(index), (px, py), xytext=(5, 5), textcoords='offset points')
        axis.plot([float(p['x_m']) for p in trajectory], [float(p['y_m']) for p in trajectory],
                  color='#007d9b', linewidth=1.6, label='Истинная траектория')
        axis.set(xlabel='X, м', ylabel='Y, м', aspect='equal',
                 title=f'{report.parent.name} · {run["status"]}')
        axis.legend(loc='lower left', fontsize=8)
        elapsed = run['travel_time_s']
        elapsed_text = f'{elapsed:.2f}' if elapsed is not None else '—'
        status = 'Успех' if run['successful'] else f'Неуспех ({run["status"]})'
        print(f'| {report.parent.name} | {status} | {len(run["collisions_s"])} | {elapsed_text} |')
    axes.flat[-1].set_visible(False)
    figure.savefig(args.results / 'trajectories.png', dpi=150)
    plt.close(figure)
    print('\n| Точка | Среднее время достижения, с |')
    print('| ---: | ---: |')
    for index, times in enumerate(zip(*(run['arrival_times_s'] for run in results)), 1):
        average = f'{statistics.mean(times):.2f}' if None not in times else '—'
        print(f'| {index} | {average} |')


if __name__ == '__main__':
    main()


if __name__ == '__main__':
    main()
