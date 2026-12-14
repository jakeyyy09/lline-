#!/usr/bin/env python3
"""Offline only. Summarize steady-state commands, never write controller settings."""
import argparse
import csv
from pathlib import Path
from statistics import median


def summarize(folder, until):
    samples = {v: [] for v in (0.25, 0.303, 0.50)}
    previous = None
    streak = 0
    with (folder / 'control.csv').open(newline='') as source:
        for row in csv.DictReader(source):
            t = float(row['t'])
            if t >= until:
                break
            v = float(row['v_target'])
            pwm = int(row['throttle_us'])
            key = min(samples, key=lambda x: abs(x - v))
            good = (abs(key - v) < .006 and abs(float(row['speed']) - v) < .06
                    and row['brake'] == '0' and row['safety_reason'] == 'clear'
                    and 1550 <= pwm <= 1650 and row.get('speed_phase', 'track') == 'track')
            streak = (streak + 1 if key == previous else 1) if good else 0
            previous = key
            if streak >= 15:
                samples[key].append(pwm)
    for v, values in samples.items():
        print(folder.name, v, len(values), median(values) if values else '-')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log', type=Path)
    parser.add_argument('--until', type=float, default=float('inf'),
                        help='exclude samples from this control.csv timestamp (absolute seconds)')
    args = parser.parse_args()
    print('log target_mps n median_command_us')
    summarize(args.log, args.until)
