"""Household recordings through the robot's wakeword.py: share of draws that wake it.

Each clip (add_household.py's clips/train and clips/test) is placed DRAWS times in 4 s of
background per condition: clean, a quiet room (30 dB AudioSet), the robot's own lidar and fan
noise at 10 and 5 dB, and far across a reverberant room (eval.py's synthetic rooms, 5 dB).

  eval_household.py --model r8=/path/a.onnx --model r9=/path/b.onnx [--threshold 0.3] [--json OUT]
"""

import argparse
import json
import random
from pathlib import Path

import numpy as np

from eval import _detector, _mix, _read, _scores

CONDITIONS = [('clean', None, 'eval'), ('room 30dB', 30, 'eval'), ('robot 10dB', 10, 'robot'),
              ('robot 5dB', 5, 'robot'), ('far room', 'room', 'eval')]
CLIPS = Path('/data/household/clips')


def evaluate(model, threshold, draws, seed=0):
    ww = _detector(model)
    bgs = {'eval': sorted(Path('/data/eval_background').glob('*.wav')),
           'robot': sorted(Path('/data/background_robot').glob('*.wav'))}
    out = {}
    for split in ('test', 'train'):
        for clip_path in sorted((CLIPS / split).glob('*.wav')):
            clip = _read(clip_path)
            # loudness as a close talker would reach the mic, whatever the memo's level
            clip = (clip.astype(np.float32) * (0.5 * 32767 / max(1, np.abs(clip).max())))
            clip = clip.astype(np.int16)
            rng = random.Random(seed)
            row = {}
            for name, snr, bg in CONDITIONS:
                peaks = [float(_scores(ww, _mix(clip, _read(rng.choice(bgs[bg])), snr, rng)).max())
                         for _ in range(draws)]
                row[name] = {'woke': round(float(np.mean(np.array(peaks) >= threshold)), 2),
                             'median': round(float(np.median(peaks)), 2)}
            out[f'{split}/{clip_path.stem}'] = row
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', action='append', required=True, help='NAME=path.onnx')
    ap.add_argument('--threshold', type=float, default=0.3)
    ap.add_argument('--draws', type=int, default=20)
    ap.add_argument('--json')
    a = ap.parse_args()
    results = {}
    for spec in a.model:
        name, path = spec.split('=', 1)
        results[name] = r = evaluate(path, a.threshold, a.draws)
        print(f'== {name}: share of draws >= {a.threshold} (median peak)')
        print(f'  {"clip":36s}' + ''.join(f'{c:>16s}' for c, _, _ in CONDITIONS))
        for clip, row in r.items():
            print(f'  {clip:36s}' + ''.join(
                f'{row[c]["woke"]:>9.0%} ({row[c]["median"]:.2f})' for c, _, _ in CONDITIONS))
    if a.json:
        Path(a.json).parent.mkdir(parents=True, exist_ok=True)
        json.dump(results, open(a.json, 'w'), indent=1)


if __name__ == '__main__':
    main()
