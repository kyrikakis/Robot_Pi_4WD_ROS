"""Add the household's own recordings and child-like voices to a model's training features.

hey_rainbow r8 scored 0.00 on every "hey Rainbow" of a 5-year-old in the household (phone
memos), whatever her pitch, formants or speed were changed to with WORLD: her articulation is
unlike any synthetic voice. Only her real clips can teach it. Steps (each skipped when done):

  clips      household recordings (16 kHz mono wavs in /hh, "<Name>_....wav") cut into one
             call each and trimmed; the files named in --test are held out for evaluation
  variants   per training clip, many WORLD variants (pitch 0.88-1.12x, formants 0.94-1.06x,
             intonation 0.8-1.25x, speed 0.8-1.15x; longer than 1.95 s: the last 1.95 s, what
             the model sees when it fires) so that it learns the voice, not one recording
  child      child_voices.py on the adult synthetic clips: positives and negatives alike
  features   augmented like extra_positives.py (room on 80%, noise on 90%), with the robot's own
             lidar and fan noise (/data/robot_noise, ~20% of the backgrounds) added
  merge      positive/negative_features_train.npy = the previous round's (kept as
             *.before_household.npy, so a rerun starts from the same files) + the new rows

  add_household.py hey_rainbow --test Child_hey_rainbow_3
      [--per-clip Child=1500 --per-clip Adult=400]
      [--household-rounds 1] [--child-rounds 2] [--child-neg-rounds 2]
  add_household.py stop --no-household      (child-like voices only: no recordings of "stop")

r9 (household x1, child negatives x2) left the child's own training clips at 0.08-0.11: the
~3k rows (2% of the positives) lost against the rising negative weight. See the README.
"""

import argparse
import os
import random
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import soundfile as sf
import yaml
from openwakeword.data import augment_clips
from openwakeword.utils import compute_features_from_generator

from child_voices import FS, transform
from extra_positives import PROBABILITIES

MAX_LEN = int(1.95 * FS)
DATA = Path('/data')


def _done(path):
    return path.exists() and any(path.iterdir())


def robot_noise():
    out = DATA / 'background_robot'
    if _done(out):
        return sorted(out.glob('*.wav'))
    out.mkdir(parents=True, exist_ok=True)
    for f in sorted((DATA / 'robot_noise').glob('*.wav')):
        x, sr = sf.read(f, dtype='int16')
        assert sr == FS, f
        x = x if x.ndim > 1 else x[:, None]
        for ch in range(x.shape[1]):
            for i in range(0, len(x) - 10 * FS + 1, 10 * FS):
                sf.write(out / f'{f.stem}_ch{ch}_{i // FS:03d}.wav', x[i:i + 10 * FS, ch], FS)
    return sorted(out.glob('*.wav'))


def _segments(x, min_gap=0.3):
    """Calls in a recording: runs of frames above 8% of the loudest, split at gaps > min_gap
    (the pause inside "hey ... Rainbow" is shorter)."""
    hop = 160
    e = np.array([np.sqrt(np.mean(x[i:i + 400] ** 2)) for i in range(0, len(x) - 400, hop)])
    on = np.where(e > 0.08 * e.max())[0]
    segs, start, last = [], on[0], on[0]
    for i in on[1:]:
        if (i - last) * hop / FS > min_gap:
            segs.append((start, last))
            start = i
        last = i
    segs.append((start, last))
    pad = int(0.08 * FS)
    return [(max(0, a * hop - pad), min(len(x), b * hop + 400 + pad)) for a, b in segs]


def clips(src, test):
    out = DATA / 'household' / 'clips'
    if _done(out / 'train'):
        return
    for split in ('train', 'test'):
        (out / split).mkdir(parents=True, exist_ok=True)
    for f in sorted(Path(src).glob('*.wav')):
        x, sr = sf.read(f, dtype='float32')
        assert sr == FS, f
        segs = _segments(x)
        split = 'test' if f.stem in test else 'train'
        for i, (a, b) in enumerate(segs):
            sf.write(out / split / f'{f.stem}_{i}.wav', x[a:b], FS, subtype='PCM_16')
            print(f'{split}: {f.stem}_{i} {a / FS:.2f}-{b / FS:.2f} s ({(b - a) / FS:.2f} s)')


def _variant(args):
    src, dst, seed = args
    rng = np.random.default_rng(seed)
    x, _ = sf.read(src, dtype='float64')
    import pyworld as pw
    f0, _t = pw.dio(x, FS, frame_period=5.0, f0_floor=60, f0_ceil=700)
    med = np.median(f0[f0 > 0])
    y = transform(x, rng, f0_target=med * rng.uniform(0.88, 1.12),
                  formant=rng.uniform(0.94, 1.06), contour=rng.uniform(0.8, 1.25),
                  speed=rng.uniform(0.8, 1.15))[0]
    if len(y) > MAX_LEN:
        y = y[-MAX_LEN:].copy()
        y[:320] *= np.linspace(0, 1, 320)
    sf.write(dst, y, FS, subtype='PCM_16')


def variants(per_clip):
    src = DATA / 'household' / 'clips' / 'train'
    out = DATA / 'household' / 'variants'
    out.mkdir(parents=True, exist_ok=True)
    jobs = []
    for i, c in enumerate(sorted(src.glob('*.wav'))):
        n = next((v for k, v in per_clip.items() if c.stem.startswith(k)), 400)
        x, _ = sf.read(c, dtype='float32')
        if len(x) > MAX_LEN:
            x = x[-MAX_LEN:]
        sf.write(out / f'{c.stem}_orig.wav', x, FS, subtype='PCM_16')
        jobs += [(str(c), str(out / f'{c.stem}_v{j:05d}.wav'), i * 100_000 + j) for j in range(n)
                 if not (out / f'{c.stem}_v{j:05d}.wav').exists()]
    from multiprocessing import Pool
    with Pool(os.cpu_count()) as pool:
        for k, _ in enumerate(pool.imap_unordered(_variant, jobs, chunksize=8)):
            if k % 500 == 0:
                print(f'variants: {k}/{len(jobs)}', flush=True)
    print(f'variants: {len(list(out.glob("*.wav")))} clips', flush=True)


def child(model, n_pos, n_word, n_neg, n_test):
    run = DATA / 'runs' / model
    c = DATA / 'child' / model
    for src, dst, n, seed in ((run / 'positive_train', c / 'pos_train', n_pos, 1),
                              (run / 'positive_train_word', c / 'pos_train_word', n_word, 2),
                              (run / 'negative_train', c / 'neg_train', n_neg, 3),
                              (run / 'positive_test', c / 'pos_test', n_test, 4),
                              (run / 'negative_test', c / 'neg_test', n_test, 5)):
        if src.is_dir() and n:
            subprocess.run([sys.executable, '/src/child_voices.py', str(src), str(dst), str(n),
                            '--seed', str(seed)], check=True)


def _backgrounds(model, robot):
    config = yaml.safe_load(open(f'/src/configs/{model}.yml'))
    bg = []
    for path, dup in zip(config['background_paths'], config['background_paths_duplication_rate']):
        bg += [str(p) for p in Path(path).glob('*.wav')] * dup
    k = max(1, round(0.25 * len(bg) / max(1, len(robot))))   # robot noise ~20% of the draws
    bg += [str(p) for p in robot] * k
    rirs = [str(p) for d in config['rir_paths'] for p in Path(d).glob('*.wav')]
    return bg, rirs


def features(model, name, clip_dir, rounds, robot):
    out = DATA / 'runs' / model / f'household_{name}_x{rounds}.npy'
    if out.exists():
        return out
    bg, rirs = _backgrounds(model, robot)
    clips_ = [str(p) for p in Path(clip_dir).glob('*.wav')] * rounds
    random.shuffle(clips_)
    gen = augment_clips(clips_, total_length=32000, batch_size=16,
                        augmentation_probabilities=PROBABILITIES,
                        background_clip_paths=bg, RIR_paths=rirs)
    partial = out.with_suffix('.partial.npy')
    compute_features_from_generator(gen, n_total=len(clips_), clip_duration=32000,
                                    output_file=str(partial), device='cpu',
                                    ncpu=max(1, (os.cpu_count() or 8) // 2))
    os.replace(partial, out)
    print(f'{out.name}:', np.load(out, mmap_mode='r').shape, flush=True)
    return out


def merge(model, kind, parts):
    run = DATA / 'runs' / model
    feats = run / f'{kind}_features_train.npy'
    before = run / f'{kind}_features_train.before_household.npy'
    if not before.exists():
        shutil.copy(feats, before)
    old = np.load(before, mmap_mode='r')
    arrs = [np.load(p, mmap_mode='r') for p in parts]
    n = len(old) + sum(len(a) for a in arrs)
    tmp = feats.with_suffix('.tmp.npy')
    out = np.lib.format.open_memmap(tmp, mode='w+', dtype=np.float32, shape=(n,) + old.shape[1:])
    out[:len(old)] = old
    i = len(old)
    for a in arrs:
        assert a.shape[1:] == old.shape[1:], (a.shape, old.shape)
        out[i:i + len(a)] = a
        i += len(a)
    out.flush()
    del out
    os.replace(tmp, feats)
    print(f'{feats.name}: {len(old)} + {n - len(old)} -> {n}', flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('model')
    ap.add_argument('--src', default='/hh')
    ap.add_argument('--test', nargs='*', default=[])
    ap.add_argument('--per-clip', action='append', default=[],
                    help='NAME=N variants per training clip of recordings starting with NAME')
    ap.add_argument('--child', type=int, nargs=4, default=[6000, 2000, 8000, 600],
                    metavar=('POS', 'WORD', 'NEG', 'TEST'))
    ap.add_argument('--household-rounds', type=int, default=1)
    ap.add_argument('--no-household', action='store_true',
                    help='child-like voices only (the recordings in /hh are of another phrase)')
    ap.add_argument('--child-rounds', type=int, default=2)
    ap.add_argument('--child-neg-rounds', type=int, default=2,
                    help='0: no child-like negatives (they may sit next to a real child\'s call)')
    a = ap.parse_args()
    per_clip = {k: int(v) for k, v in (p.split('=') for p in a.per_clip)}
    robot = robot_noise()
    if not a.no_household:
        clips(a.src, set(a.test))
        variants(per_clip)
    child(a.model, *a.child)
    c = DATA / 'child' / a.model
    pos = [] if a.no_household else [
        features(a.model, 'voices', DATA / 'household' / 'variants', a.household_rounds, robot)]
    pos.append(features(a.model, 'child_pos', c / 'pos_train', a.child_rounds, robot))
    if (c / 'pos_train_word').is_dir():
        pos.append(features(a.model, 'child_word', c / 'pos_train_word', a.child_rounds, robot))
    neg = [features(a.model, 'child_neg', c / 'neg_train', a.child_neg_rounds, robot)
           ] if a.child_neg_rounds else []
    merge(a.model, 'positive', pos)
    merge(a.model, 'negative', neg)


if __name__ == '__main__':
    main()
