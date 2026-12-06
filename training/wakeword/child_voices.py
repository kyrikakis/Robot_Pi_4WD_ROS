"""Child-like voices from the adult synthetic clips, with the WORLD vocoder.

The synthetic voices (LibriTTS-R, Piper) are all adults; a 5-year-old (f0 ~330 Hz, short vocal
tract, slow speech) scored 0.00 on hey_rainbow r8. WORLD splits a clip into pitch (f0), spectral
envelope (formants) and aperiodicity, so each is moved on its own:

  pitch      median f0 moved to 230-380 Hz (girls and boys alike at that age), the contour
             exaggerated around it by 1.0-1.4x (children's intonation is livelier)
  formants   envelope stretched up the frequency axis: 1.30-1.50x for adult male voices
             (median f0 < 165 Hz), 1.10-1.25x for female ones (a child's vocal tract is shorter)
  speed      1.0-1.35x longer (children speak slower)

Applied the same way to positives and negatives (child_voices.py on negative_train too), so a
high or slow voice is no cue for the wake word.

  child_voices.py SRC_DIR OUT_DIR N [--seed 0]     (N clips drawn from SRC_DIR, *.wav, 16 kHz)
"""

import argparse
import os
import random
from multiprocessing import Pool
from pathlib import Path

import numpy as np
import pyworld as pw
import soundfile as sf

FS = 16000
FRAME_MS = 5.0


def _warp_freq(env, alpha):
    """Stretch each frame's envelope up the frequency axis by alpha (formants rise)."""
    bins = env.shape[1]
    src = np.arange(bins) / alpha
    out = np.empty_like(env)
    for i, frame in enumerate(env):
        out[i] = np.interp(src, np.arange(bins), frame)
    return out


def _stretch_time(arr, factor):
    n = arr.shape[0]
    m = max(2, int(round(n * factor)))
    idx = np.linspace(0, n - 1, m)
    if arr.ndim == 1:
        # f0: nearest frame, so voiced/unvoiced edges stay sharp
        return arr[np.round(idx).astype(int)]
    lo = np.floor(idx).astype(int)
    hi = np.minimum(lo + 1, n - 1)
    w = (idx - lo)[:, None]
    return arr[lo] * (1 - w) + arr[hi] * w


def transform(x, rng, f0_target, formant, contour, speed):
    """x: float64 mono at 16 kHz. Returns float32, or None when the clip has no voiced frames."""
    f0, t = pw.dio(x, FS, frame_period=FRAME_MS, f0_floor=60, f0_ceil=500)
    f0 = pw.stonemask(x, f0, t, FS)
    sp = pw.cheaptrick(x, f0, t, FS)
    ap = pw.d4c(x, f0, t, FS)
    voiced = f0 > 0
    if voiced.sum() < 5:
        return None
    med = np.median(f0[voiced])
    new = f0.copy()
    new[voiced] = np.exp(np.log(f0_target) + contour * (np.log(f0[voiced]) - np.log(med)))
    new = np.clip(new, 0, 700)
    sp = _warp_freq(sp, formant)
    ap = _warp_freq(ap, formant)
    if speed != 1.0:
        new, sp, ap = _stretch_time(new, speed), _stretch_time(sp, speed), _stretch_time(ap, speed)
    y = pw.synthesize(np.ascontiguousarray(new), np.ascontiguousarray(sp),
                      np.ascontiguousarray(ap), FS, FRAME_MS)
    y *= np.abs(x).max() / (np.abs(y).max() + 1e-9)
    return y.astype(np.float32), med


def child(x, rng):
    f0, t = pw.dio(x, FS, frame_period=FRAME_MS, f0_floor=60, f0_ceil=500)
    voiced = f0 > 0
    if voiced.sum() < 5:
        return None
    male = np.median(f0[voiced]) < 165
    return transform(x, rng, f0_target=rng.uniform(230, 380),
                     formant=rng.uniform(1.30, 1.50) if male else rng.uniform(1.10, 1.25),
                     contour=rng.uniform(1.0, 1.4), speed=rng.uniform(1.0, 1.35))


def _job(args):
    src, out, seed = args
    rng = np.random.default_rng(seed)
    x, sr = sf.read(src, dtype='float64')
    assert sr == FS, src
    if x.ndim > 1:
        x = x[:, 0]
    r = child(x, rng)
    if r is None:
        return 0
    sf.write(out, r[0], FS, subtype='PCM_16')
    return 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('src')
    ap.add_argument('out')
    ap.add_argument('n', type=int)
    ap.add_argument('--seed', type=int, default=0)
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    have = len(list(out.glob('*.wav')))
    if have >= 0.98 * a.n:
        print(f'{out}: {have} clips already')
        return
    random.seed(a.seed)
    srcs = sorted(Path(a.src).glob('*.wav'))
    picks = ([random.choice(srcs) for _ in range(a.n)] if a.n > len(srcs)
             else random.sample(srcs, a.n))
    jobs = [(str(s), str(out / f'child_{i:06d}_{s.name}'), a.seed * 1_000_003 + i)
            for i, s in enumerate(picks) if not (out / f'child_{i:06d}_{s.name}').exists()]
    with Pool(os.cpu_count()) as pool:
        done = 0
        for i, ok in enumerate(pool.imap_unordered(_job, jobs, chunksize=16)):
            done += ok
            if i % 1000 == 0:
                print(f'{out.name}: {i}/{len(jobs)}', flush=True)
    print(f'{out}: {len(list(out.glob("*.wav")))} clips', flush=True)


if __name__ == '__main__':
    main()
