"""The creature's chirps, made here from sine sweeps (no recorded or copied sounds).

Each chirp is a list of notes; a note is a tone gliding from one pitch to another, with
vibrato and a soft attack and release, like a small bird or a toy robot. render(name)
returns 16-bit mono PCM samples; wav(name) a WAV file for aplay.

Names (docs/personas.md, phase 2): happy, owner (the happy chirp, longer, with a trill),
curious, yes, no, sad, lost, found, arrived, blocked, lifted, put_down, sleep, wake,
battery_low, alert.
"""

import io
import wave

import numpy as np

RATE = 22050

# A note: (start Hz, end Hz, seconds, vibrato Hz, vibrato depth (fraction), loudness 0-1)
# A pause: (0, 0, seconds, 0, 0, 0)
CHIRPS = {
    'happy': [(900, 1500, 0.09, 0, 0, 0.8), (0, 0, 0.04, 0, 0, 0),
              (1200, 1900, 0.11, 0, 0, 0.9)],
    'owner': [(800, 1400, 0.08, 0, 0, 0.8), (0, 0, 0.03, 0, 0, 0),
              (1100, 1800, 0.08, 0, 0, 0.9), (0, 0, 0.03, 0, 0, 0),
              (1600, 1700, 0.32, 18, 0.06, 1.0)],
    'curious': [(700, 700, 0.07, 0, 0, 0.6), (0, 0, 0.05, 0, 0, 0),
                (650, 1250, 0.22, 0, 0, 0.8)],
    'yes': [(1000, 1300, 0.07, 0, 0, 0.8), (0, 0, 0.03, 0, 0, 0),
            (1300, 1300, 0.07, 0, 0, 0.8)],
    'no': [(900, 600, 0.12, 0, 0, 0.8), (0, 0, 0.05, 0, 0, 0),
           (800, 500, 0.16, 0, 0, 0.8)],
    'sad': [(900, 500, 0.45, 5, 0.03, 0.7)],
    'lost': [(600, 900, 0.14, 0, 0, 0.6), (0, 0, 0.08, 0, 0, 0),
             (900, 600, 0.14, 0, 0, 0.6), (0, 0, 0.08, 0, 0, 0),
             (650, 1000, 0.2, 0, 0, 0.7)],
    'found': [(700, 1000, 0.07, 0, 0, 0.7), (1000, 1400, 0.07, 0, 0, 0.8),
              (1400, 1900, 0.09, 0, 0, 0.9)],
    'arrived': [(1000, 1000, 0.08, 0, 0, 0.8), (0, 0, 0.03, 0, 0, 0),
                (1500, 1500, 0.15, 0, 0, 0.8)],
    'blocked': [(500, 450, 0.1, 0, 0, 0.8), (0, 0, 0.06, 0, 0, 0),
                (500, 450, 0.1, 0, 0, 0.8)],
    'lifted': [(500, 2000, 0.35, 0, 0, 0.9)],
    'put_down': [(1600, 700, 0.18, 0, 0, 0.8), (700, 750, 0.1, 25, 0.08, 0.6)],
    'sleep': [(900, 700, 0.25, 0, 0, 0.6), (0, 0, 0.1, 0, 0, 0),
              (700, 400, 0.5, 3, 0.02, 0.5)],
    'wake': [(400, 700, 0.25, 0, 0, 0.5), (0, 0, 0.06, 0, 0, 0),
             (700, 1300, 0.2, 0, 0, 0.8)],
    'battery_low': [(700, 700, 0.12, 0, 0, 0.6), (0, 0, 0.1, 0, 0, 0),
                    (520, 520, 0.12, 0, 0, 0.6), (0, 0, 0.1, 0, 0, 0),
                    (400, 400, 0.25, 0, 0, 0.6)],
    'alert': [(1400, 1400, 0.06, 0, 0, 0.9), (0, 0, 0.05, 0, 0, 0),
              (1400, 1400, 0.06, 0, 0, 0.9)],
}


def note(f0, f1, seconds, vib_hz=0.0, vib_depth=0.0, loud=1.0, rate=RATE):
    """One gliding tone (float samples, -1..1), or silence when f0 is 0."""
    n = max(1, int(seconds * rate))
    if f0 <= 0:
        return np.zeros(n)
    t = np.arange(n) / rate
    # Pitch glides exponentially (even to the ear); vibrato on top
    freq = f0 * (f1 / f0) ** (t / seconds)
    if vib_hz > 0:
        freq = freq * (1.0 + vib_depth * np.sin(2 * np.pi * vib_hz * t))
    phase = 2 * np.pi * np.cumsum(freq) / rate
    # A sine with a little of its octave: brighter, like a whistle through a small speaker
    tone = np.sin(phase) + 0.25 * np.sin(2 * phase)
    attack = min(n, int(0.008 * rate))
    release = min(n, int(0.03 * rate))
    env = np.ones(n)
    env[:attack] = np.linspace(0.0, 1.0, attack)
    env[n - release:] *= np.linspace(1.0, 0.0, release)
    return loud * env * tone / 1.25


def render(name, volume=0.6, rate=RATE):
    """The chirp's samples (int16); KeyError for an unknown name."""
    parts = [note(*n, rate=rate) for n in CHIRPS[name]]
    samples = np.concatenate(parts + [np.zeros(int(0.02 * rate))])
    return (np.clip(samples * volume, -1.0, 1.0) * 32767).astype(np.int16)


def wav(name, volume=0.6, rate=RATE):
    """The chirp as a WAV file (bytes)."""
    out = io.BytesIO()
    with wave.open(out, 'wb') as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(rate)
        w.writeframes(render(name, volume, rate).tobytes())
    return out.getvalue()
