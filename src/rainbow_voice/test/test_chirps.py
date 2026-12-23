"""Tests for the creature's chirps: python3 -m pytest src/rainbow_voice/test."""

import io
import wave

import numpy as np
import pytest
from rainbow_voice.chirps import CHIRPS, RATE, render, wav


def test_every_chirp_renders_short_and_in_range():
    for name in CHIRPS:
        s = render(name)
        assert s.dtype == np.int16
        assert 0.1 < len(s) / RATE < 1.0, name          # a chirp, not a song
        assert np.abs(s).max() > 5000, name              # audible
        assert np.abs(s).max() < 32767, name             # not clipped at 0.6


def test_soft_edges():
    s = render('happy').astype(float)
    assert abs(s[0]) < 100 and abs(s[-1]) < 100          # no click at start or end


def test_wav():
    with wave.open(io.BytesIO(wav('yes'))) as w:
        assert w.getframerate() == RATE and w.getnchannels() == 1
        assert w.getnframes() == len(render('yes'))


def test_unknown():
    with pytest.raises(KeyError):
        render('meow')
