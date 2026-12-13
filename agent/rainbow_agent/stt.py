"""Speech to text: Whisper large-v3-turbo with mlx-whisper (Metal), English or Greek.

The language is detected per utterance and kept to these two (LANGUAGES): on short
clips Whisper's detection sometimes picks another language (a Greek "Ναι" came out
as German "Nö"), then the conversation's language is forced (English by default).

Audio is passed as samples, never as a file: mlx-whisper decodes files with
ffmpeg, which we do not install. The robot sends 16 kHz mono PCM anyway;
read_wav reads such files for testing.
"""

import re
import time
import wave

import numpy as np

RATE = 16000
LANGUAGES = ('en', 'el')       # what Whisper may hear; the first is the fallback

# What Whisper says on silence or noise (it was trained on subtitles)
HALLUCINATIONS = {'', 'you', 'thank you', 'thank you.', 'thanks for watching!',
                  'thanks for watching.', 'bye.', 'bye', '.', 'okay.', 'so', 'uh',
                  'ευχαριστώ.', 'ευχαριστώ πολύ.'}
# Greek subtitle credits Whisper writes on silence ("Υπότιτλοι AUTHORWAVE")
_SUBTITLES = re.compile(r'^(υπότιτλοι|υποτιτλισμός|μετάφραση|subtitulado|subtítulos|'
                        r'sous-titres|untertitel)\b')


def _letter(c):
    """A Latin a-z or Greek letter (what real speech comes out as)."""
    return c.isalpha() and (c.isascii() or '\u0370' <= c <= '\u03ff'
                            or '\u1f00' <= c <= '\u1fff')


def foreign(text):
    """Whether text has a letter that is neither English (a-z) nor Greek."""
    return any(c.isalpha() and not _letter(c) for c in text)


def answer_text(text):
    """An answer to the robot's question: only empty text is dropped. A short "yes"
    alone comes out of Whisper as "you" or "thank you", which would otherwise be
    dropped as silence (the owner's "yes" to "Stefanos, did I get that right?" was).
    Returns the text to use, or '' to drop it."""
    t = ' '.join(text.lower().split()).strip(' .!?')
    if not t or foreign(t):
        return ''           # noise taken as the answer kept "Shall I search for it?" going
    if t in ('you', 'yes you', 'yeah', 'yep'):
        return 'Yes.'
    return text.strip()


def is_speech(text):
    """Return False for empty text, Whisper's silence hallucinations and its loops.

    On background noise Whisper repeats itself ("You can make it very special.
    You can make it very special. ..."): a sentence three times means noise.
    """
    t = ' '.join(text.lower().split())
    if len(t) <= 1 or t in HALLUCINATIONS or _SUBTITLES.match(t):
        return False
    # Noise also comes out as symbols ("¢$!", "a ʤ0'-%$!"): need mostly letters
    # (a-z or Greek)
    letters = sum(_letter(c) for c in t)
    if letters < 2 or letters < 0.6 * len(t.replace(' ', '')):
        return False
    # Only English and Greek are spoken here (the owner): any other letter (Cyrillic,
    # Chinese, Thai, Arabic, accented Latin) is Whisper on noise. A quiet room's noise
    # woke the robot every ~30 s on 2026-12-13 and came out as "symb книгу Mariício" or
    # "symb Kashuar zodiac enquanto消", which the agent answered each time
    if foreign(t):
        return False
    sentences = [x.strip() for x in re.split(r'[.!?]+', t) if x.strip()]
    return not any(sentences.count(x) >= 3 for x in set(sentences))


# Per-segment confidence (Whisper's own numbers): background voices and noise come out
# as fluent-looking rubbish, but with a high no-speech probability, a low average
# log-probability or repetitive text. Whisper's defaults only skip a segment when
# no_speech_prob > 0.6 AND avg_logprob < -1; these are stricter, and unmeasured on
# the robot: dropped segments are logged with their numbers, to tune from real data.
MAX_NO_SPEECH = 0.5
MIN_LOGPROB = -0.8
MAX_COMPRESSION = 2.4


def weak_segment(segment, lenient=False):
    """Why a segment is unlikely to be real speech ('' if it is fine).

    lenient (an answer to the robot's question): only the no-speech test, and only
    with a poor log-probability too: a short "yes" is often low-confidence.
    """
    no_speech = segment.get('no_speech_prob', 0.0)
    logprob = segment.get('avg_logprob', 0.0)
    compression = segment.get('compression_ratio', 0.0)
    if lenient:
        if no_speech > MAX_NO_SPEECH and logprob < MIN_LOGPROB:
            return f'no speech {no_speech:.2f}, logprob {logprob:.2f}'
        return ''
    if no_speech > MAX_NO_SPEECH:
        return f'no speech {no_speech:.2f}'
    if logprob < MIN_LOGPROB:
        return f'logprob {logprob:.2f}'
    if compression > MAX_COMPRESSION:
        return f'repetitive {compression:.2f}'
    return ''


def confident_text(segments, lenient=False):
    """(text of the confident segments, [(dropped text, why), ...])."""
    kept, dropped = [], []
    for segment in segments:
        text = segment.get('text', '').strip()
        why = weak_segment(segment, lenient)
        if why:
            dropped.append((text, why))
        elif text:
            kept.append(text)
    return ' '.join(kept), dropped


def pcm16_to_float(data):
    """16-bit little-endian PCM bytes -> float32 samples in [-1, 1]."""
    return np.frombuffer(data, dtype='<i2').astype(np.float32) / 32768.0


def read_wav(path):
    """A 16 kHz, 16-bit WAV (mono, or the first channel) as float32 samples."""
    with wave.open(str(path)) as w:
        if w.getframerate() != RATE or w.getsampwidth() != 2:
            raise ValueError(f'{path}: need 16 kHz 16-bit PCM, got '
                             f'{w.getframerate()} Hz {8 * w.getsampwidth()}-bit '
                             f'(convert with: afconvert -f WAVE -d LEI16@16000 -c 1 in out)')
        samples = pcm16_to_float(w.readframes(w.getnframes()))
        return samples[::w.getnchannels()]


def known_names(path, extra=()):
    """The household's names: one per line in path (# comments), plus extra."""
    names = []
    try:
        for line in open(path):
            line = line.split('#')[0].strip()
            if line:
                names.append(line)
    except OSError:
        pass
    return list(dict.fromkeys(names + [n for n in extra if n]))


class Whisper:

    def __init__(self, model_dir):
        import mlx_whisper  # slow import (MLX); only when speech is used
        self._transcribe = mlx_whisper.transcribe
        self.model_dir = str(model_dir)
        self.dropped = []
        self.language = LANGUAGES[0]    # of the last transcription

    def transcribe(self, audio, names=(), lenient=False, prefer=None):
        """audio: a WAV path or 16 kHz float32 samples. Returns (text, seconds); the
        segments dropped as unlikely speech (confident_text) are in self.dropped.

        names: people's names to expect. Whisper writes uncommon names its own way
        ("Stefanos" came out as "Stefano" and "Stephalos"); a prompt that lists them
        makes it spell them like that.

        prefer: the language to force when another one is detected (the conversation's,
        so a one-word Greek answer stays Greek); the language heard is in self.language.
        """
        if not isinstance(audio, np.ndarray):
            audio = read_wav(audio)
        start = time.monotonic()
        prompt = ('Names: ' + ', '.join(names) + '.') if names else None
        options = dict(path_or_hf_repo=self.model_dir, condition_on_previous_text=False,
                       initial_prompt=prompt)
        result = self._transcribe(audio, language=None, **options)
        self.language = result.get('language') or LANGUAGES[0]
        if self.language not in LANGUAGES:      # misdetected
            self.language = prefer if prefer in LANGUAGES else LANGUAGES[0]
            result = self._transcribe(audio, language=self.language, **options)
        segments = result.get('segments')
        if segments is None:
            self.dropped = []
            return result['text'].strip(), time.monotonic() - start
        text, self.dropped = confident_text(segments, lenient)
        return text, time.monotonic() - start
