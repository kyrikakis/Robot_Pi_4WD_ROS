r"""The listening state machine (no ROS, no audio device).

Fed one 80 ms chunk (1280 samples) at a time, it returns events:
  ('wake', follow_up)              recording starts: the wake word (follow_up False)
                                   or speech in the follow-up window (True)
  ('stop',)                        the stop word (any time, even while the robot talks)
  ('utterance', samples, follow_up)  a finished utterance (int16); follow_up: no wake word
  ('nothing', reason)             dropped: nobody spoke, or a follow-up without a pause

    LISTENING --wake word--> RECORDING --end_silence of quiet, or max_seconds--> utterance
       |  \\--speech within follow_up s after the robot spoke--> RECORDING (no wake word)
       \\--stop word (always)--> stop
While the robot is speaking (speaking(True)) only the stop word is listened for.

The follow-up window must not swallow the wake word or start on motor noise:
  - the wake word during a follow-up recording restarts it as a normal wake
    (the hum plays, the recording starts afresh);
  - no follow-up starts while the robot moves (moved(), called for every
    non-zero velocity command, counts as moving for motion_settle seconds).
After the wake word, the recording ends on silence only once min_speech of
continuous speech was heard: the tail of the wake word or of the hum must not
end it before the person speaks (it cut off commands at 1.2 s).

Who decides whether the conversation goes on: by default the window opens after
each time the robot speaks, at most max_follow_ups times in a row (or always for
the answer to a question, asked()). The agent can decide instead, after each reply
(converse()): go on (the window opens, past max_follow_ups, up to max_conversation
follow-ups since the wake word: background talk or a TV must not hold it open
forever) or end it (the window closes; the wake word is needed again). While the
agent goes on, a follow-up is kept even without a pause, like an answer to a question.
"""

from collections import deque
import time

import numpy as np

CHUNK = 1280
SECONDS = CHUNK / 16000.0


class Vad:
    """Voice activity for one chunk: webrtcvad, and louder than the background.

    webrtcvad (voiced if at least 2 of the chunk's four 20 ms frames are) takes the
    robot's own steady noise for speech: the lidar's hum and the fan, which the
    ReSpeaker's automatic gain turns up within a second of silence, so recordings
    ran to their limit. A chunk therefore also needs its 200-4000 Hz energy margin_db
    above the background level. The background is followed only on chunks that are
    not speech, slowly (time constant floor_seconds): after speech the gain ramps the
    noise back up to the level it had before, which stays under the margin.
    """

    def __init__(self, aggressiveness=2, margin_db=6.0, floor_seconds=4.0, band=(200, 4000)):
        import webrtcvad
        self.vad = webrtcvad.Vad(aggressiveness)
        self.margin_db = margin_db
        self.alpha = min(1.0, 0.08 / floor_seconds)   # per 80 ms chunk
        self.band = band
        self.floor = None   # dB
        self.loud_run = 0   # chunks over the margin in a row

    def level(self, chunk):
        """Energy in the speech band, in dB."""
        x = np.asarray(chunk, dtype=np.float32)
        spectrum = np.abs(np.fft.rfft(x)) ** 2
        freqs = np.fft.rfftfreq(len(x), 1.0 / 16000)
        energy = spectrum[(freqs >= self.band[0]) & (freqs < self.band[1])].sum()
        return 10.0 * np.log10(energy + 1.0)

    def __call__(self, chunk):
        frames = np.asarray(chunk, dtype=np.int16).reshape(4, 320)
        voiced = sum(self.vad.is_speech(f.tobytes(), 16000) for f in frames) >= 2
        level = self.level(chunk)
        if self.floor is None:
            self.floor = level
        loud = level >= self.floor + self.margin_db
        self.loud_run = self.loud_run + 1 if loud else 0
        # Follow the background on quiet chunks; after 15 s of "loud" in a row the
        # background itself got louder (the lidar started): follow that too.
        if not loud or self.loud_run > 187:
            self.floor += self.alpha * (level - self.floor)
        return voiced and loud


class Listener:

    def __init__(self, scores, vad, wake_word, stop_word=None, wake_threshold=0.5,
                 stop_threshold=0.5, end_silence=0.8, max_seconds=10.0, no_speech=4.0,
                 follow_up=8.0, preroll=0.4, cooldown=2.0, skip_after_wake=0.0,
                 follow_up_start=0.48, answer_start=0.24, answer_window=15.0, max_follow_ups=2,
                 min_speech=0.24,
                 motion_settle=0.5, max_conversation=10, clock=time.monotonic):
        """Set up. scores: chunk -> {word: score} (WakeWords.process); vad: chunk -> bool.

        wake_word: a name, or {name: threshold} for several wake words (any one wakes).
        """
        self.scores, self.vad, self.clock = scores, vad, clock
        self.wake_words = (dict(wake_word) if isinstance(wake_word, dict)
                           else {wake_word: wake_threshold})
        self.stop_word, self.stop_threshold = stop_word, stop_threshold
        # Durations counted in whole chunks (summing 0.08 s drifts below the limit)
        self.end_silence, self.max_chunks, self.no_speech = (
            round(end_silence / SECONDS), round(max_seconds / SECONDS), round(no_speech / SECONDS))
        self.follow_up, self.cooldown = follow_up, cooldown
        # Chunks dropped right after the wake word (the wake beep, heard by the mic)
        self.skip_after_wake = round(skip_after_wake / SECONDS)
        # A follow-up needs this much continuous speech to start (background talk
        # and noise kept a conversation going forever), and at most max_follow_ups
        # follow-ups in a row; then the wake word is needed again
        self.follow_up_start = max(1, round(follow_up_start / SECONDS))
        # An answer the robot waits for (a question, or the agent going on) starts sooner:
        # a short "yes" (~0.3 s) never reached 0.48 s and was dropped, again and again
        # (2026-12-10, "may I turn?")
        self.answer_start = max(1, round(answer_start / SECONDS))
        # ... and has longer to begin than follow_up (people think before answering); the
        # recording still ends at their pause
        self.answer_window = answer_window
        self.max_follow_ups = max_follow_ups
        self.follow_ups = 0
        self.max_conversation = max_conversation
        self.conversation = 0         # follow-ups since the wake word (never reset by asked())
        self.min_speech = max(1, round(min_speech / SECONDS))
        self.motion_settle = motion_settle
        self.moving_until = 0.0
        self.preroll = deque(maxlen=max(1, int(preroll / SECONDS)))
        self.state = 'listening'
        self.muted = False
        self.follow_up_until = 0.0
        self.quiet_until = 0.0        # no new wake trigger before this
        # no new stop before this: only a stop silences the stop word, not a wake
        # ("Rainbow, stop!" has the stop word right after the wake word)
        self.stop_quiet_until = 0.0
        self.voiced_run = 0
        self._recording = None
        self.question = False         # the next follow-up answers the robot's question

    def speaking(self, on):
        """Tell the listener the robot started (True) or stopped (False) talking."""
        was_muted, self.muted = self.muted, on
        if on:
            self.voiced_run = 0
        elif was_muted and self.follow_ups < self.max_follow_ups:
            # only after real speech (not "not speaking" at startup), and not forever
            self.follow_up_until = self.clock() + self.follow_up

    def asked(self):
        """The robot just asked a question (its words ended with '?'): the answer is
        always listened for, even after max_follow_ups (the robot asking someone their
        name on its own got no answer: the wake word was needed again)."""
        self.follow_ups = 0
        self.question = True    # its answer is kept even without a pause
        if not self.muted and self.conversation < self.max_conversation:
            # speaking(False) came first: open the window now
            self.follow_up_until = self.clock() + self.answer_window

    def converse(self, go_on):
        """The agent's decision after its reply was spoken: go on listening for an
        answer without the wake word (True), or end the conversation (False)."""
        if go_on and self.conversation < self.max_conversation:
            self.follow_up_until = self.clock() + self.answer_window
            # The agent is waiting for them: keep their words even without a pause (the
            # no-pause drop is for talk nobody asked for; the agent judges it now)
            self.question = True
            if self._recording is not None and self._recording['follow_up']:
                self._recording['question'] = True    # they started before the decision
        else:
            self.follow_up_until = 0.0
            self.question = False

    def attentive(self):
        """True while it listens for someone: recording, or in the follow-up window
        (the robot just spoke and an answer is taken without the wake word)."""
        return self.state == 'recording' or (
            not self.muted and self.clock() < self.follow_up_until)

    def moved(self):
        """Note a move command (call for every non-zero velocity command)."""
        self.moving_until = self.clock() + self.motion_settle

    def _wake(self, now, chunk):
        """Start a fresh recording on the wake word; follow-ups are allowed again.

        The recording starts with the chunk the wake word fired on: the model fires
        a little after the word ends, so that chunk can hold the start of the command.
        """
        self.quiet_until = now + self.cooldown
        self.follow_ups = 0
        self.conversation = 0
        self._start(follow_up=False, preroll=[chunk])
        return [('wake', False)]

    def feed(self, chunk):
        chunk = np.asarray(chunk, dtype=np.int16)
        now = self.clock()
        scores = self.scores(chunk)
        events = []
        if (self.stop_word and scores.get(self.stop_word, 0.0) >= self.stop_threshold
                and now >= self.stop_quiet_until):
            self.quiet_until = self.stop_quiet_until = now + self.cooldown
            self.state, self._recording = 'listening', None
            # "stop" stops everything, the conversation too: the wake word is needed again
            self.follow_up_until = 0.0
            self.question = False
            return [('stop',)]
        if self.muted:
            return events
        woke = (any(scores.get(w, 0.0) >= t for w, t in self.wake_words.items())
                and now >= self.quiet_until)
        if self.state == 'listening':
            voiced = self.vad(chunk)
            if woke:
                events += self._wake(now, chunk)
            elif now < self.moving_until:
                self.voiced_run = 0             # motor noise is not a follow-up
            elif now < self.follow_up_until:
                self.voiced_run = self.voiced_run + 1 if voiced else 0
                if self.voiced_run >= (self.answer_start if self.question
                                       else self.follow_up_start):
                    self.follow_ups += 1
                    self.conversation += 1
                    self._start(follow_up=True, preroll=list(self.preroll) + [chunk])
                    self._recording['spoke'] = True
                    events.append(('wake', True))
                    return events
            self.preroll.append(chunk)
            return events
        if woke and self._recording['follow_up']:
            return self._wake(now, chunk)
        return self._record(chunk)

    def _start(self, follow_up, preroll):
        self.state = 'recording'
        self.voiced_run = 0
        self.follow_up_until = 0.0
        self._recording = {'chunks': list(preroll), 'follow_up': follow_up, 'spoke': False,
                           'silence': 0, 'time': 0, 'run': 0,
                           'question': follow_up and self.question,
                           'skip': 0 if follow_up else self.skip_after_wake}
        self.question = False

    def _record(self, chunk):
        r = self._recording
        r['time'] += 1
        if r['skip']:
            r['skip'] -= 1
            return []
        r['chunks'].append(chunk)
        if self.vad(chunk):
            r['run'] += 1
            r['silence'] = 0
            if r['run'] >= self.min_speech:
                r['spoke'] = True
        else:
            r['run'] = 0
            r['silence'] += 1
        done = (r['spoke'] and r['silence'] >= self.end_silence) or r['time'] >= self.max_chunks
        if not r['spoke'] and r['time'] >= self.no_speech:
            self.state, self._recording = 'listening', None
            return [('nothing', 'nobody spoke')]
        if done:
            self.state, self._recording = 'listening', None
            if r['follow_up'] and r['time'] >= self.max_chunks and not r['question']:
                # talk that never pauses: background, not a question
                return [('nothing', f'no pause in {self.max_chunks * SECONDS:.0f} s')]
            return [('utterance', np.concatenate(r['chunks']), r['follow_up'])]
        return []
