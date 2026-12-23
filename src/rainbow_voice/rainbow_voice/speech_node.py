"""Text to speech with espeak-ng, and music (songs the agent found on YouTube).

Interfaces:
  ~/say              rainbow_interfaces/srv/Say   returns once spoken
  /speech/speak      std_msgs/String              say this (kept from the old node)
  /speech/amplitude  std_msgs/UInt16              set the volume, 0-200
  /speech/speaking   std_msgs/Bool (latched)      true while speaking (the voice
                                                  node does not listen meanwhile)
  /speech/question   std_msgs/Empty               what was just said was a question:
                                                  the voice node listens for the answer
  /speech/stop       std_msgs/Empty               stop talking now ("stop" stops everything);
                                                  says already waiting are dropped too;
                                                  stops the music too
  /speech/play       std_msgs/String              play a song: JSON {url, title, headers}
                                                  (an audio stream; ffmpeg plays it on the
                                                  same speaker, at music_volume)
  /speech/music      std_msgs/String (latched)    the song playing, '' when none
  /speech/chirp      std_msgs/String              play a chirp by name (rainbow_voice.chirps:
                                                  made here, no recorded sounds) at
                                                  chirp_volume; after any speech, and
                                                  /speech/speaking true meanwhile

Greek text (mostly Greek letters: the agent's replies to Greek, the phone's talk in
Greek) is spoken with voice_el (mbrola-gr2), the rest with voice.

One speaker: while speaking, the music pauses and then goes on where it was. The
wake word stops it (the microphone must hear the person, not the song), and so
does "stop".
"""

import json
import subprocess
import threading
import time

from rainbow_interfaces.srv import Say
from rainbow_voice import chirps
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Empty, String, UInt16


def is_greek(text):
    """Mostly Greek letters (a reply may carry a Latin name)."""
    greek = sum('\u0370' <= c <= '\u03ff' or '\u1f00' <= c <= '\u1fff' for c in text)
    latin = sum(c.isascii() and c.isalpha() for c in text)
    return greek > latin


class SpeechNode(Node):

    def __init__(self):
        super().__init__('speech')
        self.voice = self.declare_parameter('voice', 'mb-us2').value
        self.voice_el = self.declare_parameter('voice_el', 'mb-gr2').value
        self.speed_el = self.declare_parameter('speed_el', 110).value   # a bit slower
        self.speed = self.declare_parameter('speed', 120).value
        self.word_gap = self.declare_parameter('word_gap', 0.9).value
        # By card name, as the voice node records: on Trixie (2026-12-11) the ReSpeaker
        # became card 0 and plughw:2,0 played into the second HDMI port, silently
        self.device = self.declare_parameter('audio_device', 'plughw:CARD=Lite,DEV=0').value
        self.amplitude = self.declare_parameter('amplitude', 40).value
        self.music_volume = self.declare_parameter('music_volume', 0.3).value
        self.chirp_volume = self.declare_parameter('chirp_volume', 0.5).value

        self.lock = threading.Lock()
        self.process = None         # the espeak-ng speaking now
        self.speaking = False       # in speak(): the speaker is taken
        self.stopped_at = -1e9
        self.music = None           # the song: {url, title, headers, offset (s)}
        self.music_process = None   # the ffmpeg playing it now (None: paused or none)
        self.music_started = 0.0    # monotonic time ffmpeg started, at music['offset']
        # Its own thread: a stop must arrive while a say is speaking
        side = MutuallyExclusiveCallbackGroup()
        self.create_subscription(Empty, '/speech/stop', self.on_stop, 10, callback_group=side)
        self.create_subscription(String, '/speech/play', self.on_play, 10, callback_group=side)
        self.create_subscription(Empty, '/voice/wake',
                                 lambda _m: self.stop_music('wake word'), 10,
                                 callback_group=side)
        self.create_subscription(String, '/speech/speak', lambda m: self.speak(m.data), 10)
        self.create_subscription(String, '/speech/chirp', lambda m: self.chirp(m.data), 10)
        self.create_subscription(UInt16, '/speech/amplitude', self.on_amplitude, 10)
        self.create_service(Say, '~/say', self.on_say)
        self.speaking_pub = self.create_publisher(
            Bool, '/speech/speaking',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.speaking_pub.publish(Bool(data=False))
        self.question_pub = self.create_publisher(Empty, '/speech/question', 10)
        self.music_pub = self.create_publisher(
            String, '/speech/music',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.music_pub.publish(String(data=''))

    def speak(self, text):
        """Speak text; returns an error message, or '' on success."""
        if time.monotonic() - self.stopped_at < 0.5:
            return 'stopped'        # sent before the stop, waiting behind the cut one
        greek = is_greek(text)
        voice, speed = (self.voice_el, self.speed_el) if greek else (self.voice, self.speed)
        cmd = ['espeak-ng', '-v', voice, '-s', str(speed),
               '-g', str(self.word_gap), '-d', self.device,
               '-a', str(self.amplitude), text]
        self.speaking_pub.publish(Bool(data=True))
        with self.lock:
            self.speaking = True
        self.pause_music()
        stopped = False
        try:
            with self.lock:
                self.process = subprocess.Popen(cmd, stdout=subprocess.DEVNULL,
                                                stderr=subprocess.PIPE)
            _, stderr = self.process.communicate(timeout=60)
            stopped = self.process.returncode < 0
            if self.process.returncode > 0:
                error = (f'espeak-ng exit {self.process.returncode} '
                         f'{stderr.decode(errors="replace").strip()}')
                self.get_logger().error(f'espeak-ng failed: {error}')
                return error
            return 'stopped' if stopped else ''
        except (subprocess.TimeoutExpired, OSError) as e:
            self.get_logger().error(f'espeak-ng failed: {e}')
            if self.process is not None:
                self.process.kill()
            return str(e)
        finally:
            with self.lock:
                self.process = None
                self.speaking = False
            self.resume_music()
            self.speaking_pub.publish(Bool(data=False))
            if text.rstrip().endswith('?') and not stopped:
                self.question_pub.publish(Empty())

    def chirp(self, name):
        """Play a chirp (on the speech thread: never over speech); '' or an error."""
        try:
            data = chirps.wav(name, self.chirp_volume)
        except KeyError:
            self.get_logger().warning(f'no chirp called {name!r}: {sorted(chirps.CHIRPS)}')
            return 'unknown chirp'
        if time.monotonic() - self.stopped_at < 0.5:
            return 'stopped'
        self.speaking_pub.publish(Bool(data=True))
        with self.lock:
            self.speaking = True
        self.pause_music()
        try:
            with self.lock:
                self.process = subprocess.Popen(
                    ['aplay', '-q', '-D', self.device, '-'], stdin=subprocess.PIPE,
                    stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
            _, stderr = self.process.communicate(data, timeout=10)
            if self.process.returncode > 0:
                error = stderr.decode(errors='replace').strip()
                self.get_logger().error(f'chirp {name}: aplay failed: {error}')
                return error
            return ''
        except (subprocess.TimeoutExpired, OSError) as e:
            self.get_logger().error(f'chirp {name}: {e}')
            if self.process is not None:
                self.process.kill()
            return str(e)
        finally:
            with self.lock:
                self.process = None
                self.speaking = False
            self.resume_music()
            self.speaking_pub.publish(Bool(data=False))

    def on_stop(self, _msg):
        self.stopped_at = time.monotonic()
        with self.lock:
            if self.process is not None and self.process.poll() is None:
                self.process.terminate()
                self.get_logger().info('stopped talking')
        self.stop_music('stop')

    # Music

    def on_play(self, msg):
        try:
            song = json.loads(msg.data)
            url = str(song['url'])
        except (ValueError, KeyError, TypeError):
            self.get_logger().error('play: not a JSON song with a url')
            return
        self.stop_music('a new song')
        headers = song.get('headers') if isinstance(song.get('headers'), dict) else {}
        title = str(song.get('title') or '')
        with self.lock:
            self.music = {'url': url, 'title': title, 'headers': headers, 'offset': 0.0}
            speaking = self.speaking
        self.music_pub.publish(String(data=title))
        self.get_logger().info(f'playing: {title or url}')
        if not speaking:            # else it starts once the speaking is over
            self.resume_music()

    def music_command(self, music):
        cmd = ['ffmpeg', '-nostdin', '-hide_banner', '-loglevel', 'error',
               '-reconnect', '1', '-reconnect_streamed', '1', '-reconnect_delay_max', '5']
        if music['headers']:
            cmd += ['-headers', ''.join(f'{k}: {v}\r\n' for k, v in music['headers'].items())]
        if music['offset'] > 0.5:
            cmd += ['-ss', f"{music['offset']:.1f}"]
        return cmd + ['-i', music['url'], '-vn', '-af', f'volume={float(self.music_volume)}',
                      '-f', 'alsa', self.device]

    def resume_music(self):
        """Start (or go on with) the song, if there is one and it is not playing."""
        with self.lock:
            if self.music is None or self.music_process is not None or self.speaking:
                return
            try:
                process = subprocess.Popen(self.music_command(self.music),
                                           stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
            except OSError as e:
                self.get_logger().error(f'ffmpeg failed: {e}')
                self.music = None
                process = None
            self.music_process = process
            self.music_started = time.monotonic()
        if process is None:
            self.music_pub.publish(String(data=''))
            return
        threading.Thread(target=self.watch_music, args=(process,), daemon=True).start()

    def watch_music(self, process):
        """The song ended by itself (or failed): forget it."""
        _, stderr = process.communicate()
        with self.lock:
            if self.music_process is not process:
                return              # paused or stopped by us
            self.music_process = None
            self.music = None
        if process.returncode:
            self.get_logger().error(f'music failed: ffmpeg exit {process.returncode} '
                                    f'{stderr.decode(errors="replace").strip()[-300:]}')
        else:
            self.get_logger().info('the song is over')
        self.music_pub.publish(String(data=''))

    def _halt_music(self):
        """Stop ffmpeg (lock held); the song stays, with where it was."""
        process, self.music_process = self.music_process, None
        if process is None:
            return
        if self.music is not None:
            self.music['offset'] += time.monotonic() - self.music_started
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                process.kill()

    def pause_music(self):
        with self.lock:
            self._halt_music()

    def stop_music(self, why):
        with self.lock:
            had = self.music is not None
            self._halt_music()
            self.music = None
        if had:
            self.get_logger().info(f'music stopped ({why})')
            self.music_pub.publish(String(data=''))

    def on_amplitude(self, msg):
        self.amplitude = msg.data

    def on_say(self, request, response):
        if request.volume:
            self.amplitude = request.volume
        error = self.speak(request.text)
        response.success = not error or error == 'stopped'
        response.message = error or 'ok'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = SpeechNode()
    try:
        # Two threads: says one at a time (default group), /speech/stop beside them
        rclpy.spin(node, executor=MultiThreadedExecutor(num_threads=2))
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.stop_music('shutting down')
        node.destroy_node()
        rclpy.try_shutdown()
