"""The microphone's audio for other processes (the phone remote's Listen button).

The voice node is the microphone's only reader, so it passes on what it reads: a
Unix socket (SOCK_SEQPACKET, one message per 80 ms chunk of 16 kHz mono 16-bit
little-endian PCM, 2560 bytes) that any number of clients may connect to. It
costs nothing while no client is connected. A client that falls behind (its
socket buffer full) loses chunks; the microphone never waits for it.
"""

import os
import socket
import threading


class AudioTap:

    def __init__(self, path, log):
        self.path = path
        self.log = log
        self.clients = []
        self.lock = threading.Lock()
        try:
            os.unlink(path)
        except FileNotFoundError:
            pass
        self.server = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.server.bind(path)
        self.server.listen(4)
        threading.Thread(target=self.accept_loop, name='audio_tap', daemon=True).start()

    def accept_loop(self):
        while True:
            try:
                conn, _ = self.server.accept()
            except OSError:
                return              # closed
            conn.setblocking(False)
            with self.lock:
                self.clients.append(conn)
                count = len(self.clients)
            self.log.info(f'audio tap: a listener connected ({count})')

    def send(self, pcm):
        """Pass one chunk (bytes) to every client; called from the audio thread."""
        if not self.clients:
            return
        with self.lock:
            for conn in list(self.clients):
                try:
                    conn.send(pcm)
                except BlockingIOError:
                    pass            # this client is behind: it loses the chunk
                except OSError:
                    self.clients.remove(conn)
                    conn.close()
                    self.log.info(f'audio tap: a listener left ({len(self.clients)})')

    def close(self):
        self.server.close()
        with self.lock:
            for conn in self.clients:
                conn.close()
            self.clients = []
        try:
            os.unlink(self.path)
        except OSError:
            pass
