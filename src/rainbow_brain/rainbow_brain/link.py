"""The link to the Mac agent: a WebSocket server (no ROS in this module).

Runs its own asyncio loop in a thread. One agent at a time: a new connection
replaces the old one. Protocol, JSON text messages (docs/brain.md):

  agent -> brain                      brain -> agent
  hello {token}                       welcome {robot, map, protocol} | error {message}
  ping                                pong
  call {id, skill, args}              result {id, result}
  say {text, answer, listen}          event {event}      state {state}
  status {status}                     utterance {audio (base64 16-bit PCM), rate,
  log {level, text}                              follow_up, speaker} or {handled, text, action}

status is what the agent is doing (rainbow_interfaces/AgentStatus fields, sent on
change), log its log lines (level debug, info, warn or error); both are for Foxglove.
utterance's speaker (optional): the name face recognition gives the person who called.
say's answer (optional, false) marks a reply to a person: spoken even in quiet mode.
say's listen (optional): the agent's decision, once it is spoken: true goes on listening
for an answer without the wake word, false ends the conversation; absent, the voice
node decides as before.

The agent must say hello with the right token first, then ping at least every
heartbeat_timeout seconds; otherwise it is dropped and the brain goes back to
LOCAL mode. Events that happen while no agent is connected are kept (the last
few) and sent as one link_restored event when an agent connects again.

The brain plugs in through a handler object with:
  async call(skill, args) -> dict    run a skill (on the link's loop)
  say(text, answer, listen)          speak (answer: a reply to a person; listen: True,
                                     False or None, see say's listen)
  on_connected(connected: bool)      the mode changed
  state() -> dict                    the state to push
  on_agent_status(status: dict)      the agent's status
  on_agent_log(level, text)          one of its log lines
"""

import asyncio
import contextlib
import json
import os
import secrets
import threading
import time

import websockets
# websockets 14+ (Ubuntu 26.04 has 15) changed serve(); the legacy server is the
# 10.4 behaviour these handlers were written for (process_request(path, headers))
from websockets.legacy.server import serve as ws_serve

PROTOCOL = 1
OFFLINE_EVENTS = 10


def load_token(path):
    """Return the shared token, creating it (owner-readable only) on first use."""
    if not os.path.exists(path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        with os.fdopen(fd, 'w') as f:
            f.write(secrets.token_hex(16) + '\n')
    with open(path) as f:
        return f.read().strip()


class LinkServer:

    def __init__(self, handler, token, host='0.0.0.0', port=8766, info=None,
                 heartbeat_timeout=3.0, state_period=5.0, log=print, enabled=True):
        self.handler = handler
        self.token = token
        self.host, self.port = host, port
        self.info = info or {}
        self.heartbeat_timeout = heartbeat_timeout
        self.state_period = state_period
        self.log = log
        self.loop = None
        self.ws = None              # the connected, authenticated agent
        self.last_seen = 0.0
        self.offline = []           # events while no agent was connected
        # Off (the creature persona): an agent is refused and no events are kept for it
        self.enabled = enabled
        self._refused = False       # the refusal logged (an agent retries every few s)
        self._last_state = 0.0
        self._thread = None
        self._ready = threading.Event()
        self._stop = None

    # Lifecycle (from any thread)

    def start(self):
        self._thread = threading.Thread(target=self._run, name='link', daemon=True)
        self._thread.start()
        if not self._ready.wait(5.0):
            raise RuntimeError('link server did not start')

    def stop(self):
        if self.loop is not None and self._stop is not None:
            self.loop.call_soon_threadsafe(self._stop.set)
            self._thread.join(5.0)

    def set_enabled(self, enabled):
        """Accept the agent or not (thread-safe); off drops a connected one."""
        if self.loop is not None:
            self.loop.call_soon_threadsafe(self._set_enabled, bool(enabled))
        else:
            self.enabled = bool(enabled)

    def _set_enabled(self, enabled):
        self.enabled = enabled
        self._refused = False
        if not enabled:
            self.offline = []
            if self.ws is not None:
                asyncio.ensure_future(self.ws.close())

    @property
    def connected(self):
        return self.ws is not None

    def send_event(self, event):
        """Send an event to the agent, or keep it for when one connects (thread-safe)."""
        if self.loop is not None:
            self.loop.call_soon_threadsafe(self._event, event)

    def send(self, msg):
        """Send a message to the agent if one is connected; dropped otherwise (thread-safe)."""
        if self.loop is not None:
            self.loop.call_soon_threadsafe(self._send_now, msg)

    def _send_now(self, msg):
        if self.ws is not None:
            asyncio.ensure_future(self._send(self.ws, msg))

    def send_state(self):
        if self.loop is not None:
            self.loop.call_soon_threadsafe(self._push_state)

    # The loop

    def _run(self):
        self.loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self.loop)
        self.loop.run_until_complete(self._main())

    async def _main(self):
        self._stop = asyncio.Event()
        async with ws_serve(self._serve, self.host, self.port):
            self._ready.set()
            watch = asyncio.ensure_future(self._watch())
            await self._stop.wait()
            watch.cancel()
            if self.ws is not None:
                await self.ws.close()

    async def _watch(self):
        """Drop a silent agent; push the state now and then."""
        while True:
            await asyncio.sleep(0.5)
            now = time.monotonic()
            if self.ws is not None and now - self.last_seen > self.heartbeat_timeout:
                self.log('agent silent: dropping it')
                await self.ws.close()
            if self.ws is not None and now - self._last_state > self.state_period:
                self._push_state()

    async def _serve(self, ws, path=None):
        try:
            hello = json.loads(await asyncio.wait_for(ws.recv(), 5.0))
        except (asyncio.TimeoutError, ValueError, websockets.ConnectionClosed):
            return
        if hello.get('type') != 'hello' or not secrets.compare_digest(
                str(hello.get('token', '')), self.token):
            await self._send(ws, {'type': 'error', 'message': 'bad token'})
            self.log('agent refused: bad token')
            return
        if not self.enabled:
            await self._send(ws, {'type': 'error', 'message': 'the agent is switched off '
                                  '(the robot is in its creature persona)'})
            if not self._refused:
                self.log('agent refused: switched off (creature persona)')
                self._refused = True
            return
        old, self.ws = self.ws, ws  # take over first: the mode stays remote
        if old is not None:
            self.log('a new agent replaces the connected one')
            await old.close()
        self.last_seen = time.monotonic()
        await self._send(ws, {'type': 'welcome', 'protocol': PROTOCOL, **self.info})
        self.log('agent connected')
        self.handler.on_connected(True)
        if self.offline:
            await self._send(ws, {'type': 'event', 'event': {
                'kind': 'link_restored', 'while_away': self.offline}})
            self.offline = []
        self._push_state()
        try:
            async for raw in ws:
                self.last_seen = time.monotonic()
                await self._message(ws, raw)
        except websockets.ConnectionClosed:
            pass
        finally:
            if self.ws is ws:
                self.ws = None
                self.log('agent disconnected')
                self.handler.on_connected(False)

    async def _message(self, ws, raw):
        try:
            msg = json.loads(raw)
        except ValueError:
            return
        kind = msg.get('type')
        if kind == 'ping':
            await self._send(ws, {'type': 'pong'})
        elif kind == 'say':
            listen = msg.get('listen')
            self.handler.say(str(msg.get('text', '')), msg.get('answer') is True,
                             listen if isinstance(listen, bool) else None)
        elif kind == 'call':
            asyncio.ensure_future(self._call(ws, msg))
        elif kind == 'status' and isinstance(msg.get('status'), dict):
            self.handler.on_agent_status(msg['status'])
        elif kind == 'heard':
            self.handler.on_heard()
        elif kind == 'log':
            self.handler.on_agent_log(str(msg.get('level', 'info')), str(msg.get('text', '')))

    async def _call(self, ws, msg):
        try:
            result = await self.handler.call(str(msg.get('skill')), msg.get('args') or {})
        except Exception as e:  # a skill must never take the link down
            result = {'ok': False, 'message': f'{type(e).__name__}: {e}'}
        await self._send(ws, {'type': 'result', 'id': msg.get('id'), 'result': result})

    def _event(self, event):
        if not self.enabled:
            return
        if self.ws is None:
            self.offline = (self.offline + [event])[-OFFLINE_EVENTS:]
        else:
            asyncio.ensure_future(self._send(self.ws, {'type': 'event', 'event': event}))

    def _push_state(self):
        self._last_state = time.monotonic()
        if self.ws is not None:
            asyncio.ensure_future(self._send(self.ws, {'type': 'state',
                                                       'state': self.handler.state()}))

    @staticmethod
    async def _send(ws, msg):
        with contextlib.suppress(websockets.ConnectionClosed):
            await ws.send(json.dumps(msg))
