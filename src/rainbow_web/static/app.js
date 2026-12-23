/* Rainbow's phone remote. Talks to rainbow_web's WebSocket (/ws); see web_node.py. */
'use strict';

const $ = (sel) => document.querySelector(sel);
const $$ = (sel) => Array.from(document.querySelectorAll(sel));

const FOOTPRINT = { length: 0.19, width: 0.14 };    // m (dimensions.xacro)
const BATTERY = { empty: 6.9, full: 8.0 };         // V (the owner's pack)
const DRIVE_HZ = 20;
// voxel top height bands, 0-16 cm (the ToF's obstacles stop at 16 cm)
const VOXEL_COLORS = ['rgba(255, 235, 60, 0.85)', 'rgba(255, 170, 40, 0.85)',
  'rgba(255, 100, 30, 0.9)', 'rgba(255, 30, 30, 0.95)'];
const HEAD_HZ = 15;

const store = {
  get(key, fallback) {
    try { const v = localStorage.getItem('rainbow.' + key); return v === null ? fallback : JSON.parse(v); }
    catch (e) { return fallback; }
  },
  set(key, value) { try { localStorage.setItem('rainbow.' + key, JSON.stringify(value)); } catch (e) { /* private mode */ } },
};

const state = {
  ws: null,
  connected: false,
  mainView: store.get('mainView', 'camera'),   // 'camera' | 'map'
  pip: store.get('pip', true),
  cameraOn: store.get('cameraOn', true),
  pipSize: store.get('pipSize', null),   // [w, h] px of the small view, or the default
  quality: store.get('quality', 'low'),
  boxes: store.get('boxes', true),     // boxes drawn into the robot's video
  top: store.get('topSpeed', 0.3),     // teleop top speed, m/s (the slider)
  speeds: { max_linear: 0.6, min_linear: 0.1, nav: null, nav_min: 0.1, nav_max: 0.6 },
  strafe: false,      // the drive stick's left/right moves sideways; off on every load
  layers: Object.assign({ scan: true, plan: true, places: true, global_costmap: false,
    local_costmap: false, local_voxels: true }, store.get('layers', {})),
  status: null,
  tracker: null,
  flags: {},
  places: [],
  placesMap: '',
  maps: null,         // the mapper's state (/maps/state): mapping, saved maps, auto map
  noticeSeen: null,   // the mapper's last notice shown as a toast
  mapNameFor: '',     // the mapping session the name box was filled for
  nav: null,
  navEnded: -1e9,     // when the last place trip ended (performance.now())
  goal: null,         // Nav2's current goal while active (onGoal)
  callId: 0,
  pending: {},
};

/* ---------------------------------------------------------------- connection */

function connect() {
  const ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
  ws.binaryType = 'arraybuffer';
  state.ws = ws;
  ws.onopen = () => {
    state.connected = true;
    $('#conn').classList.add('ok');
    $('#offline').classList.add('hidden');
    sendWant(true);
    if (state.strafe) send({ t: 'kinematics', mecanum: true });  // the robot forgot the closed page's
  };
  ws.onclose = () => {
    state.connected = false;
    $('#conn').classList.remove('ok');
    $('#offline').classList.remove('hidden');
    talk.render();
    sticks.forEach((s) => s.release());
    lastWant = '';
    setTimeout(connect, 1000);
  };
  ws.onerror = () => ws.close();
  ws.onmessage = (ev) => {
    if (typeof ev.data === 'string') onMessage(JSON.parse(ev.data));
    else if (new Uint8Array(ev.data, 0, 1)[0] === 0x41) listen.chunk(ev.data);   // "AU": audio
    else camera.frame(ev.data);
  };
}

function send(msg) {
  if (state.ws && state.ws.readyState === WebSocket.OPEN) {
    state.ws.send(JSON.stringify(msg));
    return true;
  }
  return false;
}

function call(op, args = {}, quiet = false) {
  const id = ++state.callId;
  return new Promise((resolve) => {
    if (!send({ t: 'call', id, op, args })) {
      toast('Not connected', true);
      resolve({ ok: false });
      return;
    }
    state.pending[id] = (res) => {
      if (!quiet || !res.ok) toast(res.message || (res.ok ? 'done' : 'failed'), !res.ok);
      resolve(res);
    };
  });
}

let lastWant = '';
function sendWant(force = false) {
  const visible = document.visibilityState === 'visible';
  const shown = (v) => visible && (state.mainView === v || state.pip);
  const mapShown = shown('map');
  const want = {
    t: 'want',
    camera: shown('camera') && state.cameraOn,
    map: mapShown,
    global_costmap: mapShown && state.layers.global_costmap,
    local_costmap: mapShown && state.layers.local_costmap,
    local_voxels: mapShown && state.layers.local_voxels,
    system: visible && tabOpen('system'),
    speed: visible,    // the speedometer (not while the page is hidden)
    audio: visible && listen.on,
    // with H.264, "Fast" is 640 px and "Sharp" the camera's size (the Hailo's encoders)
    quality: H264 ? { low: 'h264', high: 'h264_high' }[state.quality] : state.quality,
    boxes: state.boxes,
  };
  const key = JSON.stringify(want);
  if (force || key !== lastWant) {
    if (send(want)) lastWant = key;
  }
}

function onMessage(m) {
  switch (m.t) {
    case 'status': state.status = m; renderStatus(); break;
    case 'speeds': setSpeeds(m); break;
    case 'speed': showSpeed(m.v); break;
    case 'map_view': onMapView(m); break;
    case 'flag': state.flags[m.name] = m.value; renderStatus(); break;
    case 'system': state.system = m; renderSystemTab(); break;
    case 'tracker': state.tracker = m; renderStatus(); break;
    case 'map': mapView.setMap(m); break;
    case 'costmap': mapView.setCostmap(m); break;
    case 'voxels': mapView.setVoxels(m); break;
    case 'goal': onGoal(m); break;
    case 'relocalize': onRelocalize(m); break;
    case 'trip': onTrip(m); break;
    case 'pose': {
      const first = !mapView.pose;
      mapView.pose = m;
      if (first) mapView.fit();
      mapView.dirty();
      break;
    }
    case 'scan': mapView.scan = m; mapView.scanAt = performance.now(); mapView.dirty(); break;
    case 'plan': mapView.plan = m.points; mapView.dirty(); break;
    case 'maps': onMaps(m); break;
    case 'places': state.places = m.places; state.placesMap = m.map; renderPlaces(); mapView.dirty(); break;
    case 'nav': onNav(m); break;
    case 'audio': if (!m.ok && listen.on) toast('No sound: is the voice program running?', true); break;
    case 'log': addLog(m); break;
    case 'logs': m.entries.forEach(addLog); break;
    case 'pong': {
      const rtt = Math.round(performance.now() - m.time);
      state.rtt = rtt;
      renderStatusTab();     // shown there and in the System tab, no longer a chip
      break;
    }
    case 'result': {
      const cb = state.pending[m.id];
      delete state.pending[m.id];
      if (cb) cb(m);
      break;
    }
    default: break;
  }
}

/* ---------------------------------------------------------------- toast */

let toastTimer = 0;
function toast(text, bad = false) {
  const el = $('#toast');
  el.textContent = text;
  el.classList.toggle('bad', bad);
  el.classList.remove('hidden');
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => el.classList.add('hidden'), bad ? 4000 : 2200);
}

/* ---------------------------------------------------------------- views */

function applyPipSize() {
  const root = document.documentElement.style;
  if (state.pipSize) {
    root.setProperty('--pip-w', `${state.pipSize[0]}px`);
    root.setProperty('--pip-h', `${state.pipSize[1]}px`);
  }
  // the handle sits on the small view's free corner (bottom left)
  const handle = $('#pip-handle');
  handle.classList.toggle('hidden', !state.pip);
  const r = $('#pip').getBoundingClientRect();
  handle.style.left = `${r.left - 6}px`;
  handle.style.top = `${r.bottom - 24}px`;
}

(function pipResize() {
  const handle = $('#pip-handle');
  let start = null;
  handle.addEventListener('pointerdown', (e) => {
    handle.setPointerCapture(e.pointerId);
    const r = $('#pip').getBoundingClientRect();
    start = { right: r.right, top: r.top };
    e.preventDefault();
    e.stopPropagation();
  });
  handle.addEventListener('pointermove', (e) => {
    if (!start) return;
    const w = Math.min(innerWidth * 0.8, Math.max(150, start.right - e.clientX));
    const h = Math.min(innerHeight * 0.85, Math.max(90, e.clientY - start.top));
    state.pipSize = [Math.round(w), Math.round(h)];
    applyPipSize();
  });
  const end = () => {
    if (!start) return;
    start = null;
    store.set('pipSize', state.pipSize);
  };
  handle.addEventListener('pointerup', end);
  handle.addEventListener('pointercancel', end);
})();

function layoutViews() {
  // sizes come from the CSS (.in-pip is the small view); this only says which is which
  $('#pip').classList.toggle('hidden', !state.pip);
  applyPipSize();
  const camMain = state.mainView === 'camera';
  const place = (el, note, inPip) => {
    const visible = !inPip || state.pip;
    for (const e of [el, note]) e.classList.toggle('in-pip', inPip);
    el.classList.toggle('off', !visible);
    note.dataset.slotVisible = visible ? '1' : '';
  };
  place($('#camera'), $('#camera-empty'), !camMain);
  place($('#map'), $('#map-empty'), camMain);
  $('#maptools').classList.toggle('hidden', camMain);
  if (camMain) mapView.setTool(null);
  mapView.resize();
  camera.updateNote();
  mapView.updateNote();
  sendWant();
}

function swapViews() {
  state.mainView = state.mainView === 'camera' ? 'map' : 'camera';
  store.set('mainView', state.mainView);
  layoutViews();
}

/* ---------------------------------------------------------------- listen */

// The robot's microphone: G.711 mu-law, 16 kHz mono, 80 ms per message ("AU" first).
const MULAW = (() => {
  const t = new Float32Array(256);
  for (let i = 0; i < 256; i++) {
    const u = ~i & 0xff;
    const exp = (u >> 4) & 7;
    const x = ((((u & 0x0f) << 3) + 0x84) << exp) - 0x84;
    t[i] = (u & 0x80 ? -x : x) / 32768;
  }
  return t;
})();

/* Talk through the robot: hold 🎙️, speak, let go. The phone's microphone (HTTPS
   only) is recorded, resampled to 16 kHz 16-bit and sent (call talk); the agent's
   Whisper on the Mac writes it out and the robot says it with its own voice. Only
   while the agent is connected (status mode remote); the mic is open only while held. */
const talk = {
  ctx: null, stream: null, proc: null, chunks: [], timer: 0, busy: false,
  supported() {
    return window.isSecureContext && !!(navigator.mediaDevices && navigator.mediaDevices.getUserMedia);
  },
  available() {
    return this.supported() && state.connected && !!state.status && state.status.mode === 'remote';
  },
  render() {
    const ok = this.available();
    const btn = $('#btn-talk');
    btn.disabled = !ok;
    btn.title = ok ? 'Hold to talk: Whisper writes it out and Rainbow says it'
      : !this.supported() ? 'Talking needs the page on https://rainbow.local'
        : 'Talking needs Whisper: the agent on the Mac is not connected';
    // the agent on the Mac: the AI, Whisper and talking through the robot
    const agent = state.connected && !!state.status && state.status.mode === 'remote';
    chip('#chip-ai', '✨', agent ? 'ok' : 'bad');
    $('#chip-ai').title = agent ? 'The agent (AI, Whisper) is connected'
      : 'The agent on the Mac (AI, Whisper) is not connected';
  },
  async start() {
    if (!this.available() || this.busy) return;
    this.busy = true;
    // the audio context first, in the tap itself (iOS starts it only from a gesture)
    this.ctx = new (window.AudioContext || window.webkitAudioContext)();
    try {
      this.stream = await navigator.mediaDevices.getUserMedia({ audio: {
        channelCount: 1, echoCancellation: true, noiseSuppression: true, autoGainControl: true } });
    } catch (e) {
      toast('No microphone: allow it for this page', true);
      this.ctx.close();
      this.ctx = null;
      this.busy = false;
      return;
    }
    if (this.ctx.state === 'suspended') await this.ctx.resume();
    const src = this.ctx.createMediaStreamSource(this.stream);
    this.proc = this.ctx.createScriptProcessor(4096, 1, 1);
    this.chunks = [];
    this.proc.onaudioprocess = (e) => this.chunks.push(new Float32Array(e.inputBuffer.getChannelData(0)));
    src.connect(this.proc);
    this.proc.connect(this.ctx.destination);   // silent: its output stays zero
    $('#btn-talk').classList.add('rec');
    this.timer = setTimeout(() => this.stop(), 15000);   // 15 s at most
    if (this.released) this.stop();                       // let go while starting
  },
  async stop() {
    this.released = true;
    if (!this.stream) return;
    // take everything before the first await: letting go fires pointerup and then
    // pointerleave, and the second stop() must find nothing (it sent an empty clip)
    const { ctx, stream, proc, chunks } = this;
    this.stream = this.ctx = this.proc = null;
    this.chunks = [];
    clearTimeout(this.timer);
    const rate = ctx.sampleRate;
    proc.disconnect();
    stream.getTracks().forEach((t) => t.stop());
    $('#btn-talk').classList.remove('rec');
    await ctx.close();
    this.busy = false;
    const total = chunks.reduce((n, c) => n + c.length, 0);
    const all = new Float32Array(total);
    let o = 0;
    for (const c of chunks) { all.set(c, o); o += c.length; }
    // to 16 kHz (linear) 16-bit, then base64
    const n = Math.floor(total * 16000 / rate);
    const pcm = new Int16Array(n);
    for (let i = 0; i < n; i++) {
      const x = i * rate / 16000;
      const j = Math.floor(x);
      const a = all[j] || 0;
      const b = j + 1 < total ? all[j + 1] : a;
      pcm[i] = Math.max(-1, Math.min(1, a + (b - a) * (x - j))) * 32767;
    }
    const bytes = new Uint8Array(pcm.buffer);
    let bin = '';
    for (let i = 0; i < bytes.length; i += 0x8000) bin += String.fromCharCode.apply(null, bytes.subarray(i, i + 0x8000));
    call('talk', { audio: btoa(bin) });
  },
};

const listen = {
  on: false,
  ctx: null,
  next: 0,          // when the next chunk starts playing (AudioContext time)
  LEAD: 0.25,       // s buffered against Wi-Fi jitter
  MAX_LAG: 1.0,     // s: more queued than this and it starts over (keeps the delay low)
  toggle() { if (this.on) this.stop(); else this.start(); },
  start() {
    const AC = window.AudioContext || window.webkitAudioContext;
    if (!AC) { toast('This browser cannot play sound', true); return; }
    // iPhone: play even with the silent switch on (Safari 16.4+)
    try { if (navigator.audioSession) navigator.audioSession.type = 'playback'; } catch (e) { /* older */ }
    if (!this.ctx) this.ctx = new AC();
    this.ctx.resume();     // in the tap: browsers start sound only after one
    this.on = true;
    this.next = 0;
    this.render();
    sendWant();
  },
  stop() {
    this.on = false;
    if (this.ctx) this.ctx.suspend();
    this.render();
    sendWant();
  },
  render() {
    const b = $('#btn-listen');
    b.textContent = this.on ? '🔊' : '🔇';
    b.classList.toggle('on', this.on);
  },
  chunk(data) {
    if (!this.on || !this.ctx) return;
    const codes = new Uint8Array(data, 2);
    const buf = this.ctx.createBuffer(1, codes.length, 16000);
    const out = buf.getChannelData(0);
    for (let i = 0; i < codes.length; i++) out[i] = MULAW[codes[i]];
    const now = this.ctx.currentTime;
    if (this.next < now || this.next > now + this.MAX_LAG) this.next = now + this.LEAD;
    const src = this.ctx.createBufferSource();
    src.buffer = buf;
    src.connect(this.ctx.destination);
    src.start(this.next);
    this.next += buf.duration;
  },
};

/* ---------------------------------------------------------------- camera */

// H.264 ("Fast"): WebCodecs where the browser offers it (HTTPS or localhost only),
// else Media Source Extensions (fmp4.js wraps each frame in an MP4 fragment; iPhones
// have only ManagedMediaSource, iOS 17.1+); without either, "Fast" is a small JPEG.
const WEBCODECS = typeof VideoDecoder === 'function';
const MS = window.ManagedMediaSource || window.MediaSource;
const MSE = !WEBCODECS && !!MS && !!window.Fmp4
  && MS.isTypeSupported('video/mp4; codecs="avc1.42E01E"');
const H264 = WEBCODECS || MSE;

function hasIdr(bytes) {
  for (let i = 0; i + 3 < bytes.length; i++) {
    if (bytes[i] === 0 && bytes[i + 1] === 0 && bytes[i + 2] === 1 && (bytes[i + 3] & 0x1f) === 5) return true;
  }
  return false;
}

const camera = {
  el: $('#camera'),
  lastFrame: 0,
  decoder: null,
  waitKey: true,
  ts: 0,
  frame(buf) {
    const bytes = new Uint8Array(buf);
    if (bytes[0] === 0) this.h264(buf, bytes);
    else createImageBitmap(new Blob([buf], { type: 'image/jpeg' }))
      .then((bm) => { this.draw(bm, bm.width, bm.height); bm.close(); })
      .catch(() => {});
  },
  draw(src, w, h) {
    if (this.el.width !== w || this.el.height !== h) {
      this.el.width = w;
      this.el.height = h;
    }
    this.el.getContext('2d').drawImage(src, 0, 0, w, h);
    this.lastFrame = performance.now();
    this.updateNote();
  },
  h264(buf, bytes) {
    if (MSE) { msePlayer.push(bytes); return; }
    if (!WEBCODECS) return;
    if (!this.decoder || this.decoder.state === 'closed') {
      this.decoder = new VideoDecoder({
        output: (f) => { this.draw(f, f.displayWidth, f.displayHeight); f.close(); },
        error: () => { this.decoder = null; },
      });
      this.decoder.configure({ codec: 'avc1.42E01F', optimizeForLatency: true });
      this.waitKey = true;
    }
    const key = hasIdr(bytes);
    if (this.decoder.decodeQueueSize > 3) this.waitKey = true;   // behind: skip to a keyframe
    if (this.waitKey && !key) return;
    this.waitKey = false;
    this.ts += 66667;
    this.decoder.decode(new EncodedVideoChunk({ type: key ? 'key' : 'delta', timestamp: this.ts, data: buf }));
  },
  updateNote() {
    const note = $('#camera-empty');
    const fresh = performance.now() - this.lastFrame < 3000;
    note.classList.toggle('hidden', fresh || !note.dataset.slotVisible);
    note.textContent = !state.connected ? '' : state.cameraOn ? 'No camera picture' : 'Camera off';
  },
};
setInterval(() => camera.updateNote(), 1000);

// H.264 through MSE: a hidden <video> plays the fragments, each new picture is drawn
// on the camera canvas. Frames have fixed 1/15 s slots; the player keeps ~0.1 s
// buffered to even out Wi-Fi's bunches, plays a little faster or slower to stay
// there (jumping only when over 1 s behind) and forgets what it played. A pause in
// the stream (camera off, page hidden) starts it afresh with the next keyframe.
// (Played at the newest frame with arrival times, it drew 5 of 49 bunched frames.)
const msePlayer = {
  video: null,
  source: null,
  buffer: null,
  mux: null,
  codec: null,
  queue: [],
  lastAt: 0,
  broken: false,
  start() {
    this.stop();
    const v = document.createElement('video');
    v.muted = true;
    v.autoplay = true;
    v.playsInline = true;
    v.disableRemotePlayback = true;    // ManagedMediaSource needs it (no AirPlay)
    v.setAttribute('playsinline', '');
    v.className = 'mse-video';
    document.body.appendChild(v);
    const source = new MS();
    source.addEventListener('sourceopen', () => this.feed(), { once: true });
    v.src = URL.createObjectURL(source);
    this.video = v;
    this.source = source;
    this.mux = new Fmp4(15);
    this.codec = null;
    this.queue = [];
    this.broken = false;
    let shown = -1;
    const draw = () => {
      if (this.video !== v) return;
      if (v.videoWidth && v.currentTime !== shown) {
        shown = v.currentTime;
        camera.draw(v, v.videoWidth, v.videoHeight);
      }
      if (v.requestVideoFrameCallback) v.requestVideoFrameCallback(draw);
      else requestAnimationFrame(draw);
    };
    draw();
  },
  stop() {
    if (!this.video) return;
    URL.revokeObjectURL(this.video.src);
    this.video.removeAttribute('src');
    this.video.load();
    this.video.remove();
    this.video = this.source = this.buffer = null;
  },
  push(bytes, again = false) {
    const now = performance.now();
    if (!this.video || this.broken || now - this.lastAt > 1500) this.start();
    this.lastAt = now;
    const out = this.mux.push(bytes);
    if (!out) return;                        // waiting for a keyframe
    if (out.init) {
      if (this.codec && !again) { this.start(); this.push(bytes, true); return; }  // new size
      this.codec = out.codec;
      this.queue.push(out.init);
    }
    if (this.queue.length > 8) {             // behind: drop to the next keyframe
      if (!out.key) return;
      this.queue = this.queue.filter((q) => q === out.init);
    }
    this.queue.push(out.fragment);
    this.feed();
  },
  feed() {
    if (!this.source || this.source.readyState !== 'open' || !this.codec) return;
    try {
      if (!this.buffer) {
        this.buffer = this.source.addSourceBuffer(`video/mp4; codecs="${this.codec}"`);
        this.buffer.mode = 'segments';
        this.buffer.addEventListener('updateend', () => this.updated());
        this.buffer.addEventListener('error', () => { this.broken = true; });
      }
      if (this.buffer.updating || !this.queue.length) return;
      this.buffer.appendBuffer(this.queue.shift());
    } catch (e) {
      this.broken = true;                    // e.g. QuotaExceededError: start afresh
    }
  },
  updated() {
    const v = this.video;
    const b = this.buffer;
    if (!v || !b) return;
    if (b.buffered.length) {
      const start = b.buffered.start(b.buffered.length - 1);
      const end = b.buffered.end(b.buffered.length - 1);
      if (v.currentTime < start || end - v.currentTime > 1.0) {
        v.currentTime = Math.max(start, end - 0.1);
      }
      const behind = end - v.currentTime;
      // ~0.1 s buffered: 0.9x when nearly empty, up to 1.25x when behind
      v.playbackRate = Math.min(1.25, Math.max(0.9, 1 + (behind - 0.1) * 0.8));
      if (v.currentTime - b.buffered.start(0) > 10) {
        try { b.remove(0, v.currentTime - 5); return; } catch (e) { /* next time */ }
      }
      // start once there is something to play through (e.g. iOS Low Power Mode
      // refuses: retried on a touch)
      if (v.paused && behind >= 0.06) v.play().catch(() => {});
    }
    this.feed();
  },
};
if (MSE) {
  document.addEventListener('pointerdown', () => {
    if (msePlayer.video && msePlayer.video.paused) msePlayer.video.play().catch(() => {});
  }, { passive: true });
}
setInterval(() => send({ t: 'ping', time: performance.now() }), 2000);

/* ---------------------------------------------------------------- map */

const mapView = {
  canvas: $('#map'),
  ctx: $('#map').getContext('2d'),
  dpr: 1,
  w: 0,
  h: 0,
  map: null,          // {width, height, resolution, origin, img}
  costmaps: {},
  voxels: null,       // {cols: Int16Array of (x, y, top) cm in the map, cell: cm, at}
  pose: null,
  scan: null,
  scanAt: 0,
  plan: [],
  center: null,       // world point at the canvas centre
  scale: 60,          // px per metre
  follow: true,
  headingUp: false,
  userRot: store.get('mapRot', 0),   // the map's own rotation (rad), set by a two-finger twist
  fitted: true,       // zoom chosen automatically (until the user zooms)
  tool: null,         // 'goal' | 'pose' | 'place'
  draft: null,        // {x, y, yaw} while placing an arrow
  pending: null,      // a goal or pose marked, waiting for Go / Set (two steps)
  goal: null,
  needsDraw: false,

  setMap(m) {
    const img = new Image();
    img.onload = () => {
      this.map = Object.assign({}, m, { img });
      delete this.map.png;
      this.fit();
      this.updateNote();
      this.dirty();
    };
    img.src = 'data:image/png;base64,' + m.png;
  },
  setCostmap(m) {
    const img = new Image();
    img.onload = () => {
      this.costmaps[m.name] = Object.assign({}, m, { img });
      delete this.costmaps[m.name].png;
      this.dirty();
    };
    img.src = 'data:image/png;base64,' + m.png;
  },
  setVoxels(m) {
    const bin = atob(m.data);
    const bytes = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) bytes[i] = bin.charCodeAt(i);
    this.voxels = { cols: new Int16Array(bytes.buffer), cell: m.cell, at: performance.now() };
    this.dirty();
  },
  // whole map in view, or with a pose ~3 m around the robot
  fit() {
    if (!this.fitted || !this.w || !this.h) return;
    const m = this.map;
    if (this.pose && this.follow) {
      this.scale = Math.min(this.w, this.h) / 3;
    } else if (m) {
      if (!this.follow || !this.pose) {
        this.center = { x: m.origin[0] + m.width * m.resolution / 2,
          y: m.origin[1] + m.height * m.resolution / 2 };
      }
      this.scale = Math.min(this.w / (m.width * m.resolution),
        this.h / (m.height * m.resolution)) * 0.92;
    }
    this.dirty();
  },
  updateNote() {
    const note = $('#map-empty');
    note.classList.toggle('hidden', !!this.map || !note.dataset.slotVisible);
  },
  resize() {
    const r = this.canvas.getBoundingClientRect();
    this.dpr = window.devicePixelRatio || 1;
    this.w = r.width;
    this.h = r.height;
    this.canvas.width = Math.round(r.width * this.dpr);
    this.canvas.height = Math.round(r.height * this.dpr);
    if (pendingView && this.w) { const v = pendingView; pendingView = null; onMapView(v); }
    this.fit();
    this.dirty();
  },
  dirty() {
    if (!this.needsDraw) {
      this.needsDraw = true;
      requestAnimationFrame(() => this.draw());
    }
  },
  rotation() {
    if (this.headingUp && this.pose) return this.pose.yaw - Math.PI / 2;
    return this.userRot;
  },
  // world (x, y) -> canvas px
  toScreen(x, y) {
    const c = this.center || { x: 0, y: 0 };
    const rot = this.rotation();
    const dx = x - c.x;
    const dy = y - c.y;
    const cos = Math.cos(-rot);
    const sin = Math.sin(-rot);
    const rx = dx * cos - dy * sin;
    const ry = dx * sin + dy * cos;
    return [this.w / 2 + rx * this.scale, this.h / 2 - ry * this.scale];
  },
  toWorld(px, py) {
    const c = this.center || { x: 0, y: 0 };
    const rot = this.rotation();
    const rx = (px - this.w / 2) / this.scale;
    const ry = -(py - this.h / 2) / this.scale;
    const cos = Math.cos(rot);
    const sin = Math.sin(rot);
    return { x: c.x + rx * cos - ry * sin, y: c.y + rx * sin + ry * cos };
  },
  screenAngle(yaw) { return -(yaw - this.rotation()); },
  // Zoom to scale keeping the world point under (px, py) in place (the robot stays
  // centred while following)
  zoomAt(px, py, scale) {
    scale = Math.min(800, Math.max(4, scale));
    this.fitted = false;
    if (this.follow && this.pose) { this.scale = scale; this.dirty(); return; }
    const before = this.toWorld(px, py);
    this.scale = scale;
    const after = this.toWorld(px, py);
    if (this.center) {
      this.center = { x: this.center.x + before.x - after.x, y: this.center.y + before.y - after.y };
    }
    this.fitted = false;
    this.dirty();
  },
  // Wheel zoom eased over a few frames towards zoomTarget, about the cursor
  zoomTarget: null,
  zoomAnchor: [0, 0],
  smoothZoom(px, py, factor) {
    this.zoomTarget = Math.min(800, Math.max(4, (this.zoomTarget || this.scale) * factor));
    this.zoomAnchor = [px, py];
    if (this.zoomAnimating) return;
    this.zoomAnimating = true;
    const step = () => {
      const t = this.zoomTarget;
      if (t == null) { this.zoomAnimating = false; return; }
      const next = this.scale + (t - this.scale) * 0.3;
      const done = Math.abs(next - t) < t * 0.003;
      this.zoomAt(this.zoomAnchor[0], this.zoomAnchor[1], done ? t : next);
      if (done) { this.zoomTarget = null; this.zoomAnimating = false; scheduleViewSave(); return; }
      requestAnimationFrame(step);
    };
    requestAnimationFrame(step);
  },
  setRotation(r, snap) {
    const q = Math.PI / 2;
    if (snap && Math.abs(r - Math.round(r / q) * q) < 0.035) r = Math.round(r / q) * q;   // snaps to 90 deg within 2 deg
    this.userRot = Math.atan2(Math.sin(r), Math.cos(r));
    $('#north-arrow').style.transform = `rotate(${this.userRot}rad)`;
    showRot(this.userRot);
    this.dirty();
  },
  setTool(tool) {
    this.tool = tool;
    this.draft = null;
    this.pending = null;
    showConfirm(null);
    $$('#maptools .mode').forEach((b) => b.classList.toggle('on', b.dataset.tool === tool));
    const hints = {
      goal: 'Tap where to go, drag to set the direction',
      pose: 'Tap where the robot is, drag the way it faces',
      place: 'Tap the place, drag the direction, then name it',
    };
    if (tool === 'goal' || tool === 'pose') hints[tool] += ', then press ' + (tool === 'goal' ? 'Go' : 'Set');
    $('#hint').textContent = hints[tool] || '';
    $('#hint').classList.toggle('hidden', !tool);
    this.dirty();
  },

  draw() {
    this.needsDraw = false;
    const ctx = this.ctx;
    ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
    ctx.clearRect(0, 0, this.w, this.h);
    if (this.follow && this.pose) this.center = { x: this.pose.x, y: this.pose.y };
    if (!this.center) return;
    const rot = this.rotation();

    // world transform: metres, y up
    ctx.save();
    ctx.translate(this.w / 2, this.h / 2);
    ctx.scale(this.scale, -this.scale);
    ctx.rotate(-rot);
    ctx.translate(-this.center.x, -this.center.y);
    ctx.imageSmoothingEnabled = this.scale < 40;
    const grid = (g) => {
      ctx.save();
      ctx.translate(g.origin[0], g.origin[1]);
      ctx.rotate(g.origin[2]);
      ctx.scale(g.resolution, -g.resolution);
      ctx.drawImage(g.img, 0, -g.height);
      ctx.restore();
    };
    if (this.map) grid(this.map);
    for (const name of ['global_costmap', 'local_costmap']) {
      if (state.layers[name] && this.costmaps[name]) grid(this.costmaps[name]);
    }
    const px = 1 / this.scale;    // one screen pixel in metres

    // local voxels (the ToF's obstacles) seen from above, coloured by their top:
    // yellow near the floor, red at 16 cm and up; hidden when 3 s old
    const vox = this.voxels;
    if (state.layers.local_voxels && vox && performance.now() - vox.at < 3000) {
      const d = Math.max(vox.cell / 100, 2 * px);
      for (let b = 0; b < VOXEL_COLORS.length; b++) {
        ctx.fillStyle = VOXEL_COLORS[b];
        for (let i = 0; i < vox.cols.length; i += 3) {
          const band = Math.min(VOXEL_COLORS.length - 1,
            Math.max(0, Math.floor(vox.cols[i + 2] / 16 * VOXEL_COLORS.length)));
          if (band !== b) continue;
          ctx.fillRect(vox.cols[i] / 100 - d / 2, vox.cols[i + 1] / 100 - d / 2, d, d);
        }
      }
    }

    if (state.layers.plan && this.plan && this.plan.length > 1) {
      ctx.beginPath();
      ctx.moveTo(this.plan[0][0], this.plan[0][1]);
      for (const p of this.plan) ctx.lineTo(p[0], p[1]);
      ctx.strokeStyle = '#3ddc84';
      ctx.lineWidth = 3 * px;
      ctx.lineJoin = 'round';
      ctx.stroke();
    }

    if (state.layers.scan && this.scan) {
      const age = (performance.now() - this.scanAt) / 1000;
      if (age < 3) {
        const s = this.scan;
        const [lx, ly, lyaw] = s.pose;
        ctx.fillStyle = `rgba(255, 64, 64, ${age < 1 ? 0.95 : 0.4})`;
        const d = Math.max(2.5 * px, 0.012);
        for (let i = 0; i < s.ranges.length; i++) {
          const r = s.ranges[i];
          if (!r) continue;
          const a = lyaw + s.angle_min + i * s.angle_inc;
          ctx.fillRect(lx + Math.cos(a) * r / 100 - d / 2, ly + Math.sin(a) * r / 100 - d / 2, d, d);
        }
      }
    }

    if (this.pose) {
      ctx.save();
      ctx.translate(this.pose.x, this.pose.y);
      ctx.rotate(this.pose.yaw);
      const L = FOOTPRINT.length;
      const W = FOOTPRINT.width;
      ctx.fillStyle = 'rgba(74, 163, 255, 0.85)';
      ctx.strokeStyle = '#fff';
      ctx.lineWidth = 1.5 * px;
      ctx.beginPath();
      ctx.rect(-L / 2, -W / 2, L, W);
      ctx.fill();
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(L / 2 + 0.05, 0);
      ctx.lineTo(L / 2 - 0.03, W / 2 - 0.02);
      ctx.lineTo(L / 2 - 0.03, -W / 2 + 0.02);
      ctx.closePath();
      ctx.fillStyle = '#fff';
      ctx.fill();
      ctx.restore();
    }
    ctx.restore();

    // screen-space overlays: places, goal, draft arrow
    if (placesShown()) {
      ctx.font = '600 12px system-ui, sans-serif';
      ctx.textAlign = 'center';
      const boxes = [];
      for (const p of state.places) {
        const [sx, sy] = this.toScreen(p.x, p.y);
        if (sx < -50 || sy < -50 || sx > this.w + 50 || sy > this.h + 50) continue;
        this.arrow(sx, sy, this.screenAngle(p.yaw), p.confirmed ? '#f5b942' : '#b39ddb', 9);
        const tw = ctx.measureText(p.name).width + 6;
        const box = [sx - tw / 2, sy - 28, sx + tw / 2, sy - 12];
        if (boxes.some((b) => box[0] < b[2] && b[0] < box[2] && box[1] < b[3] && b[1] < box[3])) continue;
        boxes.push(box);
        ctx.lineWidth = 3;
        ctx.strokeStyle = 'rgba(0,0,0,0.8)';
        ctx.strokeText(p.name, sx, sy - 14);
        ctx.fillStyle = '#fff';
        ctx.fillText(p.name, sx, sy - 14);
      }
    }
    if (this.goal) {
      const [sx, sy] = this.toScreen(this.goal.x, this.goal.y);
      this.arrow(sx, sy, this.screenAngle(this.goal.yaw), '#3ddc84', 11);
    }
    if (this.draft) {
      const colours = { goal: '#3ddc84', pose: '#4aa3ff', place: '#f5b942' };
      const colour = colours[this.tool] || '#fff';
      const [sx, sy] = this.toScreen(this.draft.x, this.draft.y);
      const f = this.draft.finger;
      if (f) {
        // the line to the finger shows the direction exactly; the angle in degrees
        ctx.save();
        ctx.strokeStyle = colour;
        ctx.lineWidth = 2;
        ctx.setLineDash([6, 4]);
        ctx.beginPath();
        ctx.moveTo(sx, sy);
        ctx.lineTo(f[0], f[1]);
        ctx.stroke();
        ctx.restore();
      }
      this.arrow(sx, sy, this.screenAngle(this.draft.yaw), colour, 14, true);
      if (this.draft.aimed) {
        const deg = Math.round(this.draft.yaw * 180 / Math.PI);
        const label = `${deg}°`;
        ctx.font = '700 14px system-ui, sans-serif';
        ctx.textAlign = 'center';
        ctx.lineWidth = 4;
        ctx.strokeStyle = 'rgba(0,0,0,0.85)';
        ctx.strokeText(label, sx, sy - 26);
        ctx.fillStyle = '#fff';
        ctx.fillText(label, sx, sy - 26);
      }
    }
    // scale bar
    const metres = [0.1, 0.2, 0.5, 1, 2, 5].find((m) => m * this.scale > 50) || 5;
    const small = this.w < 400;
    const bx = small ? 8 : 14;
    const by = small ? this.h - 8 : 72;
    ctx.fillStyle = 'rgba(255,255,255,0.8)';
    ctx.fillRect(bx, by, metres * this.scale, 3);
    ctx.font = '11px system-ui, sans-serif';
    ctx.textAlign = 'left';
    ctx.fillText(metres >= 1 ? `${metres} m` : `${metres * 100} cm`, bx, by - 5);
  },
  arrow(x, y, angle, colour, size, long = false) {
    const ctx = this.ctx;
    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(angle);
    ctx.beginPath();
    ctx.arc(0, 0, size * 0.55, 0, Math.PI * 2);
    ctx.fillStyle = colour;
    ctx.fill();
    ctx.strokeStyle = '#000';
    ctx.lineWidth = 1.5;
    ctx.stroke();
    const tip = long ? size * 3 : size * 1.6;
    ctx.beginPath();
    ctx.moveTo(tip, 0);
    ctx.lineTo(size * 0.3, size * 0.6);
    ctx.lineTo(size * 0.3, -size * 0.6);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
    ctx.restore();
  },
};

/* map gestures: drag to pan, pinch to zoom, tap a place, tools place an arrow */
(function mapGestures() {
  const el = mapView.canvas;
  const pts = new Map();
  let pinch = null;
  let moved = false;
  let downAt = null;
  const local = (e) => {
    const r = el.getBoundingClientRect();
    return [e.clientX - r.left, e.clientY - r.top];
  };
  const isMain = () => state.mainView === 'map';

  el.addEventListener('pointerdown', (e) => {
    if (!isMain()) return;
    el.setPointerCapture(e.pointerId);
    const p = local(e);
    pts.set(e.pointerId, p);
    moved = false;
    downAt = p;
    if (mapView.tool && pts.size === 1) {
      const w = mapView.toWorld(p[0], p[1]);
      mapView.draft = { x: w.x, y: w.y, yaw: mapView.pose ? mapView.pose.yaw : 0 };
      mapView.dirty();
    }
    if (pts.size === 2) {
      const [a, b] = Array.from(pts.values());
      mapView.zoomTarget = null;
      pinch = { dist: Math.hypot(a[0] - b[0], a[1] - b[1]), scale: mapView.scale,
        angle: Math.atan2(b[1] - a[1], b[0] - a[0]), rot: mapView.userRot, rotating: false };
      // zooming while marking: back to the marked arrow (if any), not a half-dragged one
      mapView.draft = mapView.pending ? Object.assign({}, mapView.pending) : null;
    }
  });
  el.addEventListener('pointermove', (e) => {
    if (!pts.has(e.pointerId)) return;
    const prev = pts.get(e.pointerId);
    const p = local(e);
    pts.set(e.pointerId, p);
    if (downAt && Math.hypot(p[0] - downAt[0], p[1] - downAt[1]) > 8) moved = true;
    if (pts.size === 2 && pinch) {
      const [a, b] = Array.from(pts.values());
      const d = Math.hypot(a[0] - b[0], a[1] - b[1]);
      mapView.zoomAt((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, pinch.scale * d / pinch.dist);
      mapView.fitted = false;
      if (!mapView.headingUp) {
        // twist to rotate, once the fingers turned ~9 deg (a pinch alone does not)
        const ang = Math.atan2(b[1] - a[1], b[0] - a[0]);
        const da = Math.atan2(Math.sin(ang - pinch.angle), Math.cos(ang - pinch.angle));
        if (!pinch.rotating && Math.abs(da) > 0.15) Object.assign(pinch, { rotating: true, angle: ang });
        if (pinch.rotating) { mapRotating = true; mapView.setRotation(pinch.rot + da, true); }
      }
      mapView.dirty();
      return;
    }
    if (pts.size !== 1) return;
    if (mapView.tool && mapView.draft) {
      // Aim from the finger's place on the screen: the farther it is dragged, the finer
      // the angle (any pixel distance, whatever the zoom); a small wobble near the
      // point does not turn the arrow
      const d = mapView.draft;
      const [sx, sy] = mapView.toScreen(d.x, d.y);
      if (Math.hypot(p[0] - sx, p[1] - sy) > 24) {
        const w = mapView.toWorld(p[0], p[1]);
        d.yaw = Math.atan2(w.y - d.y, w.x - d.x);
        d.aimed = true;
        d.finger = p;
      } else {
        d.finger = null;
      }
      mapView.dirty();
      return;
    }
    if (moved) {
      const a = mapView.toWorld(prev[0], prev[1]);
      const b = mapView.toWorld(p[0], p[1]);
      if (!mapView.center) return;
      mapView.center = { x: mapView.center.x - (b.x - a.x), y: mapView.center.y - (b.y - a.y) };
      setFollow(false);
      mapView.fitted = false;
      mapView.dirty();
    }
  });
  const end = (e) => {
    if (!pts.has(e.pointerId)) return;
    const p = local(e);
    pts.delete(e.pointerId);
    if (pts.size < 2) {
      if (pinch) { mapRotating = false; scheduleViewSave(); }   // zoomed, maybe rotated
      pinch = null;
    }
    if (pts.size > 0) return;
    if (mapView.tool && mapView.draft) {
      finishTool(mapView.tool, mapView.draft);
      return;
    }
    if (!moved) tapMap(p);
    else scheduleViewSave();     // panned
  };
  el.addEventListener('pointerup', end);
  el.addEventListener('pointercancel', (e) => {
    pts.delete(e.pointerId); pinch = null; mapRotating = false;
    mapView.draft = mapView.pending ? Object.assign({}, mapView.pending) : null;
    mapView.dirty();
  });
  el.addEventListener('wheel', (e) => {
    // proportional to the wheel's travel (a trackpad sends many small steps, a mouse
    // wheel ~100 per notch: ~16 % a notch), eased about the cursor
    const px = e.deltaMode === 1 ? e.deltaY * 33 : e.deltaMode === 2 ? e.deltaY * 400 : e.deltaY;
    const [x, y] = local(e);
    mapView.smoothZoom(x, y, Math.exp(-Math.max(-300, Math.min(300, px)) * 0.0015));
    e.preventDefault();
  }, { passive: false });
})();

// The map's view (rotation, zoom, position, following the robot) is kept on the
// robot, shared by every device. The zoom is saved as the metres across the screen's
// shorter side, so a phone and a laptop show the same area
let mapRotating = false;     // a gesture of this page is going on: no updates from the robot
let pendingView = null;      // a view that came before the map had its size
let viewSaveTimer = 0;
function viewState() {
  const short = Math.min(mapView.w, mapView.h) || 1;
  const v = { rot: mapView.userRot, span: short / mapView.scale, follow: mapView.follow };
  if (!mapView.follow && mapView.center) { v.x = mapView.center.x; v.y = mapView.center.y; }
  return v;
}
function saveView() {
  clearTimeout(viewSaveTimer);
  store.set('mapRot', mapView.userRot);
  call('map_view', viewState(), true);
}
function saveMapRot() { saveView(); }
function scheduleViewSave() {
  clearTimeout(viewSaveTimer);
  viewSaveTimer = setTimeout(saveView, 700);
}
function onMapView(v) {
  if (mapRotating || !v) return;
  if (!mapView.w) { pendingView = v; return; }
  if (typeof v.rot === 'number') { mapView.setRotation(v.rot); store.set('mapRot', v.rot); }
  if (typeof v.span === 'number' && v.span > 0) {
    mapView.scale = Math.min(800, Math.max(4, Math.min(mapView.w, mapView.h) / v.span));
    mapView.fitted = false;
  }
  mapView.follow = v.follow !== false;
  $('[data-tool=follow]').classList.toggle('on', mapView.follow);
  if (!mapView.follow && typeof v.x === 'number' && typeof v.y === 'number') {
    mapView.center = { x: v.x, y: v.y };
  }
  mapView.dirty();
}

// Fine rotation box (the N button). The map turns as the slider moves; saved on the
// robot when let go, and a moment after the last 0.5 deg step
const RAD = Math.PI / 180;
let rotStepSave = 0;
function showRot(rad) {
  const box = $('#rotbox');
  if (!box) return;
  const deg = Math.round(rad / RAD * 2) / 2;
  if (!mapRotating) $('#rot-range').value = deg;
  $('#rot-val').textContent = `${deg.toFixed(1)}°`;
}
function toggleRotBox() {
  const box = $('#rotbox');
  box.classList.toggle('hidden');
  if (mapView.headingUp && !box.classList.contains('hidden')) {
    mapView.headingUp = false;
    $('[data-tool=rotate]').classList.remove('on');
  }
  showRot(mapView.userRot);
}
function stepRot(deg) {
  mapRotating = true;
  mapView.setRotation(mapView.userRot + deg * RAD);
  clearTimeout(rotStepSave);
  rotStepSave = setTimeout(() => { mapRotating = false; showRot(mapView.userRot); saveMapRot(); }, 500);
}
(function rotBox() {
  const range = $('#rot-range');
  range.addEventListener('input', () => {
    mapRotating = true;
    mapView.setRotation(Number(range.value) * RAD);
  });
  range.addEventListener('change', () => { mapRotating = false; saveMapRot(); });
  // hold a step button to keep turning
  const hold = (btn, deg) => {
    let t = 0;
    const stop = () => { clearInterval(t); t = 0; };
    btn.addEventListener('pointerdown', (e) => {
      e.preventDefault();
      stepRot(deg);
      stop();
      t = setInterval(() => stepRot(deg), 120);
    });
    ['pointerup', 'pointerleave', 'pointercancel'].forEach((ev) => btn.addEventListener(ev, stop));
  };
  hold($('#rot-minus'), -0.5);    // anticlockwise (a positive rotation turns the map clockwise)
  hold($('#rot-plus'), 0.5);
  $('#rot-zero').addEventListener('click', () => { mapView.setRotation(0); saveMapRot(); });
  $('#rot-close').addEventListener('click', () => $('#rotbox').classList.add('hidden'));
})();

function setFollow(on) {
  if (mapView.follow !== on) scheduleViewSave();
  mapView.follow = on;
  $('[data-tool=follow]').classList.toggle('on', on);
  mapView.dirty();
}

function tapMap(p) {
  if (!placesShown()) return;
  let best = null;
  let bestD = 26;
  for (const place of state.places) {
    const [sx, sy] = mapView.toScreen(place.x, place.y);
    const d = Math.hypot(sx - p[0], sy - p[1]);
    if (d < bestD) { best = place; bestD = d; }
  }
  if (best) openPlaceSheet(best);
  else closeSheet();
}

// Goals and poses take two steps: the arrow marked on the map stays (tap and drag
// again to move it), and Go / Set at the top middle sends it
function finishTool(tool, draft) {
  const args = { x: draft.x, y: draft.y, yaw: draft.yaw };
  if (tool === 'goal' || tool === 'pose') {
    draft.finger = null;
    mapView.pending = Object.assign({}, draft);
    showConfirm(tool);
    mapView.dirty();
    return;
  }
  mapView.setTool(null);
  if (tool === 'place') {
    mapView.draft = Object.assign({}, args);
    mapView.tool = 'place';
    mapView.dirty();
    openSheet('New place', `at ${args.x.toFixed(2)}, ${args.y.toFixed(2)}`, [], (box) => {
      const input = document.createElement('input');
      input.placeholder = 'Name, e.g. kitchen';
      box.before(input);
      setTimeout(() => input.focus(), 50);
      const save = button('Save', async () => {
        const name = input.value.trim();
        if (!name) { input.focus(); return; }
        closeSheet();
        await call('place_save', Object.assign({ name }, args));
      });
      save.classList.add('on');
      box.append(save, button('Cancel', closeSheet));
      input.addEventListener('keydown', (e) => { if (e.key === 'Enter') save.click(); });
    }, () => { mapView.draft = null; mapView.tool = null; mapView.dirty(); });
  }
}

function showConfirm(tool) {
  const box = $('#confirm');
  box.classList.toggle('hidden', !tool);
  box.classList.toggle('goal', tool === 'goal');
  box.classList.toggle('pose', tool === 'pose');
  $('#confirm-go').textContent = tool === 'pose' ? '📍 Set' : '🏁 Go';
  if (tool) $('#hint').classList.add('hidden');
}

function sendPending() {
  const tool = mapView.tool;
  const p = mapView.pending;
  if (!p || (tool !== 'goal' && tool !== 'pose')) return;
  const args = { x: p.x, y: p.y, yaw: p.yaw };
  mapView.setTool(null);
  if (tool === 'goal') {
    mapView.goal = args;
    state.mapGoal = args;
    call('goal', args);
  } else {
    call('initialpose', args);
  }
}

/* ---------------------------------------------------------------- sheet */

let sheetOnClose = null;
function button(label, fn) {
  const b = document.createElement('button');
  b.textContent = label;
  b.addEventListener('click', fn);
  return b;
}
function openSheet(title, sub, buttons, build, onClose) {
  closeSheet();
  $('#sheet-title').textContent = title;
  $('#sheet-sub').textContent = sub || '';
  const box = $('#sheet-buttons');
  box.replaceChildren(...buttons);
  $$('#sheet input, #sheet .sheet-extra').forEach((i) => i.remove());
  if (build) build(box);
  sheetOnClose = onClose || null;
  $('#sheet').classList.remove('hidden');
}
function closeSheet() {
  const sheet = $('#sheet');
  if (sheet.classList.contains('hidden')) return;
  sheet.classList.add('hidden');
  $$('#sheet input, #sheet .sheet-extra').forEach((i) => i.remove());
  const cb = sheetOnClose;
  sheetOnClose = null;
  if (cb) cb();
}
function openPlaceSheet(p) {
  const go = button('Go here', () => { closeSheet(); goToPlace(p.name); });
  go.classList.add('on');
  const del = button('Delete', () => {
    openSheet(`Delete ${p.name}?`, 'It is removed from this map\'s places.', [
      button('Delete', async () => { closeSheet(); await call('place_delete', { name: p.name }); }),
      button('Keep', closeSheet),
    ]);
  });
  del.classList.add('warn');
  const sub = [p.room, p.description, p.confirmed ? '' : 'robot\'s guess'].filter(Boolean).join(' · ');
  openSheet(p.name, sub, [go, del, button('Close', closeSheet)]);
}

/* ---------------------------------------------------------------- navigation */

function goToPlace(name) {
  const p = state.places.find((q) => q.name === name);
  if (p) mapView.goal = { x: p.x, y: p.y, yaw: p.yaw };
  mapView.dirty();
  call('place_go', { place: name });
}

/* Nav2's current goal, whoever sent it (the map, a place trip, the brain). A place
   trip has its own banner and result (onNav); this covers the rest. */
function onGoal(m) {
  const banner = $('#nav-banner');
  if (m.state === 'active') {
    state.goal = m;
    if (state.nav) return;
    let text = exploring() ? '🗺️ Auto map' : 'Going to the goal';
    if (m.remaining !== undefined) text += ` · ${m.remaining.toFixed(1)} m`;
    if (m.eta) text += ` · ${m.eta} s`;
    if (m.recoveries) text += ` · ${m.recoveries} recover${m.recoveries > 1 ? 'ies' : 'y'}`;
    $('#nav-text').textContent = text;
    banner.classList.remove('hidden');
    return;
  }
  const had = state.goal;
  state.goal = null;
  if (exploring()) {      // the next goal follows: the banner stays, no toasts per goal
    renderExplore();
    return;
  }
  if (state.nav || performance.now() - state.navEnded < 3000) return;
  banner.classList.add('hidden');
  mapView.goal = null;
  mapView.dirty();
  if (!had) return;
  // A moment later: the brain may be trying again, or say why it gave up (onTrip)
  const ended = performance.now();
  setTimeout(() => {
    if (state.tripAt > ended - 500) return;
    if (m.state === 'succeeded') toast('Goal reached');
    else if (m.state === 'aborted') toast('Could not reach the goal', true);
    else if (m.state === 'canceled') toast('Goal cancelled');
  }, 1500);
}

/* The brain trying a trip again (Nav2 gave up, or the position was lost on the way),
   or giving up on a map goal, with the reason in words. */
function onTrip(m) {
  state.tripAt = performance.now();
  toast(m.text, m.state === 'failed');
  if (m.state === 'retrying' && m.map_goal && state.mapGoal) {
    mapView.goal = state.mapGoal;       // the arrow stays while it tries again
    mapView.dirty();
  }
}

/* Relocalization (the brain finding itself from the lidar): its steps in a banner,
   the outcome as a toast. At rest it only looks (move false): no Stop needed. */
function onRelocalize(m) {
  const banner = $('#reloc-banner');
  if (m.state === 'active') {
    let text = '📍 ' + m.text;
    if (m.move && m.rounds > 1 && m.round > 1) text += ` · look ${m.round}/${m.rounds}`;
    $('#reloc-text').textContent = text;
    $('#reloc-stop').classList.toggle('hidden', !m.move);
    banner.classList.remove('hidden');
    return;
  }
  const shown = !banner.classList.contains('hidden');
  banner.classList.add('hidden');
  if (shown && m.move) toast('📍 ' + m.text, m.state !== 'done');
}

function onNav(m) {
  state.nav = m.active ? m : null;
  if (!m.active) state.navEnded = performance.now();
  const banner = $('#nav-banner');
  if (m.active) {
    let text = `Going to ${m.place}`;
    if (m.remaining !== undefined) text += ` · ${m.remaining.toFixed(1)} m`;
    $('#nav-text').textContent = text;
    banner.classList.remove('hidden');
  } else {
    banner.classList.add('hidden');
    mapView.goal = null;
    mapView.dirty();
    if (m.message) toast(m.message, !m.ok);
  }
}

/* ---------------------------------------------------------------- joysticks */

class Stick {
  constructor(zone, hz, onMove, onStart) {
    this.zone = zone;
    this.base = zone.querySelector('.stick');
    this.knob = zone.querySelector('.knob');
    this.hz = hz;
    this.onMove = onMove;
    this.onStart = onStart;
    this.id = null;
    this.value = [0, 0];
    this.timer = 0;
    this.lastTap = 0;
    zone.addEventListener('pointerdown', (e) => this.down(e));
    zone.addEventListener('pointermove', (e) => this.move(e));
    zone.addEventListener('pointerup', (e) => this.up(e));
    zone.addEventListener('pointercancel', (e) => this.up(e));
    zone.addEventListener('lostpointercapture', (e) => this.up(e));
  }
  radius() { return this.base.getBoundingClientRect().width / 2; }
  down(e) {
    if (this.id !== null || e.target.closest('button')) return;
    // Only a touch on the stick (its circle, a little margin) takes it; it stays put
    const br = this.base.getBoundingClientRect();
    const r = br.width / 2;
    const c = [br.left + r, br.top + r];
    if (Math.hypot(e.clientX - c[0], e.clientY - c[1]) > r + 12) return;
    e.preventDefault();
    this.id = e.pointerId;
    this.base.setPointerCapture(e.pointerId);   // the zone itself takes no touches
    this.base.classList.add('active');
    this.origin = c;
    const now = performance.now();
    this.doubleTap = now - this.lastTap < 300;
    this.lastTap = now;
    if (navigator.vibrate) navigator.vibrate(8);
    if (this.onStart) this.onStart(this.doubleTap);
    this.update(e);
    this.timer = setInterval(() => this.onMove(this.value[0], this.value[1]), 1000 / this.hz);
  }
  move(e) {
    if (e.pointerId !== this.id) return;
    this.update(e);
  }
  update(e) {
    const r = this.radius();
    let dx = e.clientX - this.origin[0];
    let dy = e.clientY - this.origin[1];
    const d = Math.hypot(dx, dy);
    if (d > r) { dx *= r / d; dy *= r / d; }
    this.knob.style.transform = `translate(${dx}px, ${dy}px)`;
    const shape = (v) => {
      const a = Math.abs(v);
      if (a < 0.08) return 0;
      const t = (a - 0.08) / 0.92;
      return Math.sign(v) * t * (0.4 + 0.6 * t);   // fine control near the centre
    };
    this.value = [shape(dx / r), shape(-dy / r)];
  }
  up(e) {
    if (e.pointerId !== this.id) return;
    this.release();
  }
  release() {
    if (this.id === null) return;
    this.id = null;
    clearInterval(this.timer);
    this.value = [0, 0];
    this.knob.style.transform = '';
    this.base.classList.remove('active');
    // a few zeros, in case one is lost
    this.onMove(0, 0);
    setTimeout(() => this.onMove(0, 0), 60);
    setTimeout(() => this.onMove(0, 0), 150);
  }
}

const driveStick = new Stick($('#zone-drive'), DRIVE_HZ, (x, y) => {
  if (state.strafe) send({ t: 'drive', x: y, y: -x, z: 0, top: state.top });
  else send({ t: 'drive', x: y, z: -x, top: state.top });
}, () => {
  // Taking the stick cancels what the robot is doing on its own (a trip, a turn)
  const s = state.status;
  if (state.nav || (s && s.activity && s.activity !== 'idle')) call('stop', {}, true);
});
const headStick = new Stick($('#zone-head'), HEAD_HZ, (x, y) => {
  send({ t: 'head', x, y });
}, (doubleTap) => {
  if (state.tracker && state.tracker.active) call('track_stop', {}, true);
  if (doubleTap) call('head_center', {}, true);
});
const sticks = [driveStick, headStick];

/* Keyboard driving: arrows or W A S D (Up+Right arcs right, like the stick's top
   right; with strafe on, Left/Right move sideways); hold Shift for half speed. Sent at DRIVE_HZ while a key is down, zeros
   on release, so the watchdog stops the robot if the page goes away. */
(function keyboardDrive() {
  const KEYS = { ArrowUp: 'f', w: 'f', W: 'f', ArrowDown: 'b', s: 'b', S: 'b',
    ArrowLeft: 'l', a: 'l', A: 'l', ArrowRight: 'r', d: 'r', D: 'r' };
  const down = new Set();
  let timer = null;
  let slow = false;
  const typing = (e) => e.target && /^(INPUT|TEXTAREA|SELECT)$/.test(e.target.tagName);
  const command = () => {
    const fwd = (down.has('f') ? 1 : 0) - (down.has('b') ? 1 : 0);
    const turn = (down.has('l') ? 1 : 0) - (down.has('r') ? 1 : 0);
    // the stick's values at full deflection: straight 1, in place 0.7, diagonal 0.55 each
    let x = fwd;
    let z = turn * 0.7;
    if (fwd && turn) { x = fwd * 0.55; z = turn * 0.55; }
    const k = slow ? 0.5 : 1;
    if (state.strafe) return [fwd * k, 0, turn * k];
    return [x * k, z * k, 0];
  };
  const tick = () => {
    const [x, z, y] = command();
    send({ t: 'drive', x, y, z, top: state.top });
  };
  const stop = () => {
    if (!timer) return;
    clearInterval(timer);
    timer = null;
    down.clear();
    send({ t: 'drive', x: 0, z: 0, speed: 0 });
    setTimeout(() => send({ t: 'drive', x: 0, z: 0, speed: 0 }), 60);
    setTimeout(() => send({ t: 'drive', x: 0, z: 0, speed: 0 }), 150);
  };
  document.addEventListener('keydown', (e) => {
    slow = e.shiftKey;
    const k = KEYS[e.key];
    if (!k || typing(e) || e.ctrlKey || e.metaKey || e.altKey) return;
    e.preventDefault();
    if (!timer) {
      // taking control cancels what the robot is doing on its own, as the stick does
      const st = state.status;
      if (state.nav || (st && st.activity && st.activity !== 'idle')) call('stop', {}, true);
      timer = setInterval(tick, 1000 / DRIVE_HZ);
    }
    down.add(k);
    tick();
  });
  document.addEventListener('keyup', (e) => {
    slow = e.shiftKey;
    const k = KEYS[e.key];
    if (!k) return;
    down.delete(k);
    if (!down.size) stop();
  });
  window.addEventListener('blur', stop);
  document.addEventListener('visibilitychange', () => { if (document.hidden) stop(); });
})();

/* ---------------------------------------------------------------- status */

// Fix each chip at the width of the longest text it can show, measured in this
// browser's font (emoji and fonts differ between devices), so values never move them
// A phone (narrow screen): shorter chip texts, the top bar is tight
const compactQuery = window.matchMedia('(max-width: 950px)');
const compact = () => compactQuery.matches;
const CHIP_LONGEST = {
  '#chip-battery': ['🔋 100%', '🔋 --'],
  '#chip-loc': ['📍 rough', '📍 sure', '📍 ?'],
  '#chip-power': ['💤 Asleep', 'Sleeping…', '● Active', '○ Idle', 'Waking…'],
  '#chip-pi': ['Pi 100% 85°'],
};
const CHIP_LONGEST_COMPACT = {
  '#chip-battery': ['🔋 100%', '🔋 --'],
  '#chip-loc': ['📍 rough', '📍 sure', '📍 ?'],
  '#chip-power': ['💤', '…', '●', '○'],
  '#chip-pi': ['Pi 100% 85°'],
};
function fitChips() {
  for (const [id, texts] of Object.entries(compact() ? CHIP_LONGEST_COMPACT : CHIP_LONGEST)) {
    const el = $(id);
    if (!el) continue;
    const keep = el.textContent;
    el.style.minWidth = '';
    let w = 0;
    for (const t of texts) {
      el.textContent = t;
      w = Math.max(w, el.getBoundingClientRect().width);
    }
    el.textContent = keep;
    if (w > 0) el.style.minWidth = `${Math.ceil(w)}px`;
  }
}

function chip(id, text, cls) {
  const el = $(id);
  el.textContent = text;
  el.classList.remove('ok', 'warn', 'bad');
  if (cls) el.classList.add(cls);
}

function setCameraOn(on, persist = true) {
  state.cameraOn = on;
  if (persist) store.set('cameraOn', on);
  $('#camera-on').checked = on;
  sendWant();
  if (!on) {
    msePlayer.stop();
    const c = camera.el;
    c.getContext('2d').clearRect(0, 0, c.width, c.height);
    camera.lastFrame = 0;
  }
  camera.updateNote();
}

// The power level: active (sensors on), idle (sensors off), asleep (power_manager)
function powerSymbol(f) {
  if (f.power === undefined) return '--';
  if (f.power === 'asleep') return '💤';
  if (f.power === 'sleeping' || f.power === 'waking') return '…';
  return f.sensors ? '●' : '○';
}
function powerText(f) {
  if (f.power === undefined) return ['--', ''];
  if (f.power === 'asleep') return ['💤 Asleep', 'bad'];
  if (f.power === 'sleeping') return ['Sleeping…', 'warn'];
  if (f.power === 'waking') return ['Waking…', 'warn'];
  return f.sensors ? ['● Active', 'ok'] : ['○ Idle', 'warn'];
}

// The people whose faces the robot knows (saved on purpose with Remember me)
let peopleShown = null;
function renderPeople(names) {
  const key = names.join('\n');
  if (key === peopleShown) return;
  peopleShown = key;
  const ul = $('#people');
  ul.innerHTML = '';
  if (!names.length) {
    const li = document.createElement('li');
    li.className = 'muted';
    li.textContent = 'Nobody yet';
    ul.append(li);
  }
  for (const n of names) {
    const li = document.createElement('li');
    const name = document.createElement('div');
    name.className = 'name';
    name.textContent = n;
    const del = button('Forget', () => {
      if (confirm(`Forget ${n}'s face and name?`)) call('forget_face', { name: n });
    });
    li.append(name, del);
    ul.append(li);
  }
}

function renderStatus() {
  const s = state.status;
  const f = state.flags;
  talk.render();
  const [ptext, pcls] = powerText(f);
  chip('#chip-power', compact() ? powerSymbol(f) : ptext, pcls);
  $('#chip-power').title = `Power: ${ptext}`;
  // The camera view the sleep button turned off comes back once the robot is awake
  if (state.cameraOffForSleep && f.power === 'awake' && state.sawSleep) {
    state.cameraOffForSleep = false;
    state.sawSleep = false;
    setCameraOn(true, false);
  }
  if (f.power && f.power !== 'awake') state.sawSleep = true;
  if (s) {
    const v = s.battery;
    if (v > 0) {
      const pct = Math.round(100 * Math.min(1, Math.max(0, (v - BATTERY.empty) / (BATTERY.full - BATTERY.empty))));
      chip('#chip-battery', `🔋 ${pct}%`, pct > 40 ? 'ok' : pct > 15 ? 'warn' : 'bad');
      $('#chip-battery').title = `Battery ${pct}% (${v.toFixed(1)} V)`;
    } else chip('#chip-battery', '🔋 --', 'bad');
    const loc = { sure: 'ok', roughly: 'warn' }[s.certainty] || 'bad';
    if (state.maps && state.maps.mapping) chip('#chip-loc', '📍 SLAM', 'ok');
    else chip('#chip-loc', `📍 ${{ sure: 'sure', roughly: 'rough' }[s.certainty] || '?'}`, loc);
    $('#chip-loc').title = state.maps && state.maps.mapping ? 'Mapping: SLAM has the map and the position'
      : 'Localization';
    chip('#chip-nav', 'Nav', s.nav2 ? 'ok' : f.power && f.power !== 'awake' ? 'warn' : 'bad');
    const espOk = s.battery_age >= 0 && s.battery_age < 3;
    chip('#chip-esp', 'ESP', espOk ? 'ok' : 'bad');
    $$('#persona button').forEach((b) => b.classList.toggle('on', b.dataset.persona === s.persona));
    renderPeople(s.people || []);
    const q = $('#btn-quiet');
    q.textContent = s.quiet ? '🤫' : '🗣️';
    q.classList.toggle('on', !!s.quiet);
    q.title = s.quiet ? 'Quiet: speaks only when someone talks to it. Tap to let it talk'
      : 'Talks on its own. Tap for quiet: speaks only when someone talks to it';
  }
  if (f.temperature !== undefined || f.cpu !== undefined) {
    // one chip for the Pi: CPU load and temperature, coloured by the worse of the two
    const rank = { ok: 0, warn: 1, bad: 2 };
    const c = f.cpu !== undefined ? (f.cpu < 70 ? 'ok' : f.cpu < 90 ? 'warn' : 'bad') : 'ok';
    const t = f.temperature !== undefined ? (f.temperature < 70 ? 'ok' : f.temperature < 80 ? 'warn' : 'bad') : 'ok';
    const text = [f.cpu !== undefined ? `${f.cpu}%` : '', f.temperature !== undefined ? `${Math.round(f.temperature)}°` : '']
      .filter(Boolean).join(' ');
    chip('#chip-pi', `Pi ${text}`, rank[c] >= rank[t] ? c : t);
  }
  $('#chip-lifted').classList.toggle('hidden', !f.lifted);
  renderStatusTab();
}

function renderStatusTab() {
  if (!$('#tab-status').classList.contains('on') || !$('#drawer').classList.contains('open')) return;
  const s = state.status || {};
  const f = state.flags;
  const t = state.tracker || {};
  const deg = (r) => (r * 180 / Math.PI).toFixed(0) + '°';
  const age = (a) => (a < 0 ? 'none yet' : `${a.toFixed(1)} s ago`);
  const rows = [
    ['Activity', s.activity],
    ['Delay to the robot', state.rtt !== undefined ? `${state.rtt} ms (there and back)` : ''],
    ['Power', f.power === undefined ? '' : `${powerText(f)[0]} (${f.power}${f.sensors ? ', sensors on' : ', sensors off'})`],
    ['Mode', s.mode],
    ['Map', s.map],
    ['Localization', `${s.certainty || '?'}${s.position_std >= 0 ? ` (±${(s.position_std * 100).toFixed(0)} cm, ±${deg(s.yaw_std)})` : ''}`],
    ['Pose', s.x !== undefined ? `${s.x.toFixed(2)}, ${s.y.toFixed(2)}, ${deg(s.yaw)}` : ''],
    ['Battery', s.battery ? `${s.battery.toFixed(2)} V (${age(s.battery_age)})` : 'no reading'],
    ['Lidar', s.scan_age !== undefined ? age(s.scan_age) + ' (off at rest)' : ''],
    ['Wheel odometry', s.odom_age !== undefined ? age(s.odom_age) : ''],
    ['Nav2', s.nav2 ? 'ready' : 'down'],
    ['Speech', s.speech ? 'ready' : 'down'],
    ['Faces', s.faces ? 'ready' : 'down'],
    ['Places', s.places],
    ['Head', f.head_moving ? 'moving' : 'still'],
    ['Tracker', t.active ? `${t.target}${t.seen ? ' (seen)' : t.lost ? ' (lost)' : ''}` : 'off'],
    ['Lifted', f.lifted ? 'yes' : 'no'],
    ['Pi CPU load', f.cpu !== undefined ? `${f.cpu} % (all 4 cores)` : ''],
    ['Pi temperature', f.temperature !== undefined ? `${f.temperature} °C` : ''],
    ['ESP firmware', f.firmware],
    ['Last event', s.last_event],
    ['Last command', s.last_command],
    ['Brain uptime', s.uptime !== undefined ? `${Math.floor(s.uptime / 60)} min` : ''],
  ];
  if (s.agent) {
    for (const [k, v] of Object.entries(s.agent)) rows.push([`Agent ${k.replace(/_/g, ' ')}`, String(v)]);
  }
  const dl = $('#status');
  dl.replaceChildren();
  for (const [k, v] of rows) {
    if (v === undefined || v === '') continue;
    const dt = document.createElement('dt');
    dt.textContent = k;
    const dd = document.createElement('dd');
    dd.textContent = v;
    dl.append(dt, dd);
  }
}

/* ---------------------------------------------------------------- system tab */

const level = (v, warn, bad) => (v < warn ? 'ok' : v < bad ? 'warn' : 'bad');

function fillKv(dl, rows) {
  dl.replaceChildren();
  for (const [k, v, cls] of rows) {
    if (v === undefined || v === null || v === '') continue;
    const dt = document.createElement('dt');
    dt.textContent = k;
    const dd = document.createElement('dd');
    dd.textContent = v;
    if (cls) dd.className = cls;
    dl.append(dt, dd);
  }
}

function duration(s) {
  const d = Math.floor(s / 86400);
  const h = Math.floor((s % 86400) / 3600);
  const m = Math.floor((s % 3600) / 60);
  return d ? `${d} d ${h} h` : h ? `${h} h ${m} min` : `${m} min`;
}

// The Wi-Fi section of the System tab: the host's NetworkManager (rainbow_web/wifi.py)
const wifi = {
  status: null,
  nets: [],
  scanned: false,     // the list holds a scan (else only the saved networks)
  async refresh() {
    const res = await call('wifi_status', {}, true);
    if (res.ok) { this.status = res.data; this.render(); }
  },
  async scan() {
    $('#wifi-scan').disabled = true;
    $('#wifi-scan').textContent = 'Looking…';
    const res = await call('wifi_scan', {}, true);
    $('#wifi-scan').disabled = false;
    $('#wifi-scan').textContent = 'Find networks';
    if (res.ok) {
      this.nets = res.data || [];
      this.scanned = true;
      if (!this.nets.length) toast('No networks found');
    }
    this.render();
  },
  render() {
    const st = this.status;
    let text = 'Asking the robot…';
    if (st) {
      if (st.mode === 'hotspot') text = `On its own network "${st.hotspot}" (${st.address})`;
      else if (st.mode === 'client') text = `On "${st.ssid}" (${st.address})`;
      else text = 'Not on any network';
      if (!st.hotspot) text += ' · no own network set up on the Pi (see the README)';
      if (st.busy || st.last) text += ` · ${st.last}`;
    }
    $('#wifi-state').textContent = text;
    const list = $('#wifi-list');
    list.replaceChildren();
    const saved = new Set(st ? st.saved : []);
    const current = st && st.mode === 'client' ? st.ssid : '';
    const shown = new Set();
    const row = (net) => {
      net = { ...net, current: net.current || net.ssid === current };
      const li = document.createElement('li');
      const name = document.createElement('span');
      name.className = 'name';
      name.textContent = `${net.secure ? '🔒 ' : ''}${net.ssid}`;
      const small = document.createElement('small');
      small.textContent = [net.current ? 'connected' : '', saved.has(net.ssid) ? 'saved' : '',
        net.signal !== undefined ? `signal ${net.signal}%` : this.scanned && !net.current ? 'not in range' : '',
      ].filter(Boolean).join(' · ');
      name.appendChild(small);
      li.appendChild(name);
      if (!net.current) {
        const join = document.createElement('button');
        join.textContent = 'Join';
        join.addEventListener('click', () => this.form(net.ssid, net.secure && !saved.has(net.ssid), false));
        li.appendChild(join);
      }
      if (saved.has(net.ssid)) {
        const forget = document.createElement('button');
        forget.className = 'warn';
        forget.textContent = 'Forget';
        forget.addEventListener('click', async () => {
          const warn = net.current
            ? `The robot is on "${net.ssid}" now: forgetting it disconnects the robot and this page loses it. It joins another saved network, else opens its own. Forget it?`
            : `Forget the Wi-Fi "${net.ssid}" and its password?`;
          if (!confirm(warn)) return;
          await call('wifi_forget', { ssid: net.ssid });
          this.refresh();
        });
        li.appendChild(forget);
      }
      list.appendChild(li);
    };
    if (current && !this.nets.some((n) => n.ssid === current)) { shown.add(current); row({ ssid: current, secure: true }); }
    for (const net of this.nets) { if (!shown.has(net.ssid)) { shown.add(net.ssid); row(net); } }
    for (const ssid of saved) if (!shown.has(ssid)) row({ ssid, secure: true });
  },
  form(ssid, needPass, other) {
    $('#wifi-form').hidden = false;
    $('#wifi-ssid').value = ssid;
    $('#wifi-ssid').readOnly = !other;
    $('#wifi-hidden').checked = false;
    $('#wifi-hidden').parentElement.hidden = !other;
    $('#wifi-pass').value = '';
    $('#wifi-pass').type = 'password';
    $('#wifi-pass').placeholder = needPass ? 'Password' : 'Password (empty: open or saved one)';
    (other ? $('#wifi-ssid') : $('#wifi-pass')).focus();
  },
  async join() {
    const ssid = $('#wifi-ssid').value.trim();
    const password = $('#wifi-pass').value;
    if (!ssid) { toast('Type the network name', true); return; }
    if (password && (password.length < 8 || password.length > 63)) {
      toast('A Wi-Fi password has 8-63 characters', true);
      return;
    }
    const where = this.status && this.status.mode === 'hotspot' ? 'its own network' : `"${this.status ? this.status.ssid : ''}"`;
    if (!confirm(`Move the robot to "${ssid}"? This page loses the robot; if it cannot join, it goes back to ${where}.`)) return;
    const res = await call('wifi_connect', { ssid, password, hidden: $('#wifi-hidden').checked });
    if (res.ok) { $('#wifi-form').hidden = true; $('#wifi-pass').value = ''; }
  },
  setup() {
    $('#wifi-scan').addEventListener('click', () => this.scan());
    $('#wifi-other').addEventListener('click', () => this.form('', true, true));
    $('#wifi-cancel').addEventListener('click', () => { $('#wifi-form').hidden = true; $('#wifi-pass').value = ''; });
    $('#wifi-join').addEventListener('click', () => this.join());
    $('#wifi-show').addEventListener('click', () => {
      const p = $('#wifi-pass');
      p.type = p.type === 'password' ? 'text' : 'password';
    });
    this.render();
  },
};

function renderSystemTab() {
  if (!tabOpen('system')) return;
  const y = state.system;
  const f = state.flags;
  const s = state.status || {};
  if (!y) {
    fillKv($('#sys-pi'), [['', 'Waiting for the robot…']]);
    return;
  }
  const cores = $('#sys-cores');
  cores.replaceChildren();
  (y.cores || []).forEach((c, i) => {
    const el = document.createElement('div');
    el.className = `core ${level(c ?? 0, 70, 90)}`;
    const bar = document.createElement('i');
    bar.style.width = `${c ?? 0}%`;
    const label = document.createElement('span');
    label.textContent = `core ${i} · ${c ?? '--'}%`;
    el.append(bar, label);
    cores.append(el);
  });
  const thrNow = y.throttled_now;
  const thrPast = y.throttled_since_boot;
  const list = (a) => (a ? (a.length ? a.join(', ') : 'none') : '');
  fillKv($('#sys-pi'), [
    ['CPU', y.cpu !== null ? `${y.cpu}% · load ${(y.load || []).join(' ')}` : '', level(y.cpu ?? 0, 70, 90)],
    ['Clock', y.mhz ? `${y.mhz} MHz` : ''],
    ['Temperature', f.temperature !== undefined ? `${f.temperature} °C` : '', level(f.temperature ?? 0, 70, 80)],
    ['Throttling now', list(thrNow), thrNow && thrNow.length ? 'bad' : 'ok'],
    ['Since boot', list(thrPast), thrPast && thrPast.length ? 'warn' : ''],
    ['Memory', y.mem ? `${(y.mem[0] / 1024).toFixed(1)} of ${(y.mem[1] / 1024).toFixed(1)} GB` : '',
      y.mem ? level(y.mem[0] / y.mem[1] * 100, 75, 90) : ''],
    ['Disk', y.disk ? `${y.disk[0]} of ${y.disk[1]} GB` : '', y.disk ? level(y.disk[0] / y.disk[1] * 100, 80, 95) : ''],
    ['Up', y.uptime ? duration(y.uptime) : ''],
  ]);
  const b = y.bno055 || {};
  const cal = b.calibration;
  fillKv($('#sys-robot'), [
    ['Inside the robot', b.temperature !== undefined
      ? `${b.temperature} °C (BNO055, near the Pi: the room is cooler)` : 'no reading'],
    ['BNO055 calibration', cal ? `system ${cal.sys}, gyro ${cal.gyro}, accel ${cal.accel}, mag ${cal.mag} (of 3)` : '',
      cal && cal.gyro === 3 && cal.accel === 3 ? 'ok' : 'warn'],
    ['Battery', s.battery ? `${s.battery.toFixed(2)} V` : 'no reading', s.battery ? level(-s.battery, -7.4, -7.0) : 'bad'],
    ['ESP firmware', f.firmware || ''],
  ]);
  drawBattery(y.battery_log || []);
  const hailo = y.hailo;
  fillKv($('#sys-hailo'), hailo ? [
    ['NPU load', hailo.load !== null ? `${hailo.load}%` : '', level(hailo.load ?? 0, 80, 95)],
    ...hailo.models.map(([name, load, fps]) => [name, fps ? `${load}% · ${fps} fps` : 'idle']),
  ] : [['', 'No monitor data (face recognition stopped, or started without HAILO_MONITOR=1)']]);
  const w = y.wifi;
  fillKv($('#sys-net'), [
    ['Wi-Fi signal', w ? `${w[1]} dBm (quality ${Math.round(w[0] / 70 * 100)}%)` : '', w ? level(-w[1], 67, 75) : ''],
    ['Delay to the robot', state.rtt !== undefined ? `${state.rtt} ms` : '',
      state.rtt !== undefined ? level(state.rtt, 150, 400) : ''],
  ]);
  const table = $('#sys-programs');
  table.replaceChildren();
  for (const [container, name, st, pct] of y.programs || []) {
    const tr = document.createElement('tr');
    const node = name.includes('/');  // a process of the program above (its CPU is in that one's too)
    if (node) tr.className = 'node';
    const label = node ? `↳ ${name.slice(name.indexOf('/') + 1)}`
      : container !== 'robot' ? `${name} (Hailo)` : name.replace(/^rainbow_/, '');
    for (const [text, cls] of [[label, ''], [st.toLowerCase(), st], [pct !== null ? `${pct}%` : '', '']]) {
      const td = document.createElement('td');
      td.textContent = text;
      if (cls) td.className = cls;
      tr.append(td);
    }
    table.append(tr);
  }
}

function drawBattery(log) {
  const c = $('#sys-battery');
  const g = c.getContext('2d');
  g.clearRect(0, 0, c.width, c.height);
  c.classList.toggle('hidden', log.length < 2);
  if (log.length < 2) return;
  const volts = log.map((p) => p[1]);
  const lo = Math.min(BATTERY.empty, ...volts);
  const hi = Math.max(BATTERY.full, ...volts);
  const t0 = Math.min(-60, log[0][0]);
  const px = (t) => (t - t0) / -t0 * (c.width - 8) + 4;
  const py = (v) => c.height - 6 - (v - lo) / (hi - lo) * (c.height - 30);
  g.strokeStyle = '#3ddc84';
  g.lineWidth = 3;
  g.beginPath();
  log.forEach(([t, v], i) => (i ? g.lineTo(px(t), py(v)) : g.moveTo(px(t), py(v))));
  g.stroke();
  g.fillStyle = '#9aa0aa';
  g.font = '22px system-ui';
  g.fillText(`battery, last ${Math.round(-t0 / 60)} min: ${volts[0]} → ${volts[volts.length - 1]} V`, 6, 22);
}

/* ---------------------------------------------------------------- map tab: places */

function renderPlaces() {
  $('#places-map').textContent = state.placesMap ? `on ${state.placesMap}` : '';
  const ul = $('#places');
  ul.replaceChildren();
  $('#save-here').classList.toggle('hidden', newMapping());
  if (newMapping()) {
    const li = document.createElement('li');
    li.className = 'muted';
    li.textContent = 'Making a new map: places belong to a saved map. Save it, then add places on it.';
    ul.append(li);
    return;
  }
  if (!state.places.length) {
    const li = document.createElement('li');
    li.className = 'muted';
    li.textContent = 'No places on this map yet.';
    ul.append(li);
    return;
  }
  for (const p of state.places) {
    const li = document.createElement('li');
    const name = document.createElement('div');
    name.className = 'name';
    name.textContent = p.name;
    const sub = [p.room, p.description, p.confirmed ? '' : 'robot\'s guess'].filter(Boolean).join(' · ');
    if (sub) {
      const small = document.createElement('small');
      small.textContent = sub;
      name.append(small);
    }
    const go = button('Go', () => { closeDrawer(); goToPlace(p.name); });
    go.classList.add('on');
    const del = button('✕', () => {
      if (confirm(`Delete the place "${p.name}"?`)) call('place_delete', { name: p.name });
    });
    li.append(name, go, del);
    ul.append(li);
  }
}

/* ---------------------------------------------------------------- map tab: mapping and maps */

// The mapper (rainbow_brain mapper_node): SLAM on demand, the saved maps, auto map
// the saved-map pictures' look (web_node.map_thumb_png): a change gives every picture a
// new address, so phones do not keep the old ones (2026-12-10: home_live stayed white)
const THUMB_STYLE = 2;
const newMapping = () => !!(state.maps && state.maps.mapping && state.maps.kind === 'new');
const exploring = () => !!(state.maps && state.maps.explore && state.maps.explore.state === 'running');
// a new map has a frame of its own: the saved map's places do not belong on it
const placesShown = () => state.layers.places && !newMapping();

function mapCmd(command, name = '', newName = '') {
  return call('map', { command, name, new_name: newName });
}

function onMaps(m) {
  const was = state.maps;
  state.maps = m;
  const n = m.notice || {};
  if (state.noticeSeen === null) state.noticeSeen = n.id;    // not replayed on page load
  else if (n.id !== state.noticeSeen) {
    state.noticeSeen = n.id;
    if (n.text) toast(n.text, n.bad);
  }
  if (!was || was.mapping !== m.mapping || was.kind !== m.kind || was.active !== m.active) {
    renderPlaces();
    mapView.dirty();
  }
  renderMaps();
  renderExplore();
  renderStatus();
}

function minutes(since) {
  const s = Math.max(0, Date.now() / 1000 - since);
  return s < 60 ? 'just now' : `${Math.floor(s / 60)} min`;
}

function renderMaps() {
  const m = state.maps;
  if (!m) return;
  const busy = !!m.busy;
  $('#mapping-idle').classList.toggle('hidden', m.mapping);
  $('#mapping-on').classList.toggle('hidden', !m.mapping);
  $('#mapping-busy').classList.toggle('hidden', !busy);
  $('#mapping-busy').textContent = busy ? `⏳ ${m.busy}…` : '';
  const active = (m.maps || []).find((x) => x.active);
  const cont = $('#map-continue');
  cont.textContent = active ? `Continue ${active.name}` : 'Continue this map';
  cont.disabled = busy || !active || !active.can_continue || !m.sure;
  cont.title = !active ? 'No map in use' : !active.can_continue
    ? `${active.name} has no pose graph (only maps made with SLAM here can be continued)`
    : !m.sure ? 'I must be sure where I am on it first' : `SLAM goes on from ${active.name}`;
  $('#map-new').disabled = busy;
  if (m.mapping) {
    $('#mapping-what').textContent = (m.kind === 'continue' ? `Continuing ${m.base}` : 'Making a new map')
      + ` · ${minutes(m.started)}`;
    const input = $('#map-name');
    const session = `${m.kind}:${m.base}:${m.started}`;
    if (state.mapNameFor !== session) {     // a new session: its default name, once
      state.mapNameFor = session;
      input.value = m.kind === 'continue' ? m.base : '';
    }
    renderSaveButton();
    $('#map-save-btn').disabled = busy;
    $('#map-discard').disabled = busy;
    const ex = m.explore || {};
    const on = ex.state === 'running';
    const eb = $('#explore-btn');
    eb.textContent = on ? 'Stop auto map' : 'Auto map';
    eb.classList.toggle('warn', on);
    eb.disabled = busy || (!on && !m.nav2);
    eb.title = !m.nav2 ? 'Navigation is not running' : '';
    let text = ex.state && ex.state !== 'off' ? ex.text : '';
    if (ex.goals) text += ` · ${ex.goals} reached`;
    $('#explore-text').textContent = text;
  }
  const key = JSON.stringify([m.maps, busy, m.mapping]);
  if (key === state.mapsKey) return;
  state.mapsKey = key;
  const ul = $('#maps');
  ul.replaceChildren();
  for (const x of m.maps || []) {
    const li = document.createElement('li');
    const img = document.createElement('img');
    img.className = 'thumb';
    img.alt = '';
    img.loading = 'lazy';
    img.src = `mapthumb/${encodeURIComponent(x.name)}.png?v=${encodeURIComponent(x.saved || '')}&s=${THUMB_STYLE}`;
    img.addEventListener('click', () => openMapSheet(x));
    const name = document.createElement('div');
    name.className = 'name';
    // while mapping nothing localizes on a saved map: the active one is where Discard
    // goes back to (or the one being continued)
    let tag = x.active ? ' · in use' : '';
    if (m.mapping) tag = x.name === m.base ? ' · mapping it now' : x.active ? ' · back to it on Discard' : '';
    name.textContent = x.name + tag;
    const small = document.createElement('small');
    small.textContent = [x.width_m ? `${x.width_m} × ${x.height_m} m` : '', x.saved,
      `${x.places} place${x.places === 1 ? '' : 's'}`, x.can_continue ? '' : 'no pose graph',
      x.broken ? 'unreadable' : ''].filter(Boolean).join(' · ');
    name.append(small);
    name.addEventListener('click', () => openMapSheet(x));
    li.append(img, name);
    if (!x.active) {
      const use = button('Use', () => useMap(x));
      use.disabled = busy || m.mapping;
      li.append(use);
    }
    const more = button('⋯', () => openMapSheet(x));
    more.disabled = busy || m.mapping;
    li.append(more);
    ul.append(li);
  }
  if (!(m.maps || []).length) {
    const li = document.createElement('li');
    li.className = 'muted';
    li.textContent = 'No saved maps.';
    ul.append(li);
  }
}

function renderSaveButton() {
  const m = state.maps;
  const name = $('#map-name').value.trim().toLowerCase().replace(/\s+/g, '_');
  $('#map-save-btn').textContent = m && m.kind === 'continue' && name === m.base ? 'Update' : 'Save';
}

/* While auto map runs, the goal banner says so (Cancel stops it: it cancels every goal) */
function renderExplore() {
  const banner = $('#nav-banner');
  if (exploring()) {
    if (!state.goal && !state.nav) {
      $('#nav-text').textContent = '🗺️ ' + state.maps.explore.text;
      banner.classList.remove('hidden');
    }
  } else if (!state.goal && !state.nav && $('#nav-text').textContent.startsWith('🗺️')) {
    banner.classList.add('hidden');
  }
}

function useMap(x) {
  openSheet(`Use ${x.name}?`, 'Localization and the brain restart on it; I then work out where I am on it (turning if needed).', [
    button('Use', () => { closeSheet(); mapCmd('use', x.name); }),
    button('Cancel', closeSheet),
  ]);
  $('#sheet-buttons').firstChild.classList.add('on');
}

function openMapSheet(x) {
  const m = state.maps || {};
  const idle = !m.mapping && !m.busy;
  const sub = [x.width_m ? `${x.width_m} × ${x.height_m} m` : '', `saved ${x.saved || '?'}`,
    `${x.places} places`, x.backup ? 'previous version kept' : ''].filter(Boolean).join(' · ');
  openSheet(x.name + (x.active && !m.mapping ? ' (in use)' : ''), sub, [], (box) => {
    const img = document.createElement('img');
    img.className = 'thumb-big sheet-extra';
    img.src = `mapthumb/${encodeURIComponent(x.name)}.png?v=${encodeURIComponent(x.saved || '')}&s=${THUMB_STYLE}`;
    box.before(img);
    if (idle && !x.active) {
      const use = button('Use', () => { closeSheet(); useMap(x); });
      use.classList.add('on');
      box.append(use);
    }
    if (idle) {
      box.append(button('Rename', () => renameMap(x)));
      if (!x.active) {
        const del = button('Delete', () => {
          openSheet(`Delete ${x.name}?`, `The map, its ${x.places} places and its photos are deleted for good.`, [
            button('Delete', () => { closeSheet(); mapCmd('delete', x.name); }),
            button('Keep', closeSheet),
          ]);
          $('#sheet-buttons').firstChild.classList.add('warn');
        });
        del.classList.add('warn');
        box.append(del);
      }
    }
    box.append(button('Close', closeSheet));
  });
}

function renameMap(x) {
  openSheet(`Rename ${x.name}`, 'Its places and photos go with it.', [], (box) => {
    const input = document.createElement('input');
    input.value = x.name;
    input.autocapitalize = 'none';
    box.before(input);
    setTimeout(() => input.focus(), 50);
    const ok = button('Rename', () => {
      const name = input.value.trim();
      if (!name || name === x.name) { input.focus(); return; }
      closeSheet();
      mapCmd('rename', x.name, name);
    });
    ok.classList.add('on');
    box.append(ok, button('Cancel', closeSheet));
    input.addEventListener('keydown', (e) => { if (e.key === 'Enter') ok.click(); });
  });
}

function setupMapTab() {
  $('#map-new').addEventListener('click', () => {
    openSheet('Start a new map?', 'Localization stops while mapping (the places return when you save or discard). Drive around, or press Auto map, then save it with a name.', [
      button('Start', () => { closeSheet(); mapCmd('start'); }),
      button('Cancel', closeSheet),
    ]);
    $('#sheet-buttons').firstChild.classList.add('on');
  });
  $('#map-continue').addEventListener('click', () => {
    const active = ((state.maps || {}).maps || []).find((x) => x.active);
    if (active) mapCmd('start', active.name);
  });
  $('#map-name').addEventListener('input', renderSaveButton);
  $('#map-save').addEventListener('submit', (e) => {
    e.preventDefault();
    const name = $('#map-name').value.trim();
    if (name) mapCmd('save', name);
  });
  $('#map-discard').addEventListener('click', () => {
    openSheet('Discard this map?', 'Mapping stops without saving; back to localization on the map in use.', [
      button('Discard', () => { closeSheet(); mapCmd('discard'); }),
      button('Keep mapping', closeSheet),
    ]);
    $('#sheet-buttons').firstChild.classList.add('warn');
  });
  $('#explore-btn').addEventListener('click', () => {
    if (exploring()) mapCmd('explore_stop');
    else mapCmd('explore');
  });
  // the session's elapsed time
  setInterval(() => { if (state.maps && state.maps.mapping && tabOpen('maps')) renderMaps(); }, 30000);
}

/* ---------------------------------------------------------------- log */

function addLog(m) {
  const ul = $('#log');
  const li = document.createElement('li');
  li.className = m.level;
  const time = new Date(m.time * 1000).toLocaleTimeString();
  const src = document.createElement('span');
  src.className = 'src';
  src.textContent = `${time} ${m.source === 'agent' ? 'agent' : m.name} `;
  li.append(src, document.createTextNode(m.msg));
  ul.prepend(li);
  while (ul.children.length > 100) ul.lastChild.remove();
}

/* ---------------------------------------------------------------- drawer & controls */

function tabOpen(name) {
  return $('#drawer').classList.contains('open') && $(`#tab-${name}`).classList.contains('on');
}
function showTab(name) {
  $$('.tabs [data-tab]').forEach((x) => x.classList.toggle('on', x.dataset.tab === name));
  $$('.tab').forEach((t) => t.classList.toggle('on', t.id === `tab-${name}`));
  if (name === 'status') renderStatusTab();
  if (name === 'system') { renderSystemTab(); wifi.refresh(); }
  if (name === 'maps') call('places', {}, true);
  sendWant();
}
// the page shrinks to the drawer's left (CSS --dw); re-place what is laid out in
// pixels once the slide is over
function drawerMoved() {
  setTimeout(() => { applyPipSize(); mapView.resize(); }, 260);
}
function openDrawer(tab) {
  $('#drawer').classList.add('open');
  document.body.classList.add('drawer-open');
  drawerMoved();
  if (typeof tab === 'string') showTab(tab);
  renderStatusTab();
  renderSystemTab();
  sendWant();
}
function closeDrawer() {
  $('#drawer').classList.remove('open');
  document.body.classList.remove('drawer-open');
  drawerMoved();
  sendWant();
}

// drawer width: drag its grip; remembered (px, but never leaving the page under 240 px)
function setDrawerWidth(w) {
  document.documentElement.style.setProperty('--drawer-w', `min(${w}px, calc(100vw - 240px))`);
}
(function drawerResize() {
  const grip = $('#drawer-grip');
  const saved = store.get('drawerW', 0);
  if (saved) setDrawerWidth(saved);
  let width = 0;
  grip.addEventListener('pointerdown', (e) => {
    grip.setPointerCapture(e.pointerId);
    document.body.classList.add('drawer-resizing');
    width = $('#drawer').getBoundingClientRect().width;
    e.preventDefault();
    e.stopPropagation();
  });
  grip.addEventListener('pointermove', (e) => {
    if (!document.body.classList.contains('drawer-resizing')) return;
    width = Math.round(Math.max(260, Math.min(innerWidth - 240, innerWidth - e.clientX)));
    setDrawerWidth(width);
    applyPipSize();
  });
  const end = () => {
    if (!document.body.classList.contains('drawer-resizing')) return;
    document.body.classList.remove('drawer-resizing');
    store.set('drawerW', width);
    applyPipSize();
    mapView.resize();
  };
  grip.addEventListener('pointerup', end);
  grip.addEventListener('pointercancel', end);
})();

// Speed colour: green at 0.20 m/s (and below) to red at 0.60
function speedColour(v) {
  const t = Math.min(Math.max((v - 0.2) / 0.4, 0), 1);
  return `hsl(${Math.round(120 * (1 - t))}, 80%, 42%)`;
}
function paintSpeed(el, v) {
  if (!el) return;
  if (el.tagName === 'INPUT') el.style.accentColor = speedColour(v);
  else { el.style.background = speedColour(v); el.style.color = '#fff'; }
}

// Speedometer: the robot's real speed (m/s), coloured like the speed button
function showSpeed(v) {
  const el = $('#speedo');
  if (!el || typeof v !== 'number') return;
  const a = Math.abs(v) < 0.01 ? 0 : v;
  el.querySelector('b').textContent = (a < 0 ? '−' : '') + Math.abs(a).toFixed(2);
  el.style.borderColor = a === 0 ? '' : speedColour(Math.abs(a));
}

function setSpeed(v) {
  const sp = state.speeds;
  v = Math.round(Math.min(Math.max(v, sp.min_linear), sp.max_linear) * 100) / 100;
  state.top = v;
  store.set('topSpeed', v);
  $('#speed').textContent = v.toFixed(2);
  $('#speed-range').value = v;
  $('#speed-val').textContent = `${v.toFixed(2)} m/s`;
  paintSpeed($('#speed'), v);
  paintSpeed($('#speed-range'), v);
}

let navSpeedDragging = false;
function setSpeeds(m) {
  state.speeds = m;
  const r = $('#speed-range');
  r.min = m.min_linear; r.max = m.max_linear;
  setSpeed(state.top);
  const n = $('#nav-speed-range');
  n.min = m.nav_min; n.max = m.nav_max;
  if (!navSpeedDragging && m.nav != null) { n.value = m.nav; paintSpeed(n, m.nav); }
  if (!navSpeedDragging) {
    $('#nav-speed-val').textContent = m.nav == null ? 'Nav2 off' : `${m.nav.toFixed(2)} m/s`;
  }
}

/* Keep the phone's screen on while the page is open (on by default, the Robot tab).
   The Screen Wake Lock API needs HTTPS or localhost, and the page is plain
   http://rainbow.local, so the usual fallback: a tiny silent video (keepawake.mp4)
   playing in a loop, invisible. Both start on a tap (browsers allow playback only
   after one) and again when the page comes back into view. */
const keepAwake = {
  on: store.get('keepAwake', true),
  lock: null,
  video: null,
  async start() {
    if (!this.on || document.visibilityState !== 'visible') return;
    if ('wakeLock' in navigator && window.isSecureContext) {
      try {
        if (!this.lock) {
          this.lock = await navigator.wakeLock.request('screen');
          this.lock.addEventListener('release', () => { this.lock = null; });
        }
        return;
      } catch (e) { /* fall back to the video */ }
    }
    if (!this.video) {
      const v = document.createElement('video');
      v.src = 'keepawake.mp4';
      v.muted = true;
      v.loop = true;
      v.playsInline = true;
      v.setAttribute('playsinline', '');
      v.setAttribute('muted', '');
      Object.assign(v.style, { position: 'fixed', width: '1px', height: '1px', opacity: '0.01',
        left: '0', top: '0', pointerEvents: 'none' });
      document.body.appendChild(v);
      this.video = v;
    }
    if (this.video.paused) this.video.play().catch(() => {});
  },
  stop() {
    if (this.lock) { this.lock.release().catch(() => {}); this.lock = null; }
    if (this.video) this.video.pause();
  },
  set(on) {
    this.on = on;
    store.set('keepAwake', on);
    if (on) this.start(); else this.stop();
  },
};
['pointerdown', 'touchend', 'click'].forEach((ev) =>
  document.addEventListener(ev, () => keepAwake.start(), { capture: true, passive: true }));
document.addEventListener('visibilitychange', () => {
  if (document.visibilityState === 'visible') keepAwake.start();
});

/* On plain http: move to HTTPS when this browser trusts the robot's certificate (the
   probe of https://.../ping loads only then), else stay here and say once how to get
   the HTTPS features. ?http stays on http. */
// Whether this browser trusts the robot's certificate: https://.../ping loads only then
function httpsTrusted() {
  const timer = new Promise((_, no) => setTimeout(() => no(new Error('timeout')), 2500));
  return Promise.race([fetch(`https://${location.hostname}/ping`, { mode: 'no-cors', cache: 'no-store' }), timer])
    .then(() => true, () => false);
}
function preferHttps() {
  if (location.protocol !== 'http:' || new URLSearchParams(location.search).has('http')) return;
  httpsTrusted().then((ok) => {
    if (ok) location.replace(`https://${location.hostname}${location.pathname}`);
    // the first time without the certificate: the screen that explains it (its
    // "Continue on plain http" saves the choice, the System tab's "Use HTTPS" clears it)
    else if (!localStorage.getItem('stayHttp')) location.replace('/ca');
  });
}
async function useHttps() {
  localStorage.removeItem('stayHttp');
  if (await httpsTrusted()) location.replace(`https://${location.hostname}/`);
  else location.href = '/ca';
}

function setup() {
  preferHttps();
  const onHttps = location.protocol === 'https:';
  $('#btn-https').disabled = onHttps;
  $('#https-state').textContent = onHttps ? 'on HTTPS' : 'plain http (no talking, no proper keep-awake)';
  $('#btn-https').addEventListener('click', useHttps);
  wifi.setup();
  const tb = $('#btn-talk');
  tb.addEventListener('pointerdown', (e) => { e.preventDefault(); talk.released = false; talk.start(); });
  ['pointerup', 'pointerleave', 'pointercancel'].forEach((ev) => tb.addEventListener(ev, () => talk.stop()));
  talk.render();
  $('#keep-awake').checked = keepAwake.on;
  $('#keep-awake').addEventListener('change', (e) => keepAwake.set(e.target.checked));
  $('#stop').addEventListener('click', () => {
    sticks.forEach((s) => s.release());
    send({ t: 'drive', x: 0, z: 0, speed: 0 });
    call('stop', { people: true });    // and follow nobody until asked again
  });
  $('#btn-swap').addEventListener('click', swapViews);
  $('#pip').addEventListener('click', swapViews);
  // the view shown small sits on top of #pip: a tap on it swaps too
  $('#camera').addEventListener('click', () => { if (state.mainView !== 'camera') swapViews(); });
  mapView.canvas.addEventListener('click', () => { if (state.mainView !== 'map') swapViews(); });
  $('#btn-menu').addEventListener('click', () => openDrawer());
  $('#chip-pi').addEventListener('click', () => openDrawer('system'));
  $('#drawer-close').addEventListener('click', closeDrawer);
  $('#btn-full').addEventListener('click', toggleFullscreen);
  $('#btn-listen').addEventListener('click', () => listen.toggle());
  $('#nav-cancel').addEventListener('click', () => call('stop'));
  $('#reloc-stop').addEventListener('click', () => call('stop'));
  $('#confirm-go').addEventListener('click', sendPending);
  $('#confirm-cancel').addEventListener('click', () => mapView.setTool(null));

  $$('.tabs [data-tab]').forEach((b) => b.addEventListener('click', () => showTab(b.dataset.tab)));

  $$('[data-call]').forEach((b) => b.addEventListener('click', () => {
    call(b.dataset.call, b.dataset.args ? JSON.parse(b.dataset.args) : {});
  }));

  setupMapTab();
  $('#save-here').addEventListener('submit', async (e) => {
    e.preventDefault();
    const name = $('#save-name').value.trim();
    if (!name) return;
    const res = await call('place_save', { name });
    if (res.ok) $('#save-name').value = '';
  });
  for (const name of ['happy', 'owner', 'curious', 'yes', 'no', 'sad', 'lost', 'found',
    'arrived', 'blocked', 'lifted', 'put_down', 'sleep', 'wake', 'battery_low', 'alert']) {
    $('#chirps').append(button(name.replace('_', ' '), () => call('chirp', { name }, true)));
  }
  $('#remember-me').addEventListener('submit', async (e) => {
    e.preventDefault();
    const name = $('#remember-name').value.trim();
    if (!name) return;
    const res = await call('remember_face', { name });
    if (res.ok) $('#remember-name').value = '';
  });
  $('#say').addEventListener('submit', (e) => {
    e.preventDefault();
    const text = $('#say-text').value.trim();
    if (!text) return;
    call('say', { text });
    $('#say-text').value = '';
    $('#say-text').blur();
  });

  // speed: the slider, or tap the label by the drive stick to cycle
  setSpeed(state.top);
  $('#speed-range').addEventListener('input', (e) => setSpeed(Number(e.target.value)));
  $('#speed').addEventListener('click', () => {
    // 0.20, 0.30, ... up to the robot's top speed (0.60), then round again
    const steps = [0.2, 0.3, 0.4, 0.5, 0.6].filter((v) => v <= state.speeds.max_linear + 1e-6);
    const next = steps.find((v) => v > state.top + 1e-6);
    setSpeed(next === undefined ? steps[0] : next);
  });
  // Nav2's top speed: set on the robot when the slider is let go
  $('#nav-speed-range').addEventListener('input', (e) => {
    navSpeedDragging = true;
    $('#nav-speed-val').textContent = `${Number(e.target.value).toFixed(2)} m/s`;
    paintSpeed(e.target, Number(e.target.value));
  });
  $('#nav-speed-range').addEventListener('change', async (e) => {
    await call('nav_speed', { value: Number(e.target.value) });
    navSpeedDragging = false;
    setSpeeds(state.speeds);
  });
  // strafe (mecanum): the drive stick's left/right moves sideways instead of turning,
  // and the ESP drives mecanum kinematics meanwhile (skid-steer otherwise, as Nav2)
  $('#strafe').addEventListener('click', () => {
    sticks.forEach((s) => s.release());
    state.strafe = !state.strafe;
    $('#strafe').classList.toggle('on', state.strafe);
    send({ t: 'kinematics', mecanum: state.strafe });  // the ESP switches; skid-steer again when off
  });

  $$('#quality button').forEach((b) => {
    b.classList.toggle('on', b.dataset.q === state.quality);
    b.addEventListener('click', () => {
      state.quality = b.dataset.q;
      store.set('quality', state.quality);
      $$('#quality button').forEach((x) => x.classList.toggle('on', x === b));
      sendWant();
    });
  });
  $('#boxes-on').checked = state.boxes;
  $('#boxes-on').addEventListener('change', (e) => {
    state.boxes = e.target.checked;
    store.set('boxes', state.boxes);
    sendWant();
  });
  mapView.setRotation(mapView.userRot);   // the rotation saved last time
  $('#camera-on').checked = state.cameraOn;
  $('#camera-on').addEventListener('change', (e) => {
    state.cameraOffForSleep = false;    // the user's own choice from now on
    setCameraOn(e.target.checked);
  });
  // Sleep: this page's camera view off for the sleep (it would wake the robot straight
  // away), not saved; back on once the robot is awake again (renderStatus)
  $('#btn-sleep').addEventListener('click', () => {
    // Not asleep yet: a "slept" left from an earlier sleep turned the camera straight back
    // on while still awake, and its view woke the robot 2 s after it fell asleep (2026-12-10)
    state.sawSleep = false;
    if (state.cameraOn) {
      state.cameraOffForSleep = true;
      setCameraOn(false, false);
    }
    call('sleep').then((res) => {
      if (!res.ok && state.cameraOffForSleep) {    // refused: nothing to wake from
        state.cameraOffForSleep = false;
        setCameraOn(true, false);
      }
    });
  });
  // The persona (the brain's /brain/set_persona); the buttons follow /brain/status
  $$('#persona button').forEach((b) => b.addEventListener('click', () => {
    call('persona', { persona: b.dataset.persona });
  }));
  // Quiet mode (the brain's /brain/set_quiet); the button follows /brain/status
  $('#btn-quiet').addEventListener('click', () => {
    call('quiet', { on: !(state.status && state.status.quiet) });
  });
  $('#pip-on').checked = state.pip;
  $('#pip-on').addEventListener('change', (e) => {
    state.pip = e.target.checked;
    store.set('pip', state.pip);
    layoutViews();
  });
  $$('[data-layer]').forEach((c) => {
    c.checked = !!state.layers[c.dataset.layer];
    c.addEventListener('change', () => {
      state.layers[c.dataset.layer] = c.checked;
      store.set('layers', state.layers);
      if (!c.checked) delete mapView.costmaps[c.dataset.layer];
      if (!c.checked && c.dataset.layer === 'local_voxels') mapView.voxels = null;
      sendWant();
      mapView.dirty();
    });
  });

  $$('#maptools .tool').forEach((b) => b.addEventListener('click', () => {
    const tool = b.dataset.tool;
    if (tool === 'follow') {
      setFollow(!mapView.follow);
      if (mapView.follow) { mapView.fitted = true; mapView.fit(); }
    } else if (tool === 'north') {
      toggleRotBox();
    } else if (tool === 'rotate') {
      mapView.headingUp = !mapView.headingUp;
      b.classList.toggle('on', mapView.headingUp);
      if (mapView.headingUp) setFollow(true);
      mapView.dirty();
    } else {
      closeSheet();
      mapView.setTool(mapView.tool === tool ? null : tool);
    }
  }));

  window.addEventListener('resize', () => setTimeout(layoutViews, 50));
  if (window.ResizeObserver) new ResizeObserver(() => mapView.resize()).observe(mapView.canvas);
  window.addEventListener('orientationchange', () => setTimeout(layoutViews, 200));
  document.addEventListener('visibilitychange', () => {
    if (document.visibilityState !== 'visible') sticks.forEach((s) => s.release());
    else if (listen.on && listen.ctx) listen.ctx.resume();
    sendWant();
  });
  window.addEventListener('blur', () => sticks.forEach((s) => s.release()));
  // no page zoom or context menus on long presses
  document.addEventListener('gesturestart', (e) => e.preventDefault());
  document.addEventListener('contextmenu', (e) => e.preventDefault());

  fitChips();
  if (document.fonts && document.fonts.ready) document.fonts.ready.then(fitChips);
  window.addEventListener('resize', fitChips);   // a phone's media rules change the font size
  compactQuery.addEventListener('change', () => { renderStatus(); fitChips(); });
  layoutViews();
  connect();
}

function toggleFullscreen() {
  const d = document;
  if (d.fullscreenElement || d.webkitFullscreenElement) {
    (d.exitFullscreen || d.webkitExitFullscreen).call(d);
    return;
  }
  const el = d.documentElement;
  const req = el.requestFullscreen || el.webkitRequestFullscreen;
  if (!req) {
    toast('On iPhone: Share → Add to Home Screen for full screen');
    return;
  }
  Promise.resolve(req.call(el)).then(() => {
    if (screen.orientation && screen.orientation.lock) screen.orientation.lock('landscape').catch(() => {});
  }).catch(() => {});
}

setup();
