# Rainbow's brain: design

Status: agreed design, not built yet. Build order at the end.

Rainbow talks and acts on its own. You wake it by saying "Rainbow". A
conversational agent on the owner's MacBook (M4 Max) does the thinking: Whisper
for speech to text, plus a local vision-language model with tools and memory. A
local brain on the Pi owns the body: it runs the agent's requests, handles
simple commands and safety itself, and keeps going when the Mac or Wi-Fi is down.

## Principles

- **The Pi owns the body; the Mac only decides.** The Mac never publishes
  `cmd_vel` or talks to Nav2. It calls high-level skills, and one Pi node
  (`rainbow_brain`) decides what actually runs. Motion has a single owner.
- **Safety never crosses Wi-Fi.** "Stop", the collision monitor and the
  velocity watchdog all work with the Mac off.
- **Degrade, don't fail.** If the Mac drops, the robot finishes its current
  goal, takes no new decisions from the agent, and still understands a fixed set
  of spoken commands.
- **Always through Nav2.** The brain never publishes `cmd_vel`. Navigation is
  `NavigateToPose`; corner cases (turn to face someone, a short move) use Nav2's
  Spin and DriveOnHeading behaviours, so every move goes through the velocity
  smoother and the collision monitor. The brain never asks to drive backwards;
  only Nav2's own recovery may back up 10 cm (see AGENTS.md).
- **No ROS on the Mac.** ROS 2 on macOS is painful and DDS discovery over Wi-Fi
  is unreliable. The Mac talks to the Pi over one WebSocket.

## Overview

```
 ┌──────────────────────── Pi (robot container) ────────────────────────┐
 │ ESP / Nav2 / AMCL / ToF / head / eyes / speech   (existing)          │
 │        ▲ actions / services                                          │
 │ rainbow_brain                                                        │
 │   skills + mode (REMOTE / LOCAL) + router + places + link            │
 │        ▲ utterances (audio + local transcript)                       │
 │ rainbow_voice: ReSpeaker → openWakeWord → VAD → Vosk; espeak out     │
 └────────┼─────────────────────────────────────────────────────────────┘
          │ WebSocket, LAN only, token auth
 ┌────────▼──────────────── MacBook ────────────────────────────────────┐
 │ rainbow-agent (plain Python)                                         │
 │   Whisper (mlx-whisper) → Qwen3-VL on llama-server, with tools       │
 │   memory: SQLite + embeddings, rolling sessions                      │
 │   replies are text; the Pi speaks them with espeak                   │
 └──────────────────────────────────────────────────────────────────────┘
```

The Hailo container stays as it is, with face recognition re-enabled. It
provides still photos and recognised faces (see [Camera and faces](#camera-and-faces)).

## Voice (`rainbow_voice`)

Hardware: the ReSpeaker Lite (USB, 2 mics, speaker output) is both microphone
and speaker. ALSA card "Lite": 16 kHz, 16-bit, 2 channels. Speech plays on it and
the voice node records from it by card name (`plughw:CARD=Lite,DEV=0`; the voice node
channel 0), since card numbers change: speech used `plughw:2,0` until Trixie made the
ReSpeaker card 0 and it played into an HDMI port (2026-12-12). Its two USB channels carry the same stream (measured: bit-identical);
the quiet-room noise floor is about -38 dBFS. English only for now.

Measured on the Pi: the wake word costs 3.8 ms per 80 ms chunk and the voice
node about 8% of one core while listening; Vosk takes ~80 ms per command; from
the wake word to the agent's spoken reply 2.6 s (0.8 s of it waiting for the
end of speech, Whisper 0.27 s, the model 0.3 s).

One node, `voice` (`voice_node.py`), owns the microphone (capture devices are
single-owner). It reads the card with `arecord` (no Python audio library) and
runs a state machine (`listener.py`) on every 80 ms chunk:

1. **Wake word**: openWakeWord's models, run on onnxruntime by our own
   `wakeword.py`. The openWakeWord package itself is not installed: it pulls in
   scipy and scikit-learn and wants a tflite-runtime that has no Python 3.12
   build. Its inference is small and reimplemented with the same models; the
   scores match the package's to 0.0001 (checked on test clips).
   **Wake words**: trained for Rainbow on the Mac (`training/wakeword/`, openWakeWord's
   training on synthetic voices only: LibriTTS speakers, accented Piper voices,
   Greek pronunciations), shipped in the package (`rainbow_voice/models/`).
   `wake_models` is a list, any one wakes, each with its threshold in
   `wake_thresholds`. `hey_rainbow.onnx` answers "hey Rainbow" and "Rainbow"
   alone (threshold 0.4 since 2026-12-13, 0.3 that morning: background speech woke it at 0.30-0.64; 0.2, set on 2026-12-06 for a child's voice, woke on night-time hum every ~30 s; the "hey"-only round is kept in the training results).
   `hey_robot.onnx` ("hey Robot" and "Robot" alone) ships too but is not in
   `wake_models`: on synthetic voices at 0.3 "hey Robot" scored 82% in a quiet
   room (72/62/47% at 10/5/0 dB, 42% across the room, ~0.4 false wakes per hour),
   but the owner's "Robot" through the ReSpeaker stayed under 0.3. On the robot
   the owner finds "hey Rainbow" far better than "hey Jarvis". On the synthetic test
   (standard voices, 0.5): "hey Rainbow" 100% in a quiet room, 84/69/42% at
   10/5/0 dB noise, 45% far across a reverberant room, 0.7 false wakes per hour of
   AudioSet; "hey Jarvis" scores 99, 95/89/71, 78, 0.2: ours still trail in noise
   and at a distance. It also wakes when the robot says "Rainbow" itself, which
   is why nothing but the stop word is listened for while the robot talks.
   **"Stop"** without the wake word: `stop.onnx` (`stop_model`, threshold 0.7),
   listened for even while the robot talks. **Off since 2026-12-10** (`stop_model`
   empty, the owner's call): it fired unasked many times a day (scores 0.72-0.77,
   the TV or talk), each stopping everything and switching following off. "Rainbow,
   stop" stops instead; the robot can no longer be stopped by voice mid-sentence.
   Round 4 at 0.7: 78% in a quiet room, 60/49/36% at 10/5/0 dB, ~2 false stops
   per hour of AudioSet, ~17 per hour of espeak (a short test); a bare "Stop!" 29
   of 32 synthetic clips. 0.9 was tried first: the owner's "stop" through the
   ReSpeaker scored 0.75-0.90 and was missed. It
   does not fire on "Rainbow, stop" or "Robot, stop": those go through Vosk, as a
   local command after the wake word (17-18 of 20 on the synthetic end-to-end
   test). For that, the recording starts with the chunk the wake word
   fired on, a leading unknown word (the wake word's tail) is dropped by the
   recognizer, and the wake word does not silence the stop word.
2. **Recording**: after the wake word, webrtcvad cuts the utterance (end
   after 0.8 s of silence, 10 s maximum; 4 s without speech gives up). The
   silence only counts once 0.24 s of continuous speech was heard: the tail of
   the wake word or of the hum cut commands off at 1.2 s. The wake hum
   (`wake_beep`) is off by default: its 0.32 s, skipped from the recording since
   the mic hears it, swallowed commands said in one breath ("Rainbow, stop"). This replaces
   v0-legacy's fixed loudness threshold, which breaks with motor noise.
3. **Local commands**: Vosk (small English model) with the brain's phrase list
   (`/voice/grammar`) runs on each finished utterance (a few ms) and returns the
   matched phrase and its confidence. Anything else maps to "[unk]".
4. **Follow-up window**: for 8 s after the robot finishes speaking, speech is
   recorded without the wake word, so a conversation flows (at most two in a
   row). The agent decides instead when it is connected (since 2026-12-06): each
   reply (link `say` with `listen`) goes on listening (no two-reply limit) or ends
   the conversation, its `end_conversation` tool (goodbye, "that's all", a finished
   request); the brain passes the decision on `/voice/listen` once it is spoken.
   While it goes on, a follow-up without a pause is kept, not dropped as background. A
   cap of 10 follow-ups since the wake word (`max_conversation`, questions
   included) keeps background talk or a TV from holding it open. The wake word
   still works in it: during a follow-up recording it restarts as a normal wake.
   "stop" (the stop word, "Rainbow, stop", the agent's stop skill) stops everything
   (`stop_everything`): moving, the head, talking (`/speech/stop` cuts espeak), and
   the conversation (no follow-up; the agent's late replies after a spoken stop are
   dropped for 8 s); the next wake word starts afresh. No follow-up starts while the robot moves
   (`/cmd_vel` non-zero, and 0.5 s after): motor noise started them, and
   each one kept the wake word deaf for up to 10 s.
5. **Echo**: while espeak is speaking (`/speech/speaking`, latched, from
   `speech_node`) only the stop word is listened for, since the mic hears the
   speaker. The Lite cancels echo on the board; check what its two channels
   carry before relying on it.

The node publishes each utterance (`rainbow_interfaces/Utterance`: 16 kHz
samples, the Vosk phrase and confidence, follow-up or not) to the brain, and
`/voice/stop`. The audio is not compressed: a 10 s clip is 320 kB.

Speech output stays espeak (`speech_node`), for every reply, online or offline.

Eyes (`/eyes`): open only while the robot listens: from the wake word through the
recording and the agent's thinking, in the follow-up window after it speaks, and
for 2 s after the stop word;
`happy` otherwise (smile and closed in turn). The phone page's eye
buttons and the low-battery sad eyes override them until the voice node's next change.

## Local brain (`rainbow_brain`, new package)

One node, with these parts.

### Modes

| Mode | When | Behaviour |
|---|---|---|
| REMOTE | Mac connected (heartbeat within 3 s) | Runs the agent's skill calls; routes utterances to it |
| LOCAL | Mac not connected | Local commands only; says "I'm offline, I can only do simple things" for anything else |

**Low battery** comes on top of either mode (`rainbow_brain/battery.py`): at
<= 7.0 V for 30 s (the pack dips while driving, so one reading means little)
the brain cancels every motion, refuses new ones ("my battery is empty"),
centres the head and stops `rainbow_localization`, `rainbow_tof`, `rainbow_slam`
and `rainbow_navigation` with `supervisorctl` (there is no dock yet, so driving
is pointless, and Nav2 alone costs ~40% of a core). The ESP link, base (eyes,
EKF), voice, brain and Foxglove keep running: it can still be talked to and
seen. Every 2 min (`battery_repeat_s`) it says "My battery is empty. Please
charge me." with sad eyes. The agent gets a `battery_low` event (not spoken
again) and sees it in the state. Once >= 7.6 V has held for 1 min (a charged
battery) the stopped programs start again, the map first, and it says thank
you (`battery_ok`).

**Picked up** (the full detector only while the motors are off since 2026-12-10: no motion on `/cmd_vel` and no move of the brain's for 2 s; while they run a tilt over 25 deg held for 0.3 s (the BNO055 only: a ToF floor test made false pick-ups and was removed), so a tilted pick-up mid-trip stops the goal; off 2026-11-28 to 12-10, motion was taken for pick-ups) also comes on top of either mode (`rainbow_brain/lift.py`, from
the BNO055): the robot rising or dropping > 30 cm (10 cm, 12 cm while driving, until 2026-11-28) or
tilting > 30 deg (20 until 2026-11-28) from its rest counts as lifted. Put down is the landing: it
came down (> 0.2 m/s) and braked to a stop, then stays quiet for 0.25 s (a hand
stopping in mid-air moves again within that); a put-down too slow to show a
descent counts after 1 s still. On a recording (four put-downs, one stop in
mid-air) that answers 0.4-1 s sooner than 0.5 s of stillness and 1.5-2.5 s
sooner than the first rule (2 s still), which the owner found slow.
Tuned on a recording (three lifts, a push over a carpet edge, which rose 2.7 cm
by the same estimate and is not a lift). Lifted: every motion is cancelled and
refused ("someone is holding me"), `/lifted` is true, so the lidar goes to
standby, the brain says something playful ("Hey!", "Wheee!", "I can fly!"; a
random one of `lift_phrases`, never the last one again) and the agent gets a
`lifted` event (it does not speak on it). Put down: the brain says one of
`put_down_phrases` ("Phew, solid ground!"; neither ever while quiet, not even within
the answer window), AMCL restarts global localization
(the location is lost; the brain counts itself lost until AMCL publishes a pose newer
than the put-down, kept in `/data/rainbow/amcl_stale` across restarts: the reset
publishes nothing, so AMCL's last pose and its "sure" stayed, and a trip from the desk
was allowed, 2026-12-10) and the agent gets `put_down`; the robot never moves by itself after that, the next move or "look
around" relocalizes. The lidar is frugal (`lidar_power`, see AGENTS.md): every
move asks for it on `/lidar/wanted` and waits for the first scan (<= 8 s) before
Nav2 gets the goal. The detector's IMU, with `/tf`, `/cmd_vel` and `/odom_raw`,
is received on a second node (`brain_inputs`) with its own single-threaded
executor: on the brain node itself, every message cost a wait-set rebuild over all
its entities (~23% of a core). That thread costs ~9% of a core, the whole brain
~11% at rest (2026-11-26). The detector could move onto the ESP with the board
IMU later.

Losing the link in the middle of a goal does not cancel it; the brain just takes
no new decisions from the agent. When the link comes back, the brain sends the
agent a summary of what happened offline.

### Router

For each utterance (`on_utterance` in the brain):

- If Vosk matched a **local command** with confidence 0.8 or more
  (`command_confidence`), the brain runs it immediately, says a short
  confirmation ("Going to the kitchen."), and tells the agent (an `utterance`
  with `handled`), so the conversation and memory stay consistent. The agent
  does not answer it again.
- Otherwise, in REMOTE the audio goes to the agent (base64 PCM in an
  `utterance` message); in LOCAL the robot says it can only go to places, come
  back or wait (not for follow-ups, which are often just noise).

`/voice/stop` stops at once and tells the agent (`stopped_by_voice`).

### Local commands

A fixed phrase list for Vosk (`rainbow_brain/commands.py`), published by the
brain on `/voice/grammar` whenever the places change:

- "stop", "wait"
- "go to the <place>", "go to <place>" (place names from the places file;
  words Vosk does not know cannot be recognised and go to the agent)
- "come back", "go home", "come home" (the place named "home")
- "look around", "find yourself", "localize"
- The head, so it can be controlled without the Mac: "stop watching", "stop
  following" (ends any tracking, centres the head and switches greeting people
  off), "watch for people", "greet people" (switches it on), "watch me" (follows
  the face in front of it)
- Quiet mode: "be quiet", "quiet mode", "be silent" (on); "you can talk", "you
  can talk again", "talk again" (off)

One unknown word after a phrase is accepted ("go to the sofa please"); more
means a longer sentence, which goes to the agent. On test clips nothing that
was not a command matched.

### Skills

Implemented once in the brain, used by both the agent and the local commands.
Each call is checked (known place, mode) and may be refused with a reason the
agent can say aloud. A trip to a place (any sender: the agent, the action, a voice
command; `go_to` checks it) is refused unless AMCL is sure where the robot is
(under 0.25 m / 0.2 rad): from a rough position Nav2 drives into things (a hazard).
Turning in place and short drives ahead stay allowed (no map; they help localize). If
Nav2 gives up (aborted; "cancelled" only ever comes from someone stopping it), the brain
tries again, twice (`trip_retries`): with the costmaps cleared, 5 s later
(`trip_retry_wait_s`; a trip from the kitchen failed on remembered obstacles, 2026-12-10),
or, if the position was lost on the way, after relocalizing with turns (it was driving,
so it is on the floor). Never after a stop, a new goal, a pick-up or with an empty
battery. Then it reports the failure, in words (`nav_errors.py`: "my path kept looking
blocked" for Nav2's 104), to the agent (in LOCAL mode it says so itself). Goals marked on
the phone page's map go through the brain too (`/brain/goal`), with the same retries but
no "sure" check, as before; each retry shows on the page (`/brain/trip`). Nav2 is still
called over its services only, so the retries cost no CPU until a trip fails.

The head has `look` (see [Head](#head)).

| Skill | Does |
|---|---|
| `navigate_to(place)` | Nav2 `NavigateToPose` to a named place; reports progress and the result |
| `cancel()` / `stop()` | Cancel the goal / stop now |
| `where_am_i()` | Pose in words: room, nearest place within ~1.5 m with no wall between ("1.2 m from the place called …": "near the living room" became "in" it from outside its door), heading, AMCL certainty; the agent is nudged to call it for every "where are you". Not sure ("roughly" counts as not sure): it says "Let me check." and searches with the lidar first, no motion; still unknown, it says so (no guess from the old pose: after a pick-up that was the previous room) and the agent asks whether it may turn: only after a yes (for two turns), or an outright "look around" / "relocalize", is it offered `relocalize` ("find where you are" is a where-question: look first) (turning, ending facing where it started) |
| `get_state()` | Pose, AMCL covariance, battery voltage, current goal, mode |
| `list_places()` | Places with room, description and status |
| `save_place(name, description, room, guess)` | Save the current pose (or the last Foxglove pick); `guess` saves it unconfirmed |
| `edit_place(name, new_name, description, room, confirm)`, `delete_place` | Rename, re-describe or confirm a place; delete it |
| `capture_photo()` | A still JPEG from the RGB camera, with the pose it was taken at; skips frames while the head moves |
| `look(pan_degrees, tilt_degrees)` | Point the head (+ left, + up from straight ahead); returns once it has settled |
| `track(what)`, `stop_tracking()` | Keep the head on a face, a person (by name) or a detected thing; `track_lost` event when it goes out of view; stopping centres the head |
| `greet_people(enabled)` | Turn greeting people who come by on or off (saved; on by default) |
| `set_quiet(enabled)` | Quiet mode (saved; off by default): the robot says nothing on its own, not even the low-battery warning or a call for help, and answers only for 30 s after the wake word or an utterance, plus the agent's replies to people (link `say` with `answer: true`); the agent does not answer events. Also "be quiet" / "you can talk", the phone page's 🤫 button and `/brain/set_quiet` (SetBool). The page's Say box always speaks |
| `sleep()` | Sleep now (power_manager's `/power/sleep`: Nav2 and the Hailo off until any interaction); also "go to sleep" / "good night" locally, and the brain on its own after 2 min with nothing going on |
| `remember_face(name)`, `forget_face(name)` | Save the face in view under a name (after the person confirmed it), or delete one |
| `switch_face()` | Two people in view: turn to the other one and get to know them first |
| `turn(angle)`, `drive(distance)` | Corner cases: Nav2 Spin / DriveOnHeading (forward only) |
| `say(text)` | espeak |
| `play_music(url, title, headers)` | Play an audio stream on the speaker (the agent found the song on YouTube with yt-dlp; `/speech/play` to the speech node, ffmpeg to ALSA at `music_volume`): pauses while the robot speaks, stops on stop or the wake word |
| `set_expression(name)` | Eyes |
| `set_pose_estimate(place)` or `(x, y, yaw)` | Send AMCL an initial pose (0.3 m, 0.2 rad for a pose) |
| `relocalize()` | Work out where the robot is from the lidar, turning a little (see [Relocalization](#relocalization)) |
| `check_pose(x, y, yaw)` | How well the lidar fits a pose: on walls, through walls, passes (for the photo fallback) |

## Places

A place is a named pose on a specific map. Places let the agent reason about
"the kitchen" instead of coordinates. The agent does not see the occupancy grid:
language models are poor at reading distances off pixel grids.

File: `/data/rainbow/places/<map>.yaml` in the container, on a Docker named
volume (`rainbow_data`) declared in `docker-compose.yaml`. The image stays an
appliance: the volume holds only data the robot writes (places, the link
token), never code; `docker compose up` creates it, it survives image rebuilds,
and a fresh install starts with no places and a new token. `maps/` stays
read-only in the image. Places belong
to one map: a new map needs new places.

```yaml
map: home_live
places:                  # a place named "home" is where "go home" goes
  kitchen:
    pose: {x: 3.20, y: -1.10, yaw: 1.57}
    room: kitchen
    description: in front of the fridge, facing the window
    source: owner            # owner | robot | foxglove
    confirmed: true
  sofa:
    pose: {x: 0.80, y: 2.40, yaw: 3.14}
    room: living room
    description: by the grey sofa, facing the TV
    source: robot
    confirmed: false         # the robot's guess, not checked yet
```

Places are added three ways:

1. **By voice**: "Rainbow, remember this spot as the kitchen" saves the current
   pose, confirmed.
2. **By the robot**: the agent sees in a photo that this looks like a kitchen
   and saves it unconfirmed. It says "I think the kitchen is..." about such
   places and may ask the owner to confirm.
3. **In Foxglove**: the 3D panel's publish-pose tool, set to `/places/pick`,
   marks a pose; then name it by voice ("call that the hallway") or with the
   `/places/save` service.

The brain publishes `/places/markers` (`visualization_msgs/MarkerArray`, frame
`map`): an arrow and a text label per place, coloured by confirmed / unconfirmed.
The Foxglove layout gets this layer.

## Link (inside `rainbow_brain`)

A WebSocket server in the brain process (asyncio in its own thread), so the
brain knows the moment the Mac disconnects. The Mac connects to the Pi.
Pi side: `rainbow_brain/link.py` (no ROS, tested on the Mac); Mac side:
`agent/rainbow_agent/link.py` (`LinkRobot`, same interface as the simulated
robot); `agent/tests/test_link.py` runs both ends against each other.

- Port 8766 (8765 is Foxglove). The Mac connects to `rainbow.local`, falling
  back to `192.168.1.172` (configurable).
- One agent at a time: a new connection replaces the old one.
- LAN only. The brain creates a random token on first start
  (`/data/rainbow/link_token`, owner-only); `rainbow-agent pair` copies it to
  the Mac over SSH. A wrong token is refused. Anything with the token can
  drive the robot.
- The agent pings every 1 s; 3 s without a message means disconnected and the
  brain goes back to LOCAL mode.
- The link speaks the agent's units (degrees, metres); the brain converts.
  Results of turn and drive_forward include `now`, where_am_i's sentence, so
  the model reports facts.
- JSON text frames (utterance audio and photos will be binary frames,
  referenced by id).

Messages (built: hello to state; the rest comes with later steps):

| Direction | Type | Content |
|---|---|---|
| Mac → Pi | `hello` | the token; answered by `welcome` (robot, map, protocol) or `error` |
| Mac → Pi | `ping` | heartbeat; answered by `pong` |
| Mac → Pi | `call` | a skill call with id and arguments |
| Pi → Mac | `result` | result of a call, same id |
| Mac → Pi | `say` | text for espeak |
| Pi → Mac | `event` | arrived / failed / cancelled; link_restored (with the events missed while away, last 10) |
| Pi → Mac | `state` | activity, battery, places, mode; on changes and every 5 s |
| Pi → Mac | `utterance` | (step 3) audio, Vosk result, whether it was handled locally |
| Mac → Pi | `status` | what the agent is doing (phase, skill, last heard/reply, timings, tokens), on change; the brain publishes it inside `/brain/status` |
| Mac → Pi | `log` | an agent log line with its level; the brain publishes it on `/agent/log` |
| Pi → Mac | `question` | (later) a decision the brain wants, with a timeout and its local default |
| Mac → Pi | `answer` | (later) answer to a `question` |

In REMOTE mode the brain no longer says failures itself; the agent decides.

For Foxglove the brain publishes `/brain/status` (`rainbow_interfaces/BrainStatus`)
every second and on every change: mode, activity, localization, battery, health
(seconds since the ESP's battery, lidar and odometry messages; Nav2, speech and
face recognition up) and the agent's status as `agent` (last known values, with
`connected` false, while no agent is linked). The layout's Status tab shows it.

Events are rate-limited, and the agent decides whether an event is worth saying
anything about, so the robot does not chatter.

## Agent on the Mac (`rainbow-agent`)

Plain Python, no ROS. The code lives in this repo under `agent/` (the link
protocol is then defined in one place); see `agent/README.md` to install and
run it.

Not in Docker: containers on macOS get no GPU (Docker Desktop's Linux VM has
no Metal), so the model and Whisper would run on the CPU, several times
slower. Docker Model Runner runs models on the host GPU but has no speech to
text. Instead, everything the agent installs lives in one folder,
`~/.rainbow-agent` (llama.cpp's server, the model files, Python and the
dependencies from `uv.lock`, uv's cache, memory, logs), plus one launchd file
once the agent runs as a service; `agent/uninstall.sh` removes both. Every
download is pinned and checked against its SHA-256 (`agent/install.sh`).

### Processes

```
 launchd (once the link exists)
 ├─ rainbow-agent      (one asyncio process, ours)
 │   ├─ link client       WebSocket to the Pi, reconnects, heartbeat
 │   ├─ stt               Whisper, in process
 │   ├─ conversation      session state + tool loop
 │   ├─ events policy     which brain events/questions reach the model
 │   ├─ memory            SQLite + vectors
 │   └─ places matcher    image embeddings for localization (step 6)
 ├─ llama-server :8180  main model: chat + tools + vision (OpenAI-compatible, localhost)
 └─ llama-server :8181  embedding model, for memory search
```

The models run in llama.cpp's own server (a prebuilt macOS binary with Metal,
pinned release), reached through the OpenAI-compatible chat API with `tools`. Swapping models is then a config change, and a model crash
does not take down the link. Speech to text and image embeddings run inside the
agent (small, and called on every utterance).

No agent framework (LangGraph and similar): the loop is small and a framework
adds more surface than it saves. The tool schemas are generated from the skill
table, shared with the brain.

### Conversation loop

1. An `utterance` arrives (or the brain handled it locally: then only the
   transcript and what was done are added to the session).
2. Whisper transcribes it. Empty or nonsense transcripts are dropped silently.
3. The model gets: system prompt (who Rainbow is, short speakable replies, no
   markdown; see [Persona](#persona)), robot state, place list, relevant
   memories, the session so far, and the new utterance.
4. Tool loop: the model calls skills; each result goes back to it. At most ~6
   calls per turn. Long skills (`navigate_to`) return "started" at once; their
   end arrives later as an event, so the conversation is not blocked while the
   robot drives.
5. The final text reply goes to the Pi as `say`.

Events from the brain go through the events policy first (rate limit, drop
duplicates); only some start a model turn (a `question`, a failed goal, a new
face). A `question` gets a turn with a deadline; if the model is late, the
brain's default stands.

### Models

Chosen for an M4 Max MacBook; all run locally, nothing goes to the cloud.
The choice must be confirmed by tests with this robot's real tool calls (below).

| Role | First choice | Alternative | Notes |
|---|---|---|---|
| Speech to text | Whisper large-v3-turbo (mlx-whisper) | Parakeet TDT (parakeet-mlx) | Whisper is the more accurate and multilingual; ~1 s per short utterance on an M4. Parakeet is several times faster but was clearly less accurate in an independent test; worth a try only if latency hurts |
| Main model (chat, tools, vision) | Qwen3-VL 30B-A3B (MoE, ~3B active), Q4_K_M GGUF + F16 vision projector | Same at 8-bit, or Qwen3-VL 32B dense (better, slower) | One model for conversation, tool calls and photos keeps memory use and latency down. The MoE answers fast because few weights are active per token |
| Text embeddings (memory) | Qwen3-Embedding 0.6B (Q8_0 GGUF) | nomic-embed-text | Small; its own llama-server |
| Image embeddings (places) | DINOv2 (ViT-S/B) | SigLIP 2 | DINOv2 is good at "same place" matching; SigLIP adds text search ("photo of a kitchen") |

The Mac has 64 GB, of which macOS lets the GPU use ~48 GB by default; it is
also the owner's everyday laptop, so the agent should stay well under that.
Memory: main model at 4-bit ~18-20 GB, the rest ~2 GB together, so ~22 GB in
all. The selection test also tries the same model at 8-bit (~32 GB) and
Qwen3-VL 32B dense at 4-bit (~20 GB, slower); move up only if the test shows a
clear gain in tool calls or photo answers.

Model selection test, run before step 4 is finished: ~40 recorded or typed
requests with the skill call each should produce ("go to the kitchen", "what's
in front of you?", "remember this spot as the hallway", chit-chat that should
call nothing), plus a few photos. Score correct tool calls, time to first
reply and memory use, per candidate. Keep the set in `agent/tests/` and rerun it
whenever the model or the prompt changes.

Latency budget from the end of speech to the robot starting to talk:
VAD end ~0.8 s + upload ~0.1 s + Whisper ~1 s + model ~1-2 s ≈ 3-4 s. The
eyes' "thinking" expression covers the wait.

### Persona

Rainbow talks with children in the house: playful, warm and short, and limited
in what it says (child-appropriate topics and language, no personal data about
the family to anyone, no instructions for anything unsafe). A basic version in
the system prompt for now; refine it later.

### Running it

- `rainbow-agent run`: the agent for real. Utterances from the robot go
  through Whisper (silence hallucinations like "Thank you." are dropped), the
  conversation, and back as `say`. Commands the robot handled itself are added
  to the session without a reply.
- `rainbow-agent chat [--robot]`: typing instead of talking, against the
  simulated robot or the real one.

### Memory and sessions

Stored on the Mac only (`~/.rainbow-agent/data/memory.db`, SQLite +
embeddings from Qwen3-Embedding on the second llama-server); the Pi never
needs it. Code: `agent/rainbow_agent/memory.py`.

- **Session**: starts at a wake word, ends after 2 min without a turn (checked
  every 30 s) or when the agent stops. The model keeps the full turns of the
  current session.
- **At session end** (in the background; the next reply never waits): the
  model writes a 1-3 sentence summary, stored with an embedding, and lists
  lasting facts (names, preferences, places, things someone asked it to
  remember). Sessions where nobody spoke are not stored.
- **Facts must have been said by a person.** The model turns its own guesses
  into "facts" (it invented a cat's habits and stored them) and the prompt
  alone does not stop it, so a fact is kept only if it has 3+ words and most of
  its meaningful words were said by a person in that session. A fact nearly
  the same as a known one (cosine 0.9) replaces it.
- **At session start**: the first words are embedded; the closest facts and
  episodes (cosine 0.35 or more), plus the last episode, go into the system
  prompt as "things you remember", with the rule never to tell them to
  strangers.
- Memory failures (a server down) are logged and never break a conversation.

Tested with the real models: a new session remembered a child's name,
favourite dinosaur and cat; nothing the robot made up was stored.
Forgetting ("clean memory") is not built yet.

## Camera and faces

The RGB camera is captured by the Hailo container
([hailo_tappas_ros2](https://github.com/kyrikakis/hailo_tappas_ros2)); its face
recognition node already publishes all the brain needs, so that repo does not
change. It must be re-enabled there (it is off to save CPU; measure the Pi's
load with it on).

- **Privacy** (2026-12-23, docs/personas.md phase 1): strangers are no longer asked
  their name (`ask_strangers` false: no `face_unknown`), faces are saved only from the
  phone page's Remember me (`/brain/remember_face`, at most `max_people`), the agent's
  `remember_face` is refused (`voice_enrolment` false), and no keyframe is kept with a
  person in view. What follows about strangers describes the assistant before that.
- **Photos**: `capture_photo` subscribes to
  `/hailo_face_recognition/still/compressed` (1280x720 JPEG without boxes, at most
  2 a second, unrecognised faces pixelated by the Hailo; it was `image_bbx`, with the
  boxes drawn, until 2026-12-23) only while taking one frame (3 s timeout), and shrinks
  it with OpenCV to 640 wide (~16 kB) before sending it to the agent. The
  agent passes it to the model as an image in the conversation.
- **Faces**: the node publishes `/hailo_face_recognition/detections`
  (`vision_msgs/Detection2DArray`) with the name in the class id
  (`"<label>: <name>"`). The brain sends the agent a `face_seen` event, at most
  once per person per 10 min (`face_repeat`). The agent notes it. A face it
  does not know (only the face boxes count, not COCO's), in view for 3 s
  (`unknown_after`), becomes a `face_unknown` event, at most once per 10 min;
  the agent answers it at once: it greets them and asks their name.
  It is sent once the head has turned to the face and it is whole in the picture
  (`faces.framed`, at most `frame_wait_s` 3 s), and `remember_face` saves only a
  whole face (else "I can't see their whole face": step back).
- **People** (`rainbow_brain/people.py`, `<data_dir>/people.yaml`): first and last
  seen, visits (gaps of 10 min), last greeted, kept across restarts. A name is
  greeted at most once per `greet_gap_s` (1 h, the owner's choice): face_seen,
  face_joined, the caller and a new speaker carry `greet` false within it (no hello
  again) and `previous` (when they were last here), which the agent says in its own
  time zone ("welcome back"). The agent's system prompt has the date and time.
- **Remembering faces**: `remember_face(name)` calls
  `/hailo_face_recognition/save_face` (`hailo_msgs/srv/SaveGalleryItem`); an
  all-lowercase name is saved capitalised. The agent says the name back and
  saves only after a yes; a guard in `agent/rainbow_agent/guards.py` enforces it
  (the model saved names at once, and invented "Alex" when none was said). A face
  already saved under another name is refused with that name ("I already know
  this face as Bambu"); `forget_face(name)` (`.../delete_face`) removes one, and
  after it the agent saves the confirmed name. "Forget me" / "delete my name":
  `forget_face("me")`, which the brain resolves to the caller or the only known
  face in view; the agent then treats them as a stranger for the session (no name,
  not asked it again: the brain also holds back the next face_unknown). The Hailo node answers 1 for all
  three "already known" cases and tells them apart only in its message
  (`rainbow_brain/faces.py`). A name saved with a face unlike the one in view
  ("I know a face called Stefanos that looks different") makes the agent ask if
  it is the same person (another angle or light); only after a yes does
  `remember_face(name, same_person=true)` add this view to that name (Hailo
  `append`; the agent's guard drops a same_person the person did not confirm).
  `append` with a face close to someone else's renames them, so it is used only
  after that answer. After a new face is saved the brain collects up to two more
  views itself for 12 s while the person turns their head (the agent asks them
  to). Face events sent while the agent was offline are not lost: when it
  connects, and when a look starts, the faces in view are reported again. Answers
  to the agent's questions skip the local phrase list (Vosk heard "Stefanos" as
  "stop"); say "Rainbow, stop" then.
- **Several people** (`rainbow_brain/faces.py` `Roster`): each face on the
  detections topic has the Hailo tracker's id (`Detection2D.id`, unknown faces
  too; no embedding is published). The id lasts while the face stays in view and
  is new after ~0.5 s out of view (`keep-lost-frames` 8 at 15 fps). `face_unknown`
  starts an exchange with the closest stranger (largest box): the head follows
  that face (`Track.track_id`) and the event names the others in view
  (`others_known`, `others_unknown`); with another stranger the agent asks whom
  to meet first, "the one I am looking at, or the other one", and `switch_face`
  turns to the other one. `save_face` gets the partner's track id
  (`SaveGalleryItem.track_id`, hailo_tappas_ros2 `save-face-track-id`), so their
  face is saved with others in view; without an exchange, `remember_face` saves
  the largest face. A partner's new id (looked away) is adopted when it appears
  within 3 s and 0.3 of the image from where they were, never a face seen beside
  them. Someone coming into view during the exchange is one `face_joined` event
  (by name, or counted when unknown, so an id change is no newcomer): the agent
  says a quick hello and carries on; a known face then gets no `face_seen`. Once
  the extra views are collected, another stranger in view is a `face_unknown`
  with `after: <name>` (the head turns to them). The exchange ends with the look,
  "stop", or the partner out of view for 20 s.
- **Greeting people** (`rainbow_brain/greeting.py`): someone in view (COCO's
  `person`, e.g. legs, or a face) for 1 s while the robot is idle gets one
  look: the brain has the tracker follow "face" (falling back to the body's top),
  for 20 s, then the head centres. The tracker moves the head at the head's
  default speed, 60 deg/s: the owner preferred it to 90 and 200 watching an
  emulated face (2026-11-26; 200 was set when the head moved at 400 deg/s and
  full speed looked jumpy). Face recognition then names them: a
  `face_seen` event with `greet` true, which the agent answers at once with a
  greeting (in local mode the brain says "Hi <name>!"); an unknown face is
  `face_unknown` (asks the name). One look per presence: they must be out of view
  for 10 s to be noticed again; a person is greeted at most once per 10 min. Not
  while driving (the ToF in the head must look ahead), in low battery, or while
  the head follows something asked for; driving, `look` and `track` take the head
  back. `greet_people(false)` ("stop watching", "stop greeting people") switches
  it off for good, also the turn to a caller and the unknown-face question, and
  stops any follow; saved in `<data_dir>/settings.json`, on again with "you can
  watch again" / "start watching". The wake word turns the head to the person in
  view (the tracker finds the face, else the body) for the conversation (45 s).
  The first known face in that look is the caller: their words reach the agent
  with `speaker` (greeted by name, in a fun way, once per session), or, if they
  said only "hey Rainbow", a `caller` event after `caller_wait_s` (5 s) has the
  agent greet them; the walk-by greeting is held back meanwhile.
  "stop" ends any follow, and no look of its own starts until the next wake word
  (follow-ups do not count: noise starts some).

Tested on the Pi on domain 77 with fake Hailo topics: photo in 0.1-0.5 s,
no subscription left behind, one face event per person, the pose estimate.

## Relocalization

AMCL tracks a pose it roughly knows. Lost, it spreads at most 5000 guesses over the
house (covering it at 10 cm x 5 deg takes ~0.3 million), updates only while the robot
moves, and its forgiving laser model (`sigma_hit` 0.2, `z_rand` 0.5: half a scan may
be noise) lets a wrong room look "sure": "roughly" was often another room (the
owner). Yet the scan and the map side by side usually make the pose obvious. So the
brain looks itself, once, and hands AMCL the answer; AMCL keeps tracking.

**From the lidar** (`rainbow_brain/relocalize.py`, built 2026-12-10, v1):

- Every pose of the map where the robot can stand (10 cm x 5 deg, ~0.3 million) is
  scored against one scan, the best 15 refined (3 cm x 1 deg). Each gets two numbers:
  **on walls** (the scan's points on the map's walls, likelihood field, 0-1;
  furniture the map lacks scores nothing) and **through walls** (the share of rays
  passing at least 4 cm into a real wall before their end, impossible at the true
  pose; real walls are the map without blobs under 0.02 m^2, chair and table legs the
  lidar sees between). 3-5 s on the Pi (up to 9 s while it is busy; 15-17 s before the
  wall scores were worked out once per map and the scan's offsets once per heading);
  only scans with >= 100 returns are used (the first ones after the lidar's standby
  have none).
- Accepted: on walls >= 0.7, through walls <= 20 %, and no other passing pose (another
  spot or heading) within 0.15. With an earlier look (another heading, or the same spot
  within 2 min, no pick-up since) each candidate is scored on the earlier looks too,
  where it would have been then by the odometry, averaged (0.65 / 25 %): a spot by
  summer's room that fit only the second look (0.72, 18 %) was taken on 2026-12-10 while
  both looks fit the corridor. Otherwise "ambiguous" or "none". Measured 2026-12-10
  on 10 scans (`test/data/relocalize_scans.json`, the tests): right poses 0.72-0.95 on
  walls and 3-20 % through, wrong ones 0.30-0.68 and 10-68 %; the living room, whose
  walls the sofa, bags and tree hide from the lidar 15 cm off the floor, passes
  nothing (no answer, never a wrong one). Doors open now but closed when mapped and
  gaps under units give right poses their 10-20 % through walls.
- When: AMCL not sure for 3 s at rest (10 s until 2026-12-12: AMCL does not change at
  rest, the wait only delayed it): it relocalizes by itself, turning to confirm as
  when asked (it drove there, so it is on the floor; the owner, 2026-12-10; not over a pose
  someone else sent, e.g. the phone's Set, until the robot moves; nothing
  found: again after 60 s, doubling to 10 min). Not after a pick-up, until it is sure again
  (`/data/rainbow/carried`): on the desk it only woke the lidar (it found nothing there,
  the floor-level map does not fit a scan from desk height), nor after a power-off (the
  kernel's boot id differs from `/data/rainbow/boot_id`: it may have been put anywhere
  meanwhile; the owner, 2026-12-12). A trip asked for while not sure (the phone page's
  place or spot on the map, a spoken "go to ...", the agent's go_to_place) is a person
  asking: it looks around first, then goes.
  Asked by a person, "look around" / "find yourself"
  (they made full turns before) or the phone page's Relocalize button
  (`/brain/relocalize`; since 2026-12-10 it first forgets the position: lost, AMCL's
  global localization, earlier looks dropped; the owner): the pose is
  confirmed by a 30 deg turn there and back (AMCL sure, and the scan fitting at
  AMCL's pose, best within 10 cm and 3 deg); a turn Nav2 refuses ("Collision Ahead":
  something close, seen in the passage) is tried the other way and then half as far;
  none goes: the pose stays sent, unconfirmed, and it asks to be moved a little. AMCL
  close but not yet sure after it: up to 3 turns there and back (sides alternating),
  and a new look sends no new pose where AMCL already agrees (each new pose reset AMCL
  to 0.3 m: on 2026-12-10 sure, rough, sure again). AMCL sure, the scan at its pose
  needs only 0.6 on walls and 25 % through walls (a right pose in the passage scored
  0.70 and failed the search's 0.7, and the global localization that followed threw it
  away; global localization now only when nothing fit and AMCL is lost too). Asked
  while already sure, "look around" only looks, never turns: a clearly better fit is sent,
  else "I already know". Any relocalization that turned ends facing where it started
  (by the odometry's heading; the 45 deg looks again used to leave it turned). Its small
  turns use `free_spin` (no collision check: a person asked, and feet beside the robot
  refused every Nav2 spin, 2026-12-10). Returns under 35 cm are not ignored (tried: on
  the recorded scans it made the living room, which the lidar cannot confirm, come out
  "found").
  Each step is on `/relocalize/status`, shown in a banner on the phone page (with Stop).
  A strong find (`is_strong`: >= 0.8 on walls, <= 12 % through walls, no rival within
  0.2) goes to AMCL as sure (0.1 m, 0.1 rad) with no confirming turn (the owner: it
  had found the spot before turning); 5 of the 9 recorded right finds are strong, the
  wrong find taken on 2026-12-10 (0.72, 18 %) is not. When a person asked, or at rest
  unless it was carried (it may stand on a desk then: a find stays at 0.3 m). Earlier
  looks count only from within 25 cm (turns in place: a look before a 1.2 m trip
  spoiled every candidate).
  Looks after the first re-check the earlier look's candidates where they are now (by
  the odometry; ~1 s on the Pi, the whole map only when none fits: 5-6 s), and every
  candidate is scored on up to 3 earlier looks too, averaged (a look spoiled by legs in
  front no longer decides alone). A run took ~21 s, of which ~5 s turning.
  Before each further look: AMCL sure meanwhile (the turns are motion it uses) and the
  scan fitting at its pose ends it (it kept turning two looks past that).
  Nothing fits: a 45 deg turn and another look, up to 8 (a full circle; 3 gave up too
  easily), then AMCL's global
  localization and "I'm not sure where I am". "Stop" (any of them) ends it before its
  next turn or pose (2026-12-10: a stop 3 s into a look around did not, and it turned). Nothing else turns to
  relocalize (a trip asked for counts as asking), and no trip starts while not sure: the
  robot may have been put on a desk or a bed, where the lidar sees the walls just as well and only a person can
  tell it is safe to move (the owner, 2026-12-10).
- Tried by hand first (2026-12-10, the owner hiding the robot at 5 spots, AMCL lost or
  reset): each time one pose passed, AMCL became sure after the turn, and the scan sat
  on the map's walls by eye. A 30 deg turn moved AMCL's heading 41-46 deg each time,
  and back again: Nav2's spin overshoots or the gyro reads short (to check).

**From photos** (the fallback, v2, not built): the lidar cannot answer in a furnished
room, nor tell a symmetric spot's two headings apart when they tie; a photo can (the
sofa and the tree are the living room). Without a clear lidar answer the brain sends
the agent `relocalize_help` (the lidar's candidates); the agent's matcher would find
the photos most like the current view and ask `check_pose(x, y, yaw)` (the lidar's
two numbers for a pose) before `set_pose_estimate(x, y, yaw)`. Accepting a photo's pose
the lidar does not contradict (few rays through walls) in a room it cannot confirm is
to be designed against such failures. Tried by hand (2026-12-09/10): DINOv2 (patch
mean) put the right photo first for 73 % of photos and in the top 5 for 85 % (one
evening's 44); asked to pick among the top 5, the vision model (Qwen3-VL) did no better
(23/33), never said "none" and was 0.85-0.95 confident right or wrong: not used.

**Photos on the move** (collecting since 2026-12-09):


They replace the place photos (one per place, facing one way). In the brain,
`rainbow_brain/keyframes.py`:

- A camera frame is kept when AMCL is clearly sure (< 0.15 m, < 0.15 rad: on a
  recorded drive AMCL's sure spread had a median of 0.15 m / 0.13 rad, and 0.1 rad
  let 7 % of its updates through, no photos; at least 10 AMCL updates since the last
  `/initialpose`, so a saved or hand-set pose the lidar has not confirmed yet does
  not count, and one within 2 s), the robot turns
  slower than 0.3 rad/s (blur, smeared heading), the head is still and within 10 deg
  of level, and the robot is awake.
- Its pose is the camera's (`camera_link`, so the head's pan counts) in the map when
  the frame was taken: the frame's stamp minus 0.15 s (the Hailo stamps on
  publishing; estimated), AMCL's latest map -> odom (it lags ~0.7 s while driving)
  times the odometry's odom -> camera at that time.
- Photos are kept per slot: a 0.5 m cell and one of 8 camera directions (a -> b and
  b -> a are different views). Two per slot; a new one replaces the one closest in
  brightness (the daylight and lamp-light photos stay). Nothing expires: a room
  visited rarely keeps its photos. A slot takes one photo per 10 min (a pass, or
  standing in it). A whole house is ~1-2 thousand photos of ~16 kB.
- Stored on the Pi in `/data/rainbow/keyframes/<map>/` (`<id>.jpg` and `index.json`:
  x, y, yaw, time, brightness, sharpness, AMCL spread, turn rate, speed), so they are
  collected whether or not the agent runs. A new map starts empty.
- The camera (720p JPEG, 15 Hz) is subscribed raw only while a photo is wanted, and
  30 s after; only kept frames are decoded (~1 a second at most).
- Why no photo is taken is logged at most every 30 s while driving ("photos for
  relocalization: none while driving: ..." / "frame not kept: ...").

## Head

The servos have no position feedback and jump at full speed to whatever angle
they are sent, so the head node (`rainbow_drivers/head_node.py`, its own
supervisor program `rainbow_head`) plans the motion and our ESP firmware runs it:

- The angle moves towards the target with limited speed and acceleration,
  braking to stop on the target; both axes are scaled to arrive together. The
  node sends the ESP one `servo_goal` per new target (each servo's angle, speed
  and acceleration, resent every second); the firmware steps it once per 20 ms
  servo frame, in fractions of a degree (`firmware/main/servo_motion.c`). Before
  (2026-11-25), the node streamed whole degrees at 50 Hz: the servos stepped at
  each degree and the stream beat against their frames, so slow glides (5 to 60
  deg/s, tried with the owner) all looked jerky. With the moves on the ESP
  (2026-11-26, the owner watching 30 deg pans): 10-30 deg/s still jerky (the
  hobby servos' ~1 deg deadband: they move in jumps once the target is a degree
  away), 45-60 better, 90 smoother, 120-150 not jerky but very fast; following
  an emulated face, 60 looked best (90 and 200 tried). The default is 60 deg/s
  for every move, tracking too (accel 4000 deg/s^2: a 30 deg move takes ~0.5
  s); a goal can ask for another speed. The node runs the
  same model (`rainbow_drivers/head_motion.py`, tested without ROS) to know the
  pose; `firmware/test/test_servo_motion.py` checks that the C and Python
  agree. `esp_motion: false` streams whole degrees again (the stock firmware).
- A new target blends in from the current motion, so a stream of targets is one
  continuous movement: `/head/target` (`HeadTarget`, latest wins) is for
  following faces later.
- `/joint_states` follows the commanded angle at 50 Hz while moving (10 Hz at
  rest), `servo_latency_s` late, so the ToF and camera frames are placed with the
  pose the head really had. This matters for the planned ToF + camera fusion
  (the distance of what the camera sees, placed in the map).
- After a move, the head counts as settled only after `settle_base_s` +
  `settle_per_deg_s` x the degrees moved; `/head/moving` is true until then.
- `/head/move` (`MoveHead` action) returns once settled; a new target of any
  kind replaces it, cancelling stops the head where it is. `/head/set_pose`,
  `/head/center` and the old degree topics start a move without waiting.

The brain's `look` uses `/head/move`; `capture_photo` skips frames while
`/head/moving` is true.

**Tracking** (`rainbow_brain/tracker_node.py`, started by the brain's `track`
skill): the tracker follows a target in the detections (any
`vision_msgs/Detection2DArray` topic in `detection_topics`) by sending
`/head/target` with each detection. It aims from the head pose at the time of
the frame (`/joint_states` history), not the current one, so the head's own
motion and the detector's delay do not make it overshoot; `gain` 0.8 damps
noisy boxes, offsets under 1.5 deg are ignored. Targets
(`rainbow_brain/tracking.py`): "face" (anyone; "me", "someone" map to it), a
person's name (face recognition's `face: <name>`), or an object detector's
label ("ball" maps to COCO's "sports ball"). Several matches: the one nearest the
last, or at the start the largest. "face" falls back to a person's body
(COCO's `person`, aimed at the top of the box) when no face is visible. The
head stays still while the target is in a quiet zone in the middle of the view
(8 deg pan, 6 deg tilt off centre). Out of view, the head stays where it is
for 3 s; then the status says lost, the head goes back to the centre and the
agent gets a `track_lost` event. `stop_tracking` and `stop` end tracking and
centre the head; `look` ends it and turns the head where asked. Only the head moves: the robot does not drive after
anything.

The Hailo container runs face recognition and an object detector (COCO's 80
classes: person, sports ball, backpack, cup, ...) in one pipeline, so faces,
known people and those things can be tracked; tracking.py maps everyday words
("ball", "phone") to COCO's names. The camera's FOV (66 x 41 deg, the Camera
Module 3's datasheet) and the frame delay (0.15 s: the Hailo stamps detections
when it publishes them, after the frame was taken) are not measured yet. The
Hailo's boxes are normalized (0-1); a detector sending pixels needs
`normalized_boxes` false. Speed, settle time and latency are estimates until
measured on the robot with the owner watching.

## Build order

1. Places file and data volume, skills, `rainbow_brain` in LOCAL mode, place
   markers in Foxglove.
2. The link in the brain, and the agent's text mode sending raw skill calls.
3. `voice_node`: ReSpeaker, openWakeWord "Rainbow" and "stop", VAD, Vosk,
   router.
4. The agent: Whisper, model with tools, text replies; model selection test.
5. Memory and rolling sessions.
6. Hailo stills and faces (other repo); relocalization: from the lidar (built),
   from photos taken on the move (collecting; the photo fallback next).
7. Head movement controller, then photos in several directions.
8. Recognising voices (later): a pre-trained speaker-embedding model (a few MB,
   e.g. WeSpeaker or 3D-Speaker through sherpa-onnx, pinned) in `rainbow_voice`
   turns each utterance into a voice print and names the closest enrolled
   person, or "unknown", on the utterance. Enrolment by voice ("Rainbow,
   remember my voice"): 5-10 sentences per person through the ReSpeaker, so the
   robot's own noise is in the prints; prints on the data volume. No training.
   Expect: reliable among a few household members from ~2 s of speech, weak on
   a bare "stop", alike voices can mix. Not a security check (a recording fools
   it): for names, per-person memory and cross-checking faces. To discuss: who
   is enrolled and what changes once the speaker is known.

Each step is discussed with the owner before it is built.

## Later (agreed, not designed yet)

- Autonomy: the robot exploring on its own to find and name places.
- Speaking first: greeting recognised faces, reporting failures unprompted.
- Forgetting: a "clean memory" command to delete memories.
- Keeping the Mac awake for the agent (for now, Mac asleep = LOCAL mode).
- Recordings on the robot to improve the wake word models.

## Open questions

