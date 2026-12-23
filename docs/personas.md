# Base and personas

Rainbow changes direction (the owner, 2026-12-23): from a talking assistant to a choice of
**personas** on one **base**. The base is the robot as a platform, with no personality of its
own; a persona decides how the robot reacts and whom it obeys. Two personas to start:

- **Assistant**: the robot as it is today, with the Mac agent (Whisper, the chat model, web
  search, music, Greek, speech, greetings by name).
- **Creature**: no agent and no speech by default. Short chirps, eyes and small head moves,
  instant reactions, fast smooth driving; it knows the owner and nobody else.

The persona is a setting (the phone page, a voice command), kept across restarts. No automatic
fallback: with the Assistant chosen and the Mac off, the robot stays the Assistant (and says so
on the page). The state before this work is tagged `agent-archive`.

## The base

Everything that is the same for every persona:

- **Safety**: stop (voice, the phone, later a hand-up gesture) is never gated; the collision
  monitor, the watchdog, pick-up detection, low battery.
- **Navigation**: Nav2, places, mapping, auto map, relocalization, the saved pose.
- **Power**: sleep and wake (`power_manager`), the lidar and ToF on demand.
- **Camera and privacy** (both personas): faces are never saved automatically and strangers are
  never asked their name; enrolment only on purpose ("Remember me" on the phone page: the owner
  and at most one or two family members) and "forget me"; video leaving the Hailo container has
  the faces of anyone not enrolled blurred; keyframe photos never keep a frame with a person.
- **Identity**: who the owner is, from face recognition (`owner seen within N s`).
- **Contract with the personas**: an event stream (saw a person, saw the owner, lost them, goal
  reached, blocked, picked up, put down, lost, going to sleep, waking, command understood,
  command refused, low battery, ...) and a small set of actions (chirp, eyes, head move, say,
  drive / go to a place, track). A persona uses only these, never the hardware directly. The
  Assistant is tested again only when this contract changes.
- **The phone page** works as now for every persona.

## Phases

Each phase stops for the owner to try it on the robot.

### Phase H: the Hailo's camera outputs (done 2026-12-23)

The Hailo container used to publish one picture: a JPEG with the boxes drawn in, which
rainbow_web decoded again to encode H.264 (ffmpeg, ~19 % of a core on "Fast", ~28 % on
"Sharp", ~12 % of each only decoding the JPEG). Now `hailo_tappas_ros2` offers, each made only
while someone subscribes:

| Topic (`/hailo_face_recognition/...`) | What | For |
|---|---|---|
| `detections` | as before; stamped with the same time as the frame's outputs | brain, tracker, page boxes |
| `video_640`, `video_1280` | H.264 (CompressedImage, format `h264`), no boxes, unknown faces blurred | the phone page, forwarded as is |
| `still/compressed` | JPEG at up to `still_fps` (2), no boxes, unknown faces blurred | brain photos and keyframes, tracker |
| `image_bbx/compressed` | JPEG with boxes, as before (now drawn in Python, unknown faces blurred) | anyone using the Hailo repo alone; the page's JPEG fallback |

`blur_unknown_faces` (live parameter; on in the robot's `hailo_params.yaml`) pixelates every
face the gallery does not recognise, in the Hailo process, before any output is made. The
Hailo knows nothing of owners or personas: the base decides whom it enrols.

rainbow_web forwards the Hailo's H.264 to the page unchanged (no ffmpeg; it falls back to its
own ffmpeg when the Hailo does not publish video, e.g. an older Hailo image) and, when the
page's "Boxes" switch is on, sends each frame's detections just before it; the page draws them
over the picture.

Later in this phase or after: stamps at the camera's capture time (now: when the Hailo's
pipeline is done with the frame, as before, so the tracker's `frame_latency_s` still holds).

### Phase 0: personas and the base without the agent

Done (2026-12-23): the persona setting (`/brain/set_persona`, `rainbow_interfaces/SetPersona`;
the phone page's Robot tab; "creature mode" / "assistant mode"; in `/brain/status`); the
creature switches the agent link off (refused, no events kept, a connected agent dropped);
words the creature does not understand get "Sorry, I didn't catch that." (the assistant
without its agent lists what it can do). What works without the agent, what only half
works and what needs it (an audit of the code, 2026-12-23):

- Works: stop, sleep, place trips, look around, mapping, battery and pick-up phrases,
  quiet mode, greeting a known face, every phone page button.
- Half works: after the wake word the head turns to the caller only once the agent's
  Whisper heard words (`on_heard`); a stranger gets "I don't know you yet" and 45 s of
  head following with nobody asking a name (phase 1 changes this for both personas);
  "follow me", "forget me", "turn left", "where am I" are agent skills only (phases 1 and
  3).
- Needs the agent: free conversation, learning a name by voice, music, web search and
  weather, the chat model looking at photos, the photo help when lost, talking through
  the robot from the phone.

Still to do in this phase: separating the base from the persona logic in the brain (the
event and action contract) comes with phase 2, where the creature's reactions need it.

- The persona setting and switch; the brain runs fully without the Mac agent in the Creature
  (wake word, Vosk commands, stop, sleep, Nav2, places, mapping, relocalization, the page).
  Find what silently depends on the agent and make it work without it, or list what is lost.
- Separate the base from the persona logic in the brain (today the brain and the agent share
  it); define the event and action contract.

### Phase 1: privacy (both personas)

Done (2026-12-23): strangers are not asked their name (brain `ask_strangers` false: no
`face_unknown` events; a visitor gets the usual short look); faces are saved only from the
phone page (Robot tab, People it knows: Remember me with a name, Forget; at most
`max_people` 3), the agent's `remember_face` is refused (`voice_enrolment` false); "forget
me" / "delete my name" work by voice without the agent; no keyframe is kept within 1 s
(`keyframe_person_gap_s`) of the Hailo seeing a person or a face. The faces it knows are in
`/brain/status` (people).

Found on the robot: the Hailo gallery holds only Stefanos (two views) and `people.yaml` only
Stefanos: nobody to delete. Keyframes: 452 photos (7 more are empty files, 0 bytes, likely
the unsynced reboot of 2026-12-13/19), 61 with a person or a face by the Hailo (person
score >= 0.4: mostly legs and feet near the floor, a few look like false detections):
home_live 45 of 314, new_map 13 of 43, home_19-12-26 3 of 95. Their list:
`~/keyframes-with-people-2026-12-23.txt` on the Pi host. Deleted with the 7 empty ones
on the owner's word (2026-12-23, brain stopped meanwhile, index.json entries too): 384
photos left (home_19-12-26 92, home_live 269, new_map 30). The photos kept before 2026-12-23 also have the Hailo's boxes drawn in (they came
from `image_bbx`).

- No asking names, no automatic face saving; visitors are "a person".
- "Remember me" on the phone page (owner + at most two), "forget me" kept.
- List who is in the Hailo gallery and `people.yaml`; delete the rest only after the owner
  confirms.
- Keyframes: never keep a frame in which the Hailo sees a person; count the saved photos that
  contain people and report.

### Phase 2: the Creature's body language

Groundwork done (2026-12-23), nothing wired to events yet: the chirps
(`rainbow_voice/chirps.py`, sine glides with vibrato made in code; `/speech/chirp` plays
one by name; the page's Robot tab has a button for each), and five more eye expressions
(excited, curious, surprised, sleepy, lost; the page's Eyes buttons).

**Proposed table, for the owner to approve or change** (the creature only; the assistant
keeps its speech). Head moves are small (a few degrees), never while driving, and only
when the head is free (not tracking something asked for):

| Event | Chirp | Eyes | Head |
|---|---|---|---|
| Saw a person (a visitor) | curious | curious, then happy | one look (the greeting's), then centre |
| Saw the owner | owner (happy + trill) | excited 2 s, then happy | a small wiggle: pan +-6 deg twice |
| Lost them (left the view) | none | happy | centre |
| Following a face | none | open, pupils following the face left/right | the tracker, as now |
| Goal reached | arrived | happy | a nod: tilt down 5 deg and back |
| Blocked (Nav2 gave up, recovery) | blocked | surprised 2 s | none (driving) |
| Picked up | lifted | surprised | none |
| Put down | put_down | curious 2 s, then happy | none |
| Lost (relocalizing) | lost | lost, until sure | the look-around turn, as now |
| Found where it is | found | happy | none |
| Going to sleep | sleep | sleepy, then off | centre, then tilt down 10 deg |
| Waking | wake | open, then happy | tilt back to level |
| Command understood | yes | happy blink | a nod |
| Command refused (not the owner, phase 3) | no | sad 1 s | a shake: pan +-8 deg twice |
| Low battery | battery_low (once, then every 10 min) | sad | none |
| Wake word heard | none (the voice node's open eyes, as now) | open | turns to the caller (once local: phase 0's note) |

Speech stays available (`say`), off by default in the creature.

- A table first, for the owner to approve: event -> chirp + eyes + head move, for at least the
  events listed under the base's contract. The owner: a happy chirp, excited eyes, a small
  wiggle; anyone else: a polite curious look. Following a face shows in the eyes.
- Chirps generated procedurally (no copied sounds). Text-to-speech kept, off by default.
- Check first what the eyes (HT16K33) can show. Head moves only with the owner watching.

### Phase 3: owner-only commands (Creature)

- Anyone: stop (never gated), the games, a look and a chirp.
- Owner only: come here, follow me, go to a place, auto map, patrol, sleep, settings. Waking is
  for anyone (the Hailo is off while asleep, so the owner cannot be checked).
- The owner's command: the owner's face recognised within the last few seconds (5 s proposed;
  to decide with the owner). Otherwise a polite head shake and chirp. The phone page as now.

### Phase 4: follow me

- Starts only after the owner's face is recognised; then a short-term body appearance
  (re-identification) model on the Hailo keeps the target from behind, through doorways and
  past other people. The snapshot is never saved and is dropped when the follow ends.
- Measure first: the Hailo chip is ~73 % busy and the Pi ~94 % while Nav2 drives.
- Following through Nav2 only (never teleop), at a polite distance, slower near people.

### Later

Gestures with the Hailo's pose model: wave = come here, hand up = stop, point = go there.
