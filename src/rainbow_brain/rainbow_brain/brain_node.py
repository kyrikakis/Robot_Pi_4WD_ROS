"""Rainbow's local brain: skills, places, and the link to the Mac agent.

Design: docs/brain.md. Skills as ROS services and actions, the same skills
for the Mac agent over the link (rainbow_brain.link), and the voice router.
The mode is remote while an agent is connected, local otherwise.

Voice (from rainbow_voice's voice node): /voice/stop stops at once; an
utterance whose command phrase Vosk matched confidently is handled here
(rainbow_brain.commands) and the agent is told; any other utterance goes to
the agent, or, without one, the robot says it can only do simple things.

Every move goes through Nav2 (NavigateToPose, Spin, DriveOnHeading), so it
passes the velocity smoother and the collision monitor; the brain never
publishes cmd_vel. One move runs at a time: a new goal replaces the running one.

Actions (node name brain):
  /brain/go_to_place  rainbow_interfaces/action/GoToPlace  "home" = the place named home
  /brain/turn         rainbow_interfaces/action/Turn       radians, positive = left
  /brain/drive        rainbow_interfaces/action/Drive      metres, forward only
Services:
  /brain/stop         std_srvs/Trigger   cancel every Nav2 goal (not teleop)
  /brain/relocalize   std_srvs/Trigger   the phone page's Relocalize button: forget the
                      position, then work it out from the lidar (turning); returns at once
  /brain/where_am_i   rainbow_interfaces/srv/WhereAmI
  /brain/get_state    rainbow_interfaces/srv/GetState
  /places/save, /places/edit, /places/delete, /places/list
Topics:
  /voice/utterance    rainbow_interfaces/Utterance in; /voice/stop std_msgs/Empty in
  /voice/grammar      std_msgs/String (latched) out: JSON list of command phrases
  /places/pick        geometry_msgs/PoseStamped    Foxglove's pose tool (Places tab)
  /places/markers     visualization_msgs/MarkerArray  places on the map (latched)
  /brain/status       rainbow_interfaces/BrainStatus  for Foxglove: the brain's state,
                      health (ESP messages, Nav2, speech) and the agent's status
                      (from the link), every status_period s and on every change
  /agent/log          rcl_interfaces/Log   the agent's log lines (from the link)
  /speech/play        std_msgs/String out: play_music's song (JSON {url, title,
                      headers}: the agent found it on YouTube); the speech node plays
                      it, pauses it while speaking, and stops it on stop or the wake word
  /lifted             std_msgs/Bool (latched) out: the robot is in someone's hands
  /lidar/wanted       std_msgs/Bool out: a move needs the lidar (lidar_power)
  /brain/goal         geometry_msgs/PoseStamped in: a goal marked on the phone page's map
                      (driven like a trip, with its retries; no "sure" check, as before)
  /brain/trip         std_msgs/String out: JSON {state: retrying | failed, label, text,
                      attempt, retries, map_goal}: a trip trying again, or given up
  /relocalize/status  std_msgs/String (latched) out: JSON {state: active | done | failed |
                      stopped, text, move, round, rounds}: each step of a relocalization,
                      for the phone page's banner
  /power/state        std_msgs/String (latched) in: power_manager's awake/asleep
  /power/interaction  std_msgs/String out: the agent called a skill, or a move,
                      photo or tracking needs Nav2 or the Hailo (wakes the robot)
  /power/sleep        std_srvs/Trigger (client): sleep now, on "go to sleep" / "good
                      night", the agent's sleep skill, or after idle_sleep_s (120 s)
                      with no move, look, person in view, voice, command or
                      /power/interaction (the page's camera view keeps it awake)
Head: look points the head (the head node's /head/move action, which returns once
the head has settled); capture_photo skips frames while /head/moving is true.
track / stop_tracking start and stop the tracker node (/tracker/start, /tracker/stop);
stop and look stop tracking too. A target lost from view becomes a track_lost event.
Camera and faces (the Hailo container, docs/brain.md): capture_photo takes one
frame from photo_topic on demand; recognised faces on faces_topic become
face_seen events, and a face it does not know, steadily in view for unknown_after
seconds, a face_unknown event (the agent then asks the name); remember_face and
forget_face ask the Hailo node to save or delete a face. Several people in view
(faces.Roster, by the Hailo tracker's ids): face_unknown is about the closest
stranger, the head turns to them and the event names the others in view (the agent
asks whom to meet first; switch_face turns to the other one); their face is saved
by its track id, someone coming into view meanwhile is one face_joined event, and
once the face is saved the next stranger in view is a face_unknown (after: name).
set_pose_estimate publishes /initialpose for AMCL (startup localization).
Relocalization (rainbow_brain.relocalize, docs/brain.md "Relocalization"): when AMCL is
not sure, the brain searches the whole map (map_yaml) for the pose that fits one lidar
scan and sends it to AMCL (/initialpose, relocalize_pose_std / relocalize_yaw_std). At
rest (AMCL not sure for relocalize_after_s, not driving) it relocalizes by itself,
turning to confirm as when asked (it drove there itself, so it is on the floor; backing
off relocalize_retry_s, doubling, when nothing fits); not after a pick-up until it is
sure again (<data_dir>/carried): it may stand on a desk; nor after a power-off (the
kernel's boot id is not <data_dir>/boot_id), unless it was driven since (teleop or any
motion on /cmd_vel: a person drove it, so it is on the floor). A goal from the phone
page (a place, a spot on the map, a spoken or the agent's "go to ...") while not sure is
a person asking: it looks around first. Asked by a person ("look
around", or /brain/relocalize: the phone page's Relocalize button, which first forgets
the position) it also confirms: a turn of relocalize_confirm_turn there and back, AMCL
sure, and the scan fitting at AMCL's pose; if nothing fits it turns
relocalize_retry_turn and looks again, relocalize_rounds times, then asks AMCL for
global localization and says it is lost. Without a clear answer a relocalize_help event
(the lidar's candidates) goes to the agent, for a photo fallback (docs/brain.md);
check_pose and set_pose_estimate (x, y, yaw) are its skills. Trips start only once it is
sure (a trip asked for while not sure looks around first); after a pick-up or a power-off
nothing turns to relocalize unless a person asks (a trip or a teleop drive counts): the
robot may have been put on a desk or a bed (the owner, 2026-12-10), where only a person
can tell it is safe.
Photos on the move (rainbow_brain.keyframes, docs/brain.md "Relocalization from
photos"): while AMCL is sure (keyframe_max_pos_std / keyframe_max_yaw_std, at least
keyframe_min_updates AMCL updates since the last /initialpose and one within
keyframe_amcl_fresh_s), the robot turns slower than keyframe_max_turn_rate, the head
is still and level and the robot is awake, a camera frame is kept with the camera's
pose in the map at the moment it was taken (AMCL's latest map -> odom, which lags
while driving, times odom -> camera_link at the frame's stamp minus
keyframe_latency_s), in <data_dir>/keyframes/<map_name>/, one per slot (0.5 m cell,
one of 8 directions) and refresh. The camera is subscribed only while a photo is
wanted, and keyframe_hold_s after.
Persona (docs/personas.md; saved in <data_dir>/settings.json, assistant unless set):
"assistant" is the robot with the Mac agent (Whisper, the chat model, its skills);
"creature" switches the agent off: the link refuses it and keeps no events for it, so
the brain runs in local mode (the local voice commands, the phone page). Switched with
/brain/set_persona (rainbow_interfaces/SetPersona; the phone page) and "creature mode" /
"assistant mode". Shown in /brain/status (persona).
Quiet (off unless switched on; saved in <data_dir>/settings.json): the robot says
nothing on its own, not even the low-battery warning or a call for help; it still
answers for answer_window_s (30 s) after a command or a request (an utterance the
agent gets), and the agent's replies to people (link say with answer true). The wake
word alone and "stop" open no window (stop closes it, without its "Okay."), and
while the agent is away nothing is said for words that are not a command. Switched
with /brain/set_quiet
(std_srvs/SetBool; the phone page's button), "be quiet" / "you can talk" and the
agent's set_quiet skill. The phone page's Say box calls /speech/say itself: it
always speaks.
Greeting people (rainbow_brain.greeting, on unless switched off with the
greet_people skill; saved in <data_dir>/settings.json): someone in view (a person
or a face) for a second while the robot is idle gets one look: the tracker
follows "face" for greet_follow_s, then the head centres. A known face is a
face_seen event the agent answers with a greeting (in local mode the brain says
hi itself); an unknown one is face_unknown. Driving, a look or track asked for,
or low battery take the head back.
Talk through the robot (/web/talk, rainbow_interfaces/Utterance, from the phone page):
sent to the agent as an utterance with relay true; its Whisper writes it out and the
robot says the text (no model). Needs the agent (remote mode).
Stop (the stop word, "stop", the agent's stop, the phone's STOP) and "stop following"
also switch greeting people off, saved: nobody is followed or looked at until "look out
for people", "watch me", a track request or the phone's "Look out for people"
(/brain/set_greet_people, std_srvs/SetBool).
The wake word alone does nothing visible (music and the TV set it off: 0.56-0.70 at
0.4, 2026-12-13): once the agent's Whisper hears real words after it ("heard"), the
head looks for the caller, greeting people on or off: someone in view is followed
(body, then face); nobody: the head looks left and right for them first. Not a
greeting look: no greeting, no stranger asked. During a trip it stops the trip first
(any Nav2 goal; teleop is not stopped, the look waits). Local Vosk commands act alone.
When the agent ends a conversation (its last reply with listen false), the head stops
following the person once that reply is said, and centres; kept when that last request
was itself to follow ("watch me").
Driving (a move of ours, or motion on /cmd_vel within drive_hold_s, 3 s: teleop,
anyone's Nav2 goal, recovery spins) centres the head and stops any tracking; no
looks at people, and track or look (other than straight ahead) are refused.
Low battery (rainbow_brain.battery: <= 7.0 V for 30 s, until >= 7.6 V for 1 min):
every motion is cancelled and refused, the head centred, battery_stop_programs
stopped with supervisorctl (no dock yet, so driving is pointless and Nav2's CPU
is wasted), and every battery_repeat_s the robot says it is out of battery with
sad eyes; a battery_low event goes to the agent. Once charged the stopped
programs start again (battery_ok event).
Trips (to a place, or a goal on the phone's map) are tried again up to trip_retries
times when Nav2 gives up (the costmaps cleared first, trip_retry_wait_s later) or the
position was lost on the way (then relocalized, turning: it was driving, so it is on
the floor); never when someone stopped it, a new goal replaced it, or it was picked up.
Nav2 is called over its services only, as before: no feedback is decoded.
Picked up (lift_enabled; only while the motors are off: no motion on /cmd_vel and no
move of ours for lift_rest_s; rainbow_brain.lift, from /bno055/imu: rises > lift_rise_m or
tilts > lift_tilt_deg; put down when it lands, coming down and braking to a stop,
then quiet for lift_land_quiet_s, or after lift_still_s still): every motion is
cancelled and refused, /lifted (latched) is true, so the lidar goes to standby,
the robot says one of lift_phrases ("Wheee!") and a lifted event goes to the
agent. Put down: it says one of put_down_phrases, AMCL starts global
localization again (the location is lost) and a put_down event goes to the
agent (the agent does not speak on either); the robot
does not move by itself, the next move or "look around" relocalizes.
Lidar (lidar_power in rainbow_drivers keeps it in standby unless needed): every
move asks for it on /lidar/wanted (at least once a second) and waits up to
lidar_wait_s for the first scan before Nav2 gets the goal.
Sleep (power_manager in rainbow_drivers pauses Nav2 and stops the Hailo after
5 min without interaction): a move, a photo or tracking first wakes the robot
and waits up to power_wait_s for /power/state "awake".
Reads: TF map -> base_footprint, /amcl_pose, /initialpose, /battery, /bno055/imu,
/cmd_vel (to know whether the robot is commanded to move); /scan and /odom_raw only for their
arrival times (not deserialized)
Link: WebSocket on link_port (8766); token in <data_dir>/link_token.

Places are stored in <data_dir>/places/<map_name>.yaml (rainbow_brain.places).

While mapping (the mapper's /maps/state) SLAM has the map and the pose: map goals go
without AMCL's "sure", there is no relocalization and no photos, and on a new map no
trips to places (its frame is not the places' map). The mapper restarts the brain when
mapping ends or the map in use changes (map_name, map_yaml: the active map).
"""

import asyncio
import base64
from collections import deque
import json
import math
import os
import subprocess
import threading
import time

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from hailo_msgs.srv import DeleteGalleryItem, SaveGalleryItem
from nav2_msgs.action import DriveOnHeading, NavigateToPose, Spin
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry
from rainbow_brain.battery import BatteryMonitor
from rainbow_brain.commands import parse, phrases
from rainbow_brain.faces import detection_count, framed, Roster, save_outcome
from rainbow_brain.goal_client import GoalClient
from rainbow_brain.greeting import Attention
from rainbow_brain.keyframes import KeyframeStore, measure
from rainbow_brain.lift import LIFT_PHRASES, LiftDetector, pick_phrase, PUT_DOWN_PHRASES
from rainbow_brain.nav_errors import describe as describe_nav2_error
from rainbow_brain.link import LinkServer, load_token
from rainbow_brain.people import People
from rainbow_brain.places import PlaceStore
from rainbow_brain.relocalize import (angle_diff, compose, decide, inverse, is_strong,
                                      local_candidates, MapMatcher, Result, scan_points,
                                      with_views)
from rainbow_brain.tap import Tap
from rainbow_interfaces.action import Drive, GoToPlace, MoveHead, Turn
from rainbow_interfaces.msg import (AgentStatus, BrainStatus, Place as PlaceMsg, TrackerStatus,
                                    Utterance)
from rainbow_interfaces.srv import (DeletePlace, EditPlace, GetState, ListPlaces, SavePlace, Say,
                                    FaceName, SetExpression, SetPersona, Track, WhereAmI)
from rcl_interfaces.msg import Log
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rclpy.task import Future
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, Imu, LaserScan
from std_msgs.msg import Bool, Empty, String, UInt16
from std_srvs.srv import Empty as EmptySrv, SetBool, Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray
from visualization_msgs.msg import Marker, MarkerArray

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)

# Nav2 actions cancelled by stop
BATTERY_EMPTY = 'my battery is empty, so I am not driving; please charge me'
CARRIED = 'someone is holding me, so I am not driving; put me down first'
NAV2_ACTIONS = ['navigate_to_pose', 'navigate_through_poses', 'follow_path', 'spin',
                'free_spin', 'drive_on_heading', 'backup', 'assisted_teleop', 'wait']

# forget_face's names for the one talking ("forget me", "delete my name")
PERSONAS = ('assistant', 'creature')     # docs/personas.md
SELF_NAMES = ('', 'me', 'myself', 'my name', 'my face')


LOG_LEVELS = {'debug': Log.DEBUG, 'info': Log.INFO, 'warn': Log.WARN,
              'warning': Log.WARN, 'error': Log.ERROR}


def read_text(path):
    """A small file's text, stripped; None if it cannot be read."""
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return None


def agent_status_msg(status, connected, stamp=None):
    """Build an AgentStatus from the agent's dict: known fields only, wrong types skipped."""
    msg = AgentStatus(connected=connected)
    if stamp is not None:
        msg.stamp = stamp
    for name, kind in AgentStatus.get_fields_and_field_types().items():
        if name in ('stamp', 'connected') or name not in status:
            continue
        try:
            if kind == 'string':
                value = str(status[name])
            elif kind == 'boolean':
                value = bool(status[name])
            elif kind.startswith('uint'):
                value = min(max(int(status[name]), 0), 2**32 - 1)
            elif kind in ('float', 'double'):
                value = float(status[name])
            else:
                continue
        except (TypeError, ValueError):
            continue
        setattr(msg, name, value)
    return msg


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def to_msg(place):
    return PlaceMsg(name=place.name, x=place.x, y=place.y, yaw=place.yaw, room=place.room,
                    description=place.description, source=place.source,
                    confirmed=place.confirmed)


def to_dict(place):
    return {'name': place.name, 'room': place.room, 'description': place.description,
            'confirmed': place.confirmed}


class BrainNode(Node):

    def __init__(self):
        super().__init__('brain')
        self.data_dir = self.declare_parameter('data_dir', '/data/rainbow').value
        self.map_name = self.declare_parameter('map_name', '').value
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        # A place within this distance counts as "near" (m)
        self.near_distance = self.declare_parameter('near_distance', 1.5).value
        # Longest straight drive allowed (m), and its speed (m/s)
        self.max_drive = self.declare_parameter('max_drive', 1.0).value
        self.drive_speed = self.declare_parameter('drive_speed', 0.15).value
        # A Foxglove pick older than this is not used by /places/save (s)
        self.pick_max_age = self.declare_parameter('pick_max_age', 300.0).value
        # The link to the Mac agent; 0 turns it off
        self.link_port = self.declare_parameter('link_port', 8766).value
        # A local voice command needs at least this Vosk confidence
        self.command_confidence = self.declare_parameter('command_confidence', 0.8).value
        # The Hailo container's camera and face recognition
        self.photo_topic = self.declare_parameter(
            'photo_topic', '/hailo_face_recognition/still/compressed').value
        self.photo_width = self.declare_parameter('photo_width', 640).value
        faces_topic = self.declare_parameter(
            'faces_topic', '/hailo_face_recognition/detections').value
        # Seconds before the same face is announced to the agent again
        self.face_repeat = self.declare_parameter('face_repeat', 600.0).value
        self.faces_seen = {}
        # A face it does not know, in view this long (gaps under 1 s), becomes a
        # face_unknown event, at most once per face_repeat
        self.unknown_after = self.declare_parameter('unknown_after', 3.0).value
        # Privacy (docs/personas.md, phase 1): strangers are not asked their name (no
        # face_unknown events: a visitor is just a person); faces are saved only on
        # purpose, from the phone page (/brain/remember_face), at most max_people names;
        # voice_enrolment true lets the agent's remember_face save them again
        self.ask_strangers = self.declare_parameter('ask_strangers', False).value
        self.voice_enrolment = self.declare_parameter('voice_enrolment', False).value
        self.max_people = self.declare_parameter('max_people', 3).value
        self.unknown_since = None
        self.unknown_last = -1e9
        self.unknown_asked = -1e9
        # Who it is getting to know (the face it asked the name of) and who else is in
        # view, by the Hailo tracker's ids; on_faces runs on the inputs thread
        self.roster = Roster()
        self.roster_lock = threading.Lock()
        # Latest box of each face by track id: (x, y, w, h, monotonic time), to ask a
        # stranger's name and save a face only once it is whole in the picture
        self.face_boxes = {}
        self.frame_wait = self.declare_parameter('frame_wait_s', 3.0).value
        # Who it met and when, kept across restarts; a name greeted once per
        # greet_gap_s (the owner: 1 h)
        self.people = People(os.path.join(self.data_dir, 'people.yaml'),
                             self.declare_parameter('greet_gap_s', 3600.0).value)
        self.head_owner = None      # 'greeting' while its look drives the tracker, else 'other'
        self.attention = Attention(
            notice_after=self.declare_parameter('greet_notice_s', 1.0).value,
            follow_for=self.declare_parameter('greet_follow_s', 20.0).value,
            gone_after=self.declare_parameter('greet_gone_s', 10.0).value)
        # A look that turns into a conversation (greeting, asking a name) lasts this long
        self.greet_talk_s = self.declare_parameter('greet_talk_s', 45.0).value
        self.settings_path = os.path.join(self.data_dir, 'settings.json')
        self.greet = self.load_settings().get('greet_people', True)
        # Quiet: speak only to answer (see the module docstring)
        self.quiet = bool(self.load_settings().get('quiet', False))
        # The persona (docs/personas.md): the creature has no agent
        self.persona = self.load_settings().get('persona', 'assistant')
        if self.persona not in PERSONAS:
            self.persona = 'assistant'
        self.answer_window = self.declare_parameter('answer_window_s', 30.0).value
        self.last_asked = -1e9          # the wake word or an utterance (monotonic s)
        self.track_asked = -1e9         # the agent's last track request (monotonic s)
        # The wake word's look around for the caller: a token (None = not looking);
        # each pose is (pan deg, + left; up deg), held call_search_dwell_s
        self.call_search = None
        self.call_search_poses = ((35.0, 10.0), (-35.0, 10.0))
        self.call_search_dwell = self.declare_parameter('call_search_dwell_s', 1.5).value
        # A conversation runs from the wake word until the agent ends it or nobody (the
        # person or the robot) has spoken for conversation_quiet_s; then the head stops
        # following the person (the agent did not always end it: "Ok, thanks" got
        # "You're welcome", and the head followed on for 30 s)
        self.conversation_open = False
        self.heard_since_wake = False   # an utterance since the last wake word
        self.call_looked = True         # the caller looked for since the last wake word
        self.talk_at = -1e9             # the last speech either way (monotonic s)
        self.reply_due = None           # an utterance sent to the agent, no reply yet
        self.conversation_quiet = self.declare_parameter(
            'conversation_quiet_s', 15.0).value
        # Relocalization from the lidar (see the module docstring); localizing: one runs
        self.localizing = False
        param_ = self.declare_parameter
        self.map_yaml = param_('map_yaml', '').value
        # 3 s, as drive_hold_s: AMCL does not change its mind at rest, so a longer wait
        # only delayed the search (10 s until 2026-12-12, the owner)
        self.reloc_after = param_('relocalize_after_s', 3.0).value
        # Lost outright (AMCL's global localization: a map switch, no saved pose) there is
        # nothing to wait for: this soon instead, with the lidar woken meanwhile
        self.reloc_after_lost = param_('relocalize_after_lost_s', 2.0).value
        self.reloc_soon = False         # about to relocalize at rest: the lidar spins up
        self.reloc_retry = param_('relocalize_retry_s', 60.0).value
        # Looks, 45 deg apart: a full circle (3 gave up too easily, 2026-12-10)
        self.reloc_rounds = param_('relocalize_rounds', 8).value
        self.reloc_min_on_walls = param_('relocalize_min_on_walls', 0.7).value
        self.reloc_max_through = param_('relocalize_max_through', 0.2).value
        self.reloc_margin = param_('relocalize_margin', 0.15).value
        self.reloc_pose_std = param_('relocalize_pose_std', 0.3).value
        self.reloc_yaw_std = param_('relocalize_yaw_std', 0.2).value
        self.reloc_confirm_turn = param_('relocalize_confirm_turn', 0.52).value   # 30 deg
        # A strong find (relocalize.is_strong) goes to AMCL as sure, with no confirming turn
        self.reloc_strong_std = param_('relocalize_strong_std', 0.1).value
        self.reloc_retry_turn = param_('relocalize_retry_turn', 0.79).value       # 45 deg
        self.matcher = None             # MapMatcher, loaded in the background at start
        self.unsure_since = None        # AMCL not sure since (monotonic s)
        self.reloc_last = -1e9          # the last relocalization started
        self.reloc_backoff = self.reloc_retry
        self.reloc_rest_pose = False    # a pose sent at rest, waiting for the robot to move
        self.reloc_rest_pose_at = 0.0
        self.own_pose_stamps = deque(maxlen=10)     # our /initialpose messages
        self.reloc_stopped = False      # stop asked during a relocalization
        self.laser_offsets = {}         # scan frame: its pose (x, y, yaw) on base_frame
        self.reloc_found = None         # the pose the last search found (x, y, yaw)
        # The last looks' scans, for the next to agree with: [(ranges, angles, laser,
        # odometry pose, monotonic s)], up to 4; and the last look's candidates [(pose,
        # odometry pose, monotonic s)], which the next look re-checks instead of the whole
        # map; forgotten on a pick-up and after relocalize_view_s
        self.reloc_views = []
        self.reloc_pool = []
        self.reloc_view_s = param_('relocalize_view_s', 120.0).value
        # /brain/status every this many seconds (and on every change)
        status_period = self.declare_parameter('status_period', 1.0).value
        if not self.map_name:
            raise RuntimeError('map_name is not set (brain.launch.py takes it from the '
                               'localization config)')

        # local: no agent connected; remote: the agent decides
        self.mode = 'local'
        self.places = PlaceStore(self.data_dir, self.map_name, self.get_logger().warning)
        self.places_lock = threading.Lock()
        self.get_logger().info(
            f'{len(self.places.places)} places for map {self.map_name} in {self.places.path}')

        self.group = ReentrantCallbackGroup()
        # Frequent inputs (/tf ~40 Hz, the IMU 50 Hz, /cmd_vel and /odom_raw 20 Hz, the
        # Hailo's detections 15 Hz, one per camera frame even with nobody in view) go to
        # a second node with its own single-threaded executor (spin_inputs). On this node
        # every message woke the multi-threaded executor, which rebuilds its wait set over
        # all of the brain's ~70 entities in Python each time: ~23% of a core (2026-11-26).
        self.inputs = rclpy.create_node('brain_inputs')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self.inputs)

        self.amcl = None
        # Put down since AMCL's last pose: its global reset publishes nothing until it next
        # updates, so that pose (and "sure") stayed, at the floor spot, on a desk (2026-12-10).
        # A marker file keeps it across restarts of the brain
        # (the put-down time: AMCL's latched old pose, received at start, does not count)
        self.stale_marker = os.path.join(self.data_dir, 'amcl_stale')
        self.stale_since = None         # ROS time (s) of the put-down
        try:
            with open(self.stale_marker) as f:
                self.stale_since = float(f.read().split()[0])
        except (OSError, ValueError, IndexError):
            pass
        self.amcl_stale = self.stale_since is not None
        # Carried (put down since the robot was last sure): no relocalization at rest, it may
        # stand on a desk (the owner, 2026-12-10); a person asks ("look around", the button).
        # Ends once AMCL is sure, or once driven (check_relocalize); a marker keeps it across
        # restarts of the brain
        self.carried_marker = os.path.join(self.data_dir, 'carried')
        self.carried = os.path.exists(self.carried_marker)
        self.carried_at = time.monotonic()  # motion on /cmd_vel after this ends it
        # Powered off since the last start: where it was put meanwhile is unknown (a desk?),
        # so carried too (the owner, 2026-12-12: it searched and turned right after a boot).
        # The kernel's boot id changes at a reboot, not when the brain or container restarts
        boot_id = read_text('/proc/sys/kernel/random/boot_id')
        boot_marker = os.path.join(self.data_dir, 'boot_id')
        if boot_id and boot_id != read_text(boot_marker):
            self.get_logger().info('started after a power-off: no relocalization at rest '
                                   'until a person asks or AMCL is sure')
            self.set_carried(True)
            try:
                with open(boot_marker, 'w') as f:
                    f.write(boot_id + '\n')
            except OSError as e:
                self.get_logger().warning(f'cannot update {boot_marker}: {e}')
        self.battery = None
        param = self.declare_parameter
        self.battery_monitor = BatteryMonitor(
            low_volts=param('battery_low_volts', 7.0).value,
            low_for=param('battery_low_seconds', 30.0).value,
            ok_volts=param('battery_ok_volts', 7.6).value,
            ok_for=param('battery_ok_seconds', 60.0).value)
        self.battery_repeat = param('battery_repeat_s', 120.0).value
        # Supervisor programs stopped in low-battery mode, in the order to start them
        # again (the map before Nav2)
        self.battery_programs = list(param(
            'battery_stop_programs',
            ['rainbow_localization', 'rainbow_tof', 'rainbow_slam',
             'rainbow_navigation']).value)
        self.low_battery = False
        self.battery_stopped = []       # those of them that were running
        self.battery_timer = None
        # Picked up (rainbow_brain.lift)
        # 30 cm and 30 deg (the owner, 2026-11-28: driving was taken for a pick-up at
        # 10/12 cm and 20 deg;
        # 5 cm before 2026-11-26, when hand lifts read 5-6 cm right at it)
        self.lift = LiftDetector(rise_m=param('lift_rise_m', 0.30).value,
                                 rise_moving_m=param('lift_rise_moving_m', 0.30).value,
                                 tilt_deg=param('lift_tilt_deg', 30.0).value,
                                 still_s=param('lift_still_s', 1.0).value,
                                 land_quiet_s=param('lift_land_quiet_s', 0.25).value)
        self.lifted = False
        # Said when picked up / put down (a random one, not the last again); [] = quiet
        self.lift_phrases = list(param('lift_phrases', LIFT_PHRASES).value)
        self.put_down_phrases = list(param('put_down_phrases', PUT_DOWN_PHRASES).value)
        self.last_phrase = None
        self.last_motion = None         # when /cmd_vel last asked for motion (monotonic s)
        self.lifted_pub = self.create_publisher(Bool, '/lifted', LATCHED)
        self.lifted_pub.publish(Bool(data=False))
        # Only while the motors are off (since 2026-12-10): from 2026-11-28 it was off,
        # turning in place and driving were taken for pick-ups many times a drive (a
        # full turn in place read "rose 30 cm": the rise estimate drifts while the robot
        # moves). While moving and lift_rest_s after, the IMU is ignored; at rest the
        # detector starts afresh (its resting attitude is the new surface). Off,
        # /lifted stays false and the IMU is not read.
        self.lift_enabled = param('lift_enabled', True).value
        self.lift_rest = param('lift_rest_s', 2.0).value
        # The BNO055 only (the owner, 2026-12-10): a ToF test (the floor seen 8 cm low while
        # driving) stopped auto map three times in 12 s with nobody touching the robot
        if self.lift_enabled:
            self.inputs.create_subscription(Imu, param('imu_topic', '/bno055/imu').value,
                                            self.on_imu, qos_profile_sensor_data)
        self.inputs.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 10)
        self.global_localization_client = self.create_client(
            EmptySrv, '/reinitialize_global_localization')
        # The lidar for moves (lidar_power): wait this long for the first scan
        self.lidar_wait = param('lidar_wait_s', 8.0).value
        self.lidar_users = 0            # moves running or about to (they need the lidar)
        self.lidar_wanted_pub = self.create_publisher(Bool, '/lidar/wanted', 10)
        self.create_timer(1.0, self.publish_lidar_wanted)
        # Sleep (power_manager): wait this long for Nav2 (started again, ~10-20 s) and the
        # Hailo to wake
        self.power_wait = param('power_wait_s', 60.0).value
        self.power_state = None         # None: no power_manager, everything on
        self.interaction_pub = self.create_publisher(String, '/power/interaction', 10)
        self.create_subscription(String, '/power/state', self.on_power_state, LATCHED)
        # Sleeping on request (voice, the agent's sleep skill) and when nothing goes on
        # for idle_sleep_s (0: never; power_manager still sleeps after its own timeout)
        self.sleep_client = self.create_client(Trigger, '/power/sleep', callback_group=self.group)
        self.idle_sleep = param('idle_sleep_s', 120.0).value
        self.last_busy = time.monotonic()
        self.sleep_asked = -1e9
        self.sensors_active = False
        self.create_subscription(String, '/power/interaction', lambda _m: self.busy(), 10,
                                 callback_group=self.group)
        self.create_subscription(Bool, '/sensors/active', self.on_sensors_active, LATCHED,
                                 callback_group=self.group)
        self.create_subscription(Empty, '/voice/wake', self.on_wake, 10,
                                 callback_group=self.group)
        # A recording dropped (nobody spoke after the wake word): the look ends at once
        self.create_subscription(String, '/voice/nothing', self.on_voice_nothing, 10,
                                 callback_group=self.group)
        self.create_timer(5.0, self.check_idle_sleep, callback_group=self.group)
        self.pick = None
        self.pick_time = None
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, LATCHED)
        self.create_subscription(UInt16, '/battery', self.on_battery, qos_profile_sensor_data)
        # Health: when the ESP's messages last arrived (monotonic s); raw, never decoded
        self.started = time.monotonic()
        self.arrived = {'battery': None, 'scan': None, 'odom': None}
        # Also take_scan's: a subscription made and destroyed per scan raced the
        # multi-threaded executor's wait set and killed the brain (2026-12-10, rclpy
        # InvalidHandle "destruction was requested"); decoded only while one is wanted
        self.scan_lock = threading.Lock()
        self.scan_wanted = 0
        self.scan_msg = None
        self.inputs.create_subscription(LaserScan, '/scan', self.on_scan_raw,
                                        qos_profile_sensor_data, raw=True)
        self.inputs.create_subscription(Odometry, '/odom_raw', lambda _: self.mark('odom'),
                                        qos_profile_sensor_data, raw=True)
        self.last_event = ''
        self.last_command = ''
        # The agent's last status (from the link) and when it arrived
        self.agent_lock = threading.Lock()
        self.agent_status = {}
        self.agent_stamp = None
        self.status_pub = self.create_publisher(BrainStatus, '/brain/status', LATCHED)
        self.agent_log_pub = self.create_publisher(Log, '/agent/log', 50)
        self.create_timer(status_period, self.publish_status)
        self.create_timer(1.0, self.update_attention)
        # Driving (a move of ours, or any motion on /cmd_vel within drive_hold_s: teleop,
        # anyone's Nav2 goal, recovery spins): the head stays centred, no looks at people
        # (the owner, 2026-12-08: looking around while driving is dangerous)
        self.drive_hold = param('drive_hold_s', 3.0).value
        self.was_driving = False
        self.create_timer(0.2, self.check_driving)
        self.create_subscription(PoseStamped, '/places/pick', self.on_pick, 10)
        self.create_subscription(PoseStamped, '/brain/goal', self.on_map_goal, 10,
                                 callback_group=self.group)
        self.trip_pub = self.create_publisher(String, '/brain/trip', 10)
        self.trip_retries = param('trip_retries', 2).value
        self.trip_retry_wait = param('trip_retry_wait_s', 5.0).value
        self.stop_count = 0             # stops so far: a trip stopped is not tried again
        self.clear_clients = [
            self.create_client(ClearEntireCostmap, name, callback_group=self.group)
            for name in ('/global_costmap/clear_entirely_global_costmap',
                         '/local_costmap/clear_entirely_local_costmap')]
        self.markers_pub = self.create_publisher(MarkerArray, '/places/markers', LATCHED)
        self.grammar_pub = self.create_publisher(String, '/voice/grammar', LATCHED)
        # The agent's decision after a reply: go on listening or end the conversation
        self.listen_pub = self.create_publisher(Bool, '/voice/listen', 10)
        self.speech_stop_pub = self.create_publisher(Empty, '/speech/stop', 10)
        self.play_pub = self.create_publisher(String, '/speech/play', 10)
        # After "stop": the agent's late replies are not spoken (hush), and the next one
        # ends the conversation (end); both until the next wake word
        self.hush_until = 0.0
        self.end_until = 0.0
        # Who called (the wake word): the first known face seen in the following seconds,
        # for the agent's greeting by name ({'at', 'name', 'done'} or None)
        self.caller = None
        self.caller_wait = self.declare_parameter('caller_wait_s', 5.0).value
        # The phone page's "talk through the robot": the agent's Whisper writes it out
        # and the robot says it (no model; spoken even when quiet)
        self.create_subscription(Utterance, '/web/talk', self.on_web_talk, 10,
                                 callback_group=self.group)
        self.create_subscription(Utterance, '/voice/utterance', self.on_utterance, 10,
                                 callback_group=self.group)
        self.create_subscription(Empty, '/voice/stop', self.on_voice_stop, 10,
                                 callback_group=self.group)
        # On brain_inputs (15 Hz); on_faces already ran on worker threads (reentrant
        # group), so its calls (emit, say, attention) are no new concurrency there
        self.inputs.create_subscription(Detection2DArray, faces_topic, self.on_faces_raw,
                                        qos_profile_sensor_data, raw=True)
        self.initialpose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        self.reloc_pub = self.create_publisher(String, '/relocalize/status', LATCHED)
        # The head node's state: no photos while it moves or settles
        self.head_moving = False
        self.create_subscription(Bool, '/head/moving', self.on_head_moving, LATCHED)
        # Photos on the move for relocalization (see the module docstring)
        self.amcl_updates = 0           # /amcl_pose messages since the last /initialpose
        self.amcl_at = None             # when the last one arrived (monotonic s)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose',
                                 self.on_initialpose, 10, callback_group=self.group)
        self.keyframes = None
        if param('keyframes_enabled', True).value:
            self.keyframes = KeyframeStore(
                os.path.join(self.data_dir, 'keyframes'), self.map_name,
                cell_m=param('keyframe_cell_m', 0.5).value,
                headings=param('keyframe_headings', 8).value,
                per_slot=param('keyframe_per_slot', 2).value,
                refresh_s=param('keyframe_refresh_s', 600.0).value,
                warn=self.get_logger().warning)
            self.get_logger().info(f'{len(self.keyframes.photos)} photos for relocalization '
                                   f'in {self.keyframes.dir}')
        # Stricter than 'sure' (0.25 m, 0.2 rad): a photo tagged with a wrong pose would
        # send the robot to the wrong place later. A 221 s drive (2026-12-09), AMCL sure:
        # spread median 0.15 m / 0.13 rad, best 0.08 / 0.08; 0.1 rad passed 7 % of its
        # updates (no photos), 0.15 rad 45 %
        self.kf_max_pos_std = param('keyframe_max_pos_std', 0.15).value
        self.kf_max_yaw_std = param('keyframe_max_yaw_std', 0.15).value
        self.kf_min_updates = param('keyframe_min_updates', 10).value
        self.kf_amcl_fresh = param('keyframe_amcl_fresh_s', 2.0).value
        # Turning blurs the frame and smears its heading (rad/s)
        self.kf_max_turn_rate = param('keyframe_max_turn_rate', 0.3).value
        self.kf_max_tilt = math.radians(param('keyframe_max_tilt_deg', 10.0).value)
        # The Hailo stamps a frame on publishing: it was taken about this much earlier
        # (estimated, like the tracker's frame_latency_s)
        self.kf_latency = param('keyframe_latency_s', 0.15).value
        # No photo within this many seconds of the Hailo seeing a person or a face
        self.kf_person_gap = param('keyframe_person_gap_s', 1.0).value
        self.person_stamps = deque(maxlen=90)   # detections with someone (ns, ROS time)
        self.kf_hold = param('keyframe_hold_s', 30.0).value
        self.camera_frame = param('camera_frame', 'camera_link').value
        self.odom_frame = param('odom_frame', 'odom').value
        self.kf_lock = threading.Lock()
        self.kf_want = False            # the next camera frame is wanted
        self.kf_frame = None            # a wanted frame (serialized), kept at the next tick
        # The camera only while a photo or a keyframe is wanted, raw (720p JPEGs at 15 Hz:
        # only the frame kept is deserialized), on a node of its own (rainbow_brain.tap)
        self.photo_lock = threading.Lock()
        self.photo_wanted = 0
        self.photo_raw = None
        self.camera_tap = Tap('brain_camera', CompressedImage, self.photo_topic,
                              qos_profile_sensor_data, self.on_camera_raw)
        self.kf_wanted_at = -1e9
        self.kf_new = 0                 # photos kept since start
        if self.keyframes is not None:
            self.create_timer(param('keyframe_period_s', 1.0).value, self.keyframe_tick,
                              callback_group=self.group)
        if param('relocalize_enabled', True).value and self.map_yaml:
            threading.Thread(target=self.load_matcher, daemon=True).start()
            self.create_timer(1.0, self.check_relocalize, callback_group=self.group)
        # Mapping (the mapper, /maps/state): SLAM has the map and the pose, not AMCL. No
        # relocalization or photos then; a new map has a frame of its own, so no trips
        # to places either. {'kind': 'new' | 'continue', 'base'} while mapping, else None
        self.map_session = None
        self.create_subscription(String, '/maps/state', self.on_maps_state, LATCHED,
                                 callback_group=self.group)
        self.tracking_lost = False
        self.tracking = ''          # what the head follows ('' = nothing)
        self.create_subscription(TrackerStatus, '/tracker/status', self.on_tracker_status,
                                 LATCHED, callback_group=self.group)

        # The running move: {'label', 'handle' (ours, or None from the link),
        # 'nav' (Nav2's), 'replaced'}
        self.lock = threading.Lock()
        self.current = None

        g = {'callback_group': self.group}
        # Nav2's actions over their services only: an ActionClient decodes every
        # feedback message of every goal (navigate_to_pose: 100 a second), see goal_client
        self.nav_client = GoalClient(self, NavigateToPose, 'navigate_to_pose', **g)
        self.spin_client = GoalClient(self, Spin, 'spin', **g)
        # Nav2's second behaviour server (nav2.yaml): no collision check, past the collision
        # monitor; for relocalization's small turns, which a person asked for
        self.free_spin_client = GoalClient(self, Spin, 'free_spin', **g)
        self.drive_client = GoalClient(self, DriveOnHeading, 'drive_on_heading', **g)
        self.head_client = ActionClient(self, MoveHead, '/head/move', **g)
        self.track_client = self.create_client(Track, '/tracker/start', **g)
        self.untrack_client = self.create_client(Trigger, '/tracker/stop', **g)
        self.cancel_clients = [self.create_client(CancelGoal, f'{a}/_action/cancel_goal', **g)
                               for a in NAV2_ACTIONS]
        self.say_client = self.create_client(Say, '/speech/say', **g)
        self.eyes_client = self.create_client(SetExpression, '/eyes/set_expression', **g)
        self.center_client = self.create_client(Trigger, '/head/center', **g)
        self.save_face_client = self.create_client(
            SaveGalleryItem, '/hailo_face_recognition/save_face', **g)
        self.delete_face_client = self.create_client(
            DeleteGalleryItem, '/hailo_face_recognition/delete_face', **g)

        cancel = {'cancel_callback': self.on_cancel_request, **g}
        self.action_servers = [
            ActionServer(self, GoToPlace, '~/go_to_place', self.execute_go_to_place, **cancel),
            ActionServer(self, Turn, '~/turn', self.execute_turn, **cancel),
            ActionServer(self, Drive, '~/drive', self.execute_drive, **cancel),
        ]

        self.create_service(Trigger, '~/stop', self.on_stop, **g)
        self.create_service(Trigger, '~/relocalize', self.on_relocalize, **g)
        self.create_service(SetBool, '~/set_quiet', self.on_set_quiet, **g)
        self.create_service(SetPersona, '~/set_persona', self.on_set_persona, **g)
        self.create_service(FaceName, '~/remember_face', self.on_remember_face, **g)
        self.create_service(FaceName, '~/forget_face', self.on_forget_face, **g)
        self.create_service(SetBool, '~/set_greet_people', self.on_set_greet, **g)
        self.create_service(WhereAmI, '~/where_am_i', self.on_where_am_i, **g)
        self.create_service(GetState, '~/get_state', self.on_get_state, **g)
        self.create_service(SavePlace, '/places/save', self.on_save_place, **g)
        self.create_service(EditPlace, '/places/edit', self.on_edit_place, **g)
        self.create_service(DeletePlace, '/places/delete', self.on_delete_place, **g)
        self.create_service(ListPlaces, '/places/list', self.on_list_places, **g)

        self.publish_markers()
        self.publish_grammar()

        self.link = None
        if self.link_port:
            token = load_token(os.path.join(self.data_dir, 'link_token'))
            self.link = LinkServer(LinkHandler(self), token, port=self.link_port,
                                   info={'robot': 'rainbow', 'map': self.map_name},
                                   log=self.get_logger().info,
                                   enabled=self.persona == 'assistant')
            self.link.start()
            self.get_logger().info(f'link listening on port {self.link_port}')

    def destroy_node(self):
        if self.link is not None:
            self.link.stop()
        super().destroy_node()

    def emit(self, event):
        """Send an event to the agent (kept for later if none is connected)."""
        self.last_event = ' '.join(str(v) for v in event.values() if isinstance(v, str))
        if self.link is not None:
            self.link.send_event(event)
        self.publish_status()

    def state_changed(self):
        if self.link is not None:
            self.link.send_state()
        self.publish_status()

    # Status for Foxglove

    def mark(self, source):
        self.arrived[source] = time.monotonic()

    def age(self, source):
        t = self.arrived[source]
        return -1.0 if t is None else time.monotonic() - t

    def publish_status(self):
        """Publish /brain/status (from any thread)."""
        s = self.state()
        msg = BrainStatus(
            mode=s['mode'], map=s['map'], persona=self.persona, activity=s['activity'],
            localized=s['localized'], certainty=s['certainty'],
            x=float(s.get('x', 0.0)), y=float(s.get('y', 0.0)), yaw=float(s.get('yaw', 0.0)),
            position_std=float(s['position_std']), yaw_std=float(s['yaw_std']),
            battery_volts=float(s['battery_volts']),
            battery_age=self.age('battery'), scan_age=self.age('scan'),
            odom_age=self.age('odom'),
            nav2_ready=self.nav_client.server_is_ready(),
            speech_ready=self.say_client.service_is_ready(),
            faces_ready=self.save_face_client.service_is_ready(),
            places=len(s['places']), quiet=self.quiet, people=self.people.names(),
            last_event=self.last_event,
            last_command=self.last_command, uptime=time.monotonic() - self.started)
        msg.stamp = self.get_clock().now().to_msg()
        if self.localizing:
            msg.activity = 'looking around' + (
                '' if msg.activity == 'idle' else f' ({msg.activity})')
        with self.agent_lock:
            status, stamp = dict(self.agent_status), self.agent_stamp
        msg.agent = agent_status_msg(status, self.mode == 'remote', stamp)
        self.status_pub.publish(msg)

    def on_agent_status(self, status):
        with self.agent_lock:
            self.agent_status.update(status)
            self.agent_stamp = self.get_clock().now().to_msg()
        self.publish_status()

    def on_agent_log(self, level, text):
        # Also in this log: what the agent heard, said and called (debugging a skill that
        # never ran, e.g. a face never saved, needs the agent's side too)
        self.get_logger().info(f'agent | {text}')
        msg = Log(level=LOG_LEVELS.get(level.lower(), Log.INFO), name='rainbow_agent',
                  msg=text)
        msg.stamp = self.get_clock().now().to_msg()
        self.agent_log_pub.publish(msg)

    # Inputs

    def on_scan_raw(self, raw):
        self.mark('scan')
        if self.scan_wanted:
            msg = deserialize_message(raw, LaserScan)
            with self.scan_lock:
                self.scan_msg = msg

    def on_amcl(self, msg):
        self.amcl = msg
        if self.amcl_stale and Time.from_msg(msg.header.stamp).nanoseconds * 1e-9 > (
                self.stale_since or 0.0):
            self.set_amcl_stale(False)
        self.amcl_updates += 1
        self.amcl_at = time.monotonic()
        if self.amcl_updates > 5:
            self.reloc_rest_pose = False    # the robot moved: AMCL has its own view again

    def on_maps_state(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        session = ({'kind': data.get('kind', 'new'), 'base': data.get('base', '')}
                   if data.get('mapping') else None)
        if session != self.map_session:
            self.get_logger().info(f'mapping: {session["kind"]} map' if session else
                                   'mapping: off')
            self.map_session = session
            if session is not None and self.localizing:
                # SLAM has the pose: a relocalization on the saved map turns no more
                self.reloc_stopped = True
                self.get_logger().info('mapping started: relocalization stopped')
            self.state_changed()

    def on_initialpose(self, msg):
        # A pose from anyone (pose_keeper's saved one, the phone, a photo): AMCL takes
        # it as given; only its own updates from the lidar afterwards count
        self.amcl_updates = 0
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if stamp not in self.own_pose_stamps:
            # Someone else's (the phone's has 0.25 m: "roughly"): no search at rest over it
            # until the robot moves
            self.reloc_rest_pose = True
            self.reloc_rest_pose_at = time.monotonic()

    def publish_pose(self, msg):
        self.own_pose_stamps.append((msg.header.stamp.sec, msg.header.stamp.nanosec))
        self.initialpose_pub.publish(msg)

    def on_battery(self, msg):
        self.battery = msg.data / 10.0
        self.mark('battery')
        change = self.battery_monitor.update(time.monotonic(), self.battery)
        if change == 'low':
            self.enter_low_battery()
        elif change == 'ok':
            self.leave_low_battery()

    # Picked up

    def on_cmd_vel(self, msg):
        if abs(msg.linear.x) > 1e-3 or abs(msg.linear.y) > 1e-3 or abs(msg.angular.z) > 1e-3:
            self.last_motion = time.monotonic()
            self.last_busy = self.last_motion

    def on_imu(self, msg):
        now = time.monotonic()
        motors_on = self.current is not None or (
            self.last_motion is not None and now - self.last_motion < self.lift_rest)
        o, a, w = msg.orientation, msg.linear_acceleration, msg.angular_velocity
        change = self.lift.update_gated(now, (o.x, o.y, o.z, o.w), (a.x, a.y, a.z),
                                        (w.x, w.y, w.z), motors_on)
        if change == 'lifted':
            self.on_lifted(self.lift.why)
        elif change == 'down':
            self.on_put_down(self.lift.why)

    def on_lifted(self, why):
        self.get_logger().info(f'picked up ({why}): stopping; the lidar goes to standby')
        self.lifted = True
        self.reloc_views, self.reloc_pool = [], []    # earlier looks: somewhere else now
        self.lifted_pub.publish(Bool(data=True))
        self.stop()
        self.say_playful(self.lift_phrases)
        self.emit({'kind': 'lifted'})
        self.state_changed()

    def on_put_down(self, why=''):
        self.lifted = False
        self.set_amcl_stale(True)       # lost wherever it was put (a desk?) until AMCL says
        self.set_carried(True)
        self.lifted_pub.publish(Bool(data=False))
        relocalizing = self.global_localization_client.service_is_ready()
        if relocalizing:
            # The location is lost: spread AMCL's particles over the whole map
            self.global_localization_client.call_async(EmptySrv.Request())
        self.get_logger().info(f'put down ({why})' + (
            ': AMCL starts global localization again' if relocalizing else ''))
        self.say_playful(self.put_down_phrases)
        self.emit({'kind': 'put_down', 'relocalizing': relocalizing})
        self.state_changed()

    def set_amcl_stale(self, stale):
        self.amcl_stale = stale
        self.stale_since = self.get_clock().now().nanoseconds * 1e-9 if stale else None
        try:
            if stale:
                with open(self.stale_marker, 'w') as f:
                    f.write(f'{self.stale_since:.3f} put down since AMCL last published a pose\n')
            elif os.path.exists(self.stale_marker):
                os.remove(self.stale_marker)
        except OSError as e:
            self.get_logger().warning(f'cannot update {self.stale_marker}: {e}')

    def set_carried(self, carried):
        if carried == self.carried:
            return
        self.carried = carried
        self.carried_at = time.monotonic()
        try:
            if carried:
                with open(self.carried_marker, 'w') as f:
                    f.write('put down since the robot was last sure where it is\n')
            elif os.path.exists(self.carried_marker):
                os.remove(self.carried_marker)
        except OSError as e:
            self.get_logger().warning(f'cannot update {self.carried_marker}: {e}')

    def say_playful(self, phrases):
        phrase = pick_phrase(phrases, self.last_phrase)
        if phrase:
            self.last_phrase = phrase
            self.say(phrase, chatter=True)      # quiet: not even in the answer window

    # The lidar for moves

    def publish_lidar_wanted(self):
        wanted = (self.lidar_users > 0 or self.localizing or self.reloc_soon) and not self.lifted
        self.lidar_wanted_pub.publish(Bool(data=wanted))

    async def wait_for_lidar(self):
        """Ask for the lidar and wait for a fresh scan (lidar_wait_s at most)."""
        self.publish_lidar_wanted()
        deadline = time.monotonic() + self.lidar_wait
        while time.monotonic() < deadline:
            seen = self.arrived['scan']
            if seen is not None and time.monotonic() - seen < 0.5:
                return True
            await self.sleep(0.2)
        self.get_logger().warning(f'no /scan after {self.lidar_wait:.0f} s: moving without '
                                  'the lidar')
        return False

    # Sleep

    def on_power_state(self, msg):
        self.power_state = msg.data

    def busy(self):
        """Something is going on: the idle sleep counts from now."""
        self.last_busy = time.monotonic()

    def on_sensors_active(self, msg):
        self.sensors_active = msg.data
        if msg.data:
            self.busy()

    def request_sleep(self):
        """Ask power_manager to sleep now; False when it is not running."""
        if not self.sleep_client.service_is_ready():
            return False
        self.sleep_client.call_async(Trigger.Request())
        return True

    def check_idle_sleep(self):
        """Sleep after idle_sleep_s without a move, a look, a person, a voice or a command."""
        if self.idle_sleep <= 0 or self.power_state != 'awake':
            return
        now = time.monotonic()
        if (self.current is not None or self.tracking or self.attention.attending
                or self.sensors_active or self.low_battery):
            self.last_busy = now
            return
        if now - self.last_busy >= self.idle_sleep and now - self.sleep_asked >= self.idle_sleep:
            self.sleep_asked = now
            self.get_logger().info(f'nothing going on for {self.idle_sleep:.0f} s: going to sleep')
            self.request_sleep()

    def interaction(self, source):
        self.interaction_pub.publish(String(data=source))

    async def wait_awake(self, source):
        """Wake the robot if it sleeps; True once awake, False if it was awake already."""
        if self.power_state in (None, 'awake'):
            return False
        self.interaction(source)
        self.get_logger().info(f'{source}: waking up (power {self.power_state})')
        deadline = time.monotonic() + self.power_wait
        while self.power_state != 'awake' and time.monotonic() < deadline:
            await self.sleep(0.2)
        if self.power_state != 'awake':
            self.get_logger().warning(f'still {self.power_state} after {self.power_wait:.0f} s')
        return True

    # Low battery

    def enter_low_battery(self):
        self.get_logger().warning(f'battery low ({self.battery:.1f} V): pausing everything')
        self.low_battery = True
        self.stop()
        if self.center_client.service_is_ready():
            self.center_client.call_async(Trigger.Request())
        threading.Thread(target=self.stop_programs, daemon=True).start()
        self.announce_low_battery()
        if self.battery_timer is None:
            self.battery_timer = self.create_timer(self.battery_repeat,
                                                   self.announce_low_battery)
        self.emit({'kind': 'battery_low', 'volts': round(self.battery, 1)})
        self.state_changed()

    def leave_low_battery(self):
        self.get_logger().info(f'battery charged ({self.battery:.1f} V): resuming')
        self.low_battery = False
        if self.battery_timer is not None:
            self.destroy_timer(self.battery_timer)
            self.battery_timer = None
        threading.Thread(target=self.start_programs, daemon=True).start()
        self.set_eyes('happy')   # the resting eyes (the voice node opens them to listen)
        self.say('Thank you! My battery is charged again.')
        self.emit({'kind': 'battery_ok', 'volts': round(self.battery, 1)})
        self.state_changed()

    def announce_low_battery(self):
        self.set_eyes('sad', fallback='closed')
        self.say('My battery is empty. Please charge me.')

    def set_eyes(self, expression, fallback=None):
        if not self.eyes_client.service_is_ready():
            return
        future = self.eyes_client.call_async(SetExpression.Request(expression=expression))
        if fallback:
            # An eyes node without this expression (not restarted yet) says so
            future.add_done_callback(
                lambda f: f.result() is not None and not f.result().success
                and self.eyes_client.call_async(SetExpression.Request(expression=fallback)))

    def supervisorctl(self, *args):
        try:
            out = subprocess.run(['supervisorctl', *args], capture_output=True, text=True,
                                 timeout=60)
            return out.stdout
        except (OSError, subprocess.SubprocessError) as e:
            self.get_logger().error(f'supervisorctl {" ".join(args)}: {e}')
            return ''

    def stop_programs(self):
        status = self.supervisorctl('status', *self.battery_programs)
        running = [line.split()[0] for line in status.splitlines()
                   if len(line.split()) > 1 and line.split()[1] in ('RUNNING', 'STARTING')]
        # Remember what ran, unless already stopped by an earlier low (brain restarted)
        if running or not self.battery_stopped:
            self.battery_stopped = running
        if running:
            self.get_logger().info(f'low battery: stopping {" ".join(running)}')
            self.supervisorctl('stop', *running)

    def start_programs(self):
        # Those that ran, in the configured order; after a brain restart in low-battery
        # mode nothing is remembered: then all but SLAM (mapping is started by hand)
        wanted = self.battery_stopped or [p for p in self.battery_programs
                                          if p != 'rainbow_slam']
        wanted = [p for p in self.battery_programs if p in wanted]
        if wanted:
            self.get_logger().info(f'battery charged: starting {" ".join(wanted)}')
            for program in wanted:
                self.supervisorctl('start', program)
        self.battery_stopped = []

    def on_pick(self, msg):
        if msg.header.frame_id != self.map_frame:
            self.get_logger().warning(
                f'pick ignored: it is in frame "{msg.header.frame_id}"; set the Places '
                f"panel's display frame to {self.map_frame}")
            return
        self.pick = msg
        self.pick_time = self.get_clock().now()
        p = msg.pose.position
        self.get_logger().info(f'pick at ({p.x:.2f}, {p.y:.2f}): name it with /places/save')

    # Where the robot is

    def pose(self):
        """(x, y, yaw) in the map frame, or None."""
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException:
            return None
        return (t.transform.translation.x, t.transform.translation.y,
                yaw_of(t.transform.rotation))

    def certainty(self):
        """(word, position std m, yaw std rad) from AMCL's covariance."""
        if self.amcl is None:
            return 'unknown', -1.0, -1.0
        if self.amcl_stale:
            # Put down since AMCL's last pose: lost until AMCL publishes again
            return 'lost', 99.0, 9.9
        c = self.amcl.pose.covariance
        pos_std = math.sqrt(max(c[0], c[7], 0.0))
        yaw_std = math.sqrt(max(c[35], 0.0))
        if pos_std < 0.25 and yaw_std < 0.2:
            return 'sure', pos_std, yaw_std
        if pos_std < 1.0:
            return 'roughly', pos_std, yaw_std
        return 'lost', pos_std, yaw_std

    def where_am_i(self, found=None):
        """Return where the robot is, for the agent and the WhereAmI service. found: a pose
        the lidar just found (relocalization at rest), described as a good guess."""
        if found is not None:
            pose, word = found, 'roughly'
        else:
            pose, word = self.pose(), self.certainty()[0]
        if pose is None:
            return {'ok': True, 'localized': False, 'certainty': word,
                    'description': "I don't know where I am: there is no map position yet."}
        if word in ('lost', 'unknown', 'roughly'):
            # No "best guess" from the old pose: after a pick-up it is wherever it was picked
            # up ("I think I am in the bedroom" from the living room, 2026-12-10)
            # "roughly" is not trusted either: often another room (the owner); after a
            # relocalization AMCL could not confirm it answered "1.4 m from summer's room"
            return {'ok': True, 'localized': False, 'certainty': word,
                    'description': "I'm not sure where I am."}
        x, y, yaw = pose
        with self.places_lock:
            matcher = self.matcher     # a place behind a wall is not near (the map's walls)
            visible = (None if matcher is None else
                       (lambda px, py: matcher.clear_line(x, y, px, py)))
            sentence, near, ahead = self.places.describe(x, y, yaw, self.near_distance, word,
                                                         visible)
        # Only 'sure' counts as localized: 'roughly' can be a metre off
        out = {'ok': True, 'localized': word == 'sure', 'certainty': word,
               'description': sentence,
               'x': round(x, 2), 'y': round(y, 2), 'yaw': round(yaw, 2)}
        if near is not None:
            out['nearest_place'] = near.name
            out['nearest_distance'] = round(math.hypot(near.x - x, near.y - y), 2)
            out['room'] = near.room
        if ahead is not None:
            out['facing_place'] = ahead.name
        return out

    async def where_am_i_looking(self):
        """where_am_i, looking with the lidar first when not sure (no motion: it may stand on
        a desk). Still unknown: the agent is told to ask whether it may turn."""
        found = None
        if self.certainty()[0] != 'sure' and self.can_relocalize() and not self.localizing:
            self.say('Let me check.')
            self.reloc_found = None
            ok, _ = await self.relocalize('asked where I am', move=False)
            if ok:
                found = self.reloc_found
        out = self.where_am_i(found)
        if found is None and out['certainty'] != 'sure' and self.can_relocalize():
            out['description'] += ' My lidar could not tell from here.'
            out['ask_to_turn'] = True
            out['next'] = ('ask them if it is safe for you to turn a little to find out (on '
                           'the floor, with some room around you); only if they say yes, call '
                           'relocalize')
        return out

    def state(self):
        """Return the state, for the agent and the GetState service."""
        pose = self.pose()
        word, pos_std, yaw_std = self.certainty()
        with self.lock:
            current = self.current
        with self.places_lock:
            names = [p.name for p in self.places.sorted_places()]
        out = {'ok': True, 'mode': self.mode, 'map': self.map_name,
               'localized': pose is not None and word == 'sure', 'certainty': word,
               'position_std': round(pos_std, 2), 'yaw_std': round(yaw_std, 2),
               'battery_volts': round(float(self.battery or 0.0), 1),
               'battery_low': self.low_battery,
               'lifted': self.lifted,
               'greeting_people': self.greet,
               'quiet': self.quiet, 'persona': self.persona,
               'activity': current['label'] if current else 'idle', 'places': names}
        if self.map_session is not None:
            out['mapping'] = self.map_session['kind']
        if self.tracking:
            out['head_following'] = self.tracking
        if pose is not None:
            out['x'], out['y'], out['yaw'] = (round(v, 2) for v in pose)
        return out

    # Moves

    def on_cancel_request(self, goal_handle):
        with self.lock:
            current = self.current
        if current is not None and current['handle'] is goal_handle and current['nav']:
            current['nav'].cancel_goal_async()
        return CancelResponse.ACCEPT

    async def run_nav2(self, label, client, goal, goal_handle=None, feedback=None):
        """Run one Nav2 action; returns (success, message). goal_handle: our action's, or None."""
        if self.low_battery:
            return False, BATTERY_EMPTY
        if self.lifted:
            return False, CARRIED
        self.lidar_users += 1
        try:
            return await self._run_nav2(label, client, goal, goal_handle, feedback)
        finally:
            self.lidar_users -= 1
            self.publish_lidar_wanted()

    async def _run_nav2(self, label, client, goal, goal_handle, feedback):
        if self.attention.attending:
            # The ToF in the head has to look ahead while driving
            self.release_attention()
            self.stop_tracking()
        if not client.wait_for_server(timeout_sec=1.0):
            return False, 'navigation is not running'
        await self.wait_awake('move')
        await self.wait_for_lidar()
        if self.lifted:
            return False, CARRIED
        entry = {'label': label, 'handle': goal_handle, 'nav': None, 'replaced': False}
        with self.lock:
            previous, self.current = self.current, entry
        if previous is not None:
            previous['replaced'] = True
            if previous['nav']:
                previous['nav'].cancel_goal_async()
        self.state_changed()
        try:
            # GoalClient gets no feedback: our actions' progress relays stay silent
            # (nothing read them: neither the agent nor the web page)
            nav = await client.send_goal_async(goal, feedback_callback=feedback)
            if not nav.accepted:
                return False, 'navigation refused the goal'
            entry['nav'] = nav
            if entry['replaced'] or (goal_handle is not None and goal_handle.is_cancel_requested):
                nav.cancel_goal_async()
            response = await nav.get_result_async()
        finally:
            with self.lock:
                if self.current is entry:
                    self.current = None
            self.state_changed()
        if response.status == GoalStatus.STATUS_SUCCEEDED:
            return True, 'done'
        if entry['replaced']:
            return False, 'replaced by a new goal'
        if response.status == GoalStatus.STATUS_CANCELED:
            return False, 'cancelled'
        result = response.result
        return False, describe_nav2_error(result.error_code, result.error_msg)

    def find_place(self, name):
        with self.places_lock:
            return self.places.get(name)

    def not_sure_why(self):
        """None if the robot is sure where it is, else why it must not drive to a place.

        A HAZARD otherwise: with a rough position (AMCL up to a metre off) Nav2 plans
        from the wrong spot and drives the robot into things it thinks are elsewhere.
        Every trip to a place goes through go_to, which checks this; turning in place
        and short drives ahead do not use the map (and help it find itself)."""
        if self.pose() is None:
            return "I don't know where I am: there is no map position yet"
        if self.map_session is not None:
            return None                 # mapping: SLAM's pose is the map's
        word, pos_std, yaw_std = self.certainty()
        if word == 'sure':
            return None
        off = f' (about {pos_std:.1f} m off)' if 0 <= pos_std < 50 else ''
        return (f'I only know {word} where I am{off}, and driving to a place from a wrong '
                'position could crash me into things. I must be sure first: turn in place '
                'or drive forward a little so I can find myself, or someone sets my '
                'position on the map')

    async def go_to(self, place, goal_handle=None, feedback=None):
        """Drive to a place; tell the agent (event) or, without one, say failures.
        Not sure where it is: it looks around first (find_myself_first); refused unless
        it is sure then (not_sure_why)."""
        why = await self.find_myself_first(place.name) or self.not_sure_why()
        if self.map_session is not None and self.map_session['kind'] == 'new':
            why = ("I'm making a new map, and my places belong to the old one: they are "
                   'back once the new map is saved and in use (save places on it then)')
        if why is not None:
            message = f'not going to {place.name}: {why}'
            self.get_logger().warning(message)
            self.emit({'kind': 'failed', 'place': place.name, 'message': message})
            if self.mode == 'local':
                self.say("I'm not sure where I am yet, so I won't drive there.")
            return False, message
        self.get_logger().info(f'going to {place.name}')
        ok, reason = await self.trip(place.name, place.x, place.y, place.yaw, goal_handle,
                                     feedback)
        if ok:
            message = f'arrived at {place.name}'
            self.emit({'kind': 'arrived', 'place': place.name})
        else:
            message = f'could not get to {place.name}: {reason}'
            if reason == 'cancelled':
                self.emit({'kind': 'cancelled', 'place': place.name})
            elif reason != 'replaced by a new goal':
                self.emit({'kind': 'failed', 'place': place.name, 'message': message})
                if self.mode == 'local':
                    self.say(f"I couldn't get to the {place.name}.")
        self.get_logger().info(message)
        return ok, message

    def trip_status(self, state, label, text, **extra):
        self.trip_pub.publish(String(data=json.dumps(
            dict(state=state, label=label, text=text, **extra))))

    async def clear_costmaps(self):
        """Clear Nav2's costmaps (remembered obstacles, ToF ghosts) before trying again."""
        futures = [c.call_async(ClearEntireCostmap.Request()) for c in self.clear_clients
                   if c.service_is_ready()]
        deadline = time.monotonic() + 2.0
        while any(not f.done() for f in futures) and time.monotonic() < deadline:
            await self.sleep(0.1)

    async def trip(self, label, x, y, yaw, goal_handle=None, feedback=None, map_goal=False):
        """Drive to (x, y, yaw) in the map with Nav2; (ok, reason). Tried again up to
        trip_retries times when Nav2 gives up (costmaps cleared, trip_retry_wait_s later)
        or the position was lost on the way (relocalized first); never after a stop, a
        new goal, a pick-up or with an empty battery."""
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        stops = self.stop_count
        final = ('cancelled', 'replaced by a new goal', BATTERY_EMPTY, CARRIED,
                 'navigation is not running', 'navigation refused the goal')
        ok, reason = False, ''
        for attempt in range(self.trip_retries + 1):
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            ok, reason = await self.run_nav2(f'going to {label}', self.nav_client, goal,
                                             goal_handle, feedback)
            if (ok or reason in final or attempt == self.trip_retries
                    or self.stop_count != stops or self.lifted or self.low_battery
                    or (goal_handle is not None and goal_handle.is_cancel_requested)):
                break
            text = f'Trying again ({attempt + 1}/{self.trip_retries}): {reason}'
            self.get_logger().info(f'{label}: {text}')
            self.trip_status('retrying', label, text, attempt=attempt + 1,
                             retries=self.trip_retries, map_goal=map_goal)
            if self.certainty()[0] != 'sure' and self.can_relocalize():
                # Lost on the way: it was driving, so it is on the floor; may turn
                found, how = await self.relocalize(f'trip to {label} (lost)', move=True)
                if not found:
                    reason = f'{reason}; and I could not work out where I am ({how})'
                    break
            else:
                await self.clear_costmaps()
                await self.sleep(self.trip_retry_wait)
            if self.stop_count != stops:
                reason = 'cancelled'
                break
        return ok, reason

    def on_map_goal(self, msg):
        """A goal marked on the phone page's map (/brain/goal): a trip with its retries."""
        p = msg.pose
        if msg.header.frame_id not in ('', self.map_frame):
            self.get_logger().warning(f'map goal in frame {msg.header.frame_id}: ignored')
            return
        self.executor.create_task(self.go_to_spot, p.position.x, p.position.y,
                                  yaw_of(p.orientation))

    async def find_myself_first(self, label):
        """A trip asked for while not sure (the phone page, a spoken "go to ...", the
        agent): the person asking is the ask to look around, turning (the owner,
        2026-12-12: only then, or when asked, may it relocalize after a pick-up or a
        power-off). None, or why it could not."""
        if self.not_sure_why() is None or not self.can_relocalize():
            return None
        found, how = await self.relocalize(f'goal to {label}: a person sent it', move=True)
        return None if found else f'I could not work out where I am ({how})'

    async def go_to_spot(self, x, y, yaw):
        self.busy()
        why = await self.find_myself_first('the spot on the map')
        if why is not None:
            self.trip_status('failed', 'the spot on the map', f'Not going: {why}',
                             map_goal=True)
            self.get_logger().warning(f'not going to the spot on the map: {why}')
            return
        self.get_logger().info(f'going to the spot on the map x {x:.2f} y {y:.2f}')
        ok, reason = await self.trip('the spot on the map', x, y, yaw, map_goal=True)
        if not ok and reason not in ('cancelled', 'replaced by a new goal'):
            self.trip_status('failed', 'the spot on the map',
                             f'Could not get there: {reason}', map_goal=True)
        self.get_logger().info('arrived at the spot on the map' if ok else
                               f'could not get to the spot on the map: {reason}')

    async def turn(self, angle, goal_handle=None, feedback=None):
        """Turn in place by angle (rad, positive left); returns (success, message)."""
        if not 0.0 < abs(angle) <= 2.0 * math.pi:
            return False, 'the angle must be non-zero and at most one full turn'
        return await self.spin(angle, goal_handle, feedback)

    async def spin(self, angle, goal_handle=None, feedback=None):
        """Nav2's Spin by angle (rad, any number of turns); returns (success, message)."""
        goal = Spin.Goal(target_yaw=float(angle))
        # 0.2 rad/s: worn wheels turn the robot at a third of the wheel rate (AGENTS.md)
        goal.time_allowance.sec = int(abs(angle) / 0.2) + 5
        return await self.run_nav2('turning', self.spin_client, goal, goal_handle, feedback)

    async def free_turn(self, angle):
        """A small turn in place without Nav2's collision check (relocalization, asked by a
        person: feet beside the robot refused every turn, 2026-12-10); (success, message)."""
        goal = Spin.Goal(target_yaw=float(angle))
        goal.time_allowance.sec = int(abs(angle) / 0.2) + 5
        return await self.run_nav2('turning', self.free_spin_client, goal)

    async def drive(self, distance, goal_handle=None, feedback=None):
        """Drive straight ahead (m, forward only); returns (success, message)."""
        if not 0.0 < distance <= self.max_drive:
            return False, f'I only drive forwards, at most {self.max_drive:.1f} m'
        goal = DriveOnHeading.Goal(speed=float(self.drive_speed))
        goal.target.x = float(distance)
        goal.time_allowance.sec = int(2.0 * distance / self.drive_speed) + 5
        return await self.run_nav2('driving', self.drive_client, goal, goal_handle, feedback)

    def stop(self):
        self.stop_count += 1            # a trip stopped is not tried again
        self.call_search = None         # no more looking around for a caller
        self.reloc_stopped = True       # a relocalization running turns and sends no more
        self.attention.dismiss()        # "stop" also stops watching faces, and it stays so
        with self.roster_lock:
            self.roster.end()
        self.stop_tracking()
        with self.lock:
            current = self.current
        if current is not None and current['nav']:
            current['nav'].cancel_goal_async()
        # Zero goal id and stamp: cancel every goal of that action
        for client in self.cancel_clients:
            if client.service_is_ready():
                client.call_async(CancelGoal.Request())
        self.get_logger().info('stop: cancelled all Nav2 goals')

    def stop_everything(self, hush):
        """"stop" stops everything: moving, the head, talking and the conversation.

        hush: said by a person (the stop word, "Rainbow, stop"): replies the agent was
        still working on are not spoken (8 s). The agent's own stop skill comes with its
        reply, which is spoken but ends the conversation.
        """
        self.stop()
        self.speech_stop_pub.publish(Empty())
        self.listen_pub.publish(Bool(data=False))
        # "stop" also means: stop following anyone, until asked again (the owner,
        # 2026-12-08); "look out for people" / "watch me" / the phone switch it back
        if self.greet:
            self.set_greet(False)
        else:
            self.attention.dismiss()
            self.stop_tracking()
        now = time.monotonic()
        self.end_until = now + 15.0
        if hush:
            self.hush_until = now + 8.0
        self.last_asked = -1e9          # quiet mode: a stop asked for nothing to be said

    def say(self, text, answer=False, listen=None, chatter=False):
        """Speak; while quiet only an answer (or within answer_window of being asked).

        listen: the agent's decision, passed to the voice node once spoken (None: none).
        chatter: never an answer (the pick-up lines): never said while quiet.
        """
        if listen and time.monotonic() < self.end_until:
            listen = False              # after "stop" the conversation is over
        self.reply_due = None
        if listen is False:
            # The goodbye: once said, stop looking at them (the owner, 2026-12-12)
            look_away = self.end_conversation_look
        else:
            look_away = None
        if not text:
            if listen is not None:      # nothing to say, but a decision (ended in silence)
                self.listen_pub.publish(Bool(data=listen))
            if look_away:
                look_away()
            return
        if self.quiet and (chatter or not answer and
                           time.monotonic() - self.last_asked > self.answer_window):
            self.get_logger().info(f'quiet, not saying: {text}')
            if look_away:
                look_away()
            return
        self.get_logger().info(f'say: {text}')
        if self.say_client.service_is_ready():
            future = self.say_client.call_async(Say.Request(text=text))
            if listen is not None:
                future.add_done_callback(
                    lambda _f: self.listen_pub.publish(Bool(data=listen)))
            future.add_done_callback(lambda _f: self.talked())
            if look_away:
                future.add_done_callback(lambda _f: look_away())
        elif look_away:
            look_away()

    def talked(self):
        self.talk_at = time.monotonic()

    def check_conversation(self):
        """Nobody has spoken for conversation_quiet_s (and no reply is on its way): the
        conversation is over, as if the agent had ended it."""
        if not self.conversation_open:
            return
        now = time.monotonic()
        if self.reply_due is not None and now - self.reply_due < 30.0:
            return
        if now - self.talk_at >= self.conversation_quiet:
            self.end_conversation_look('nobody spoke for '
                                       f'{self.conversation_quiet:.0f} s')

    def end_conversation_look(self, why='the agent ended it'):
        """The conversation is over: the head stops following the person (a face or a
        body) and goes back to the centre, and the greeting's look ends with no new one
        until the next wake word. Kept when the last request was itself to follow
        ("watch me", then "okay" ends the conversation)."""
        self.conversation_open = False
        searching, self.call_search = self.call_search, None
        if self.head_owner == 'conversation':
            # Searching or following the caller: either way the head lets go (a search
            # that had found them had started the tracker: it ran on, 2026-12-13)
            self.get_logger().info(f'conversation over ({why}): not looking for them '
                                   'any more')
            self.head_owner = None
            self.stop_tracking()        # the tracker centres the head
            if searching is not None and self.center_client.service_is_ready():
                self.center_client.call_async(Trigger.Request())
            return
        if self.tracking not in ('face', 'person') and not self.attention.attending:
            return
        if self.track_asked >= self.last_asked:
            return
        self.get_logger().info(f'conversation over ({why}): not looking at them any more')
        if self.attention.attending:
            self.attention.dismiss()
        self.head_owner = None
        self.stop_tracking()

    # Places (each raises ValueError or OSError with a speakable reason)

    def save_place(self, name, description='', room='', from_pick=False, guess=False):
        if from_pick:
            age = None if self.pick_time is None else \
                (self.get_clock().now() - self.pick_time).nanoseconds * 1e-9
            if age is None or age > self.pick_max_age:
                raise ValueError('no recent pick: click a pose in the Places panel first')
            p = self.pick.pose
            x, y, yaw = p.position.x, p.position.y, yaw_of(p.orientation)
            source = 'foxglove'
            self.pick = self.pick_time = None  # one pick, one place
        else:
            pose = self.pose()
            if pose is None:
                raise ValueError("I don't know where I am, so I can't save this place")
            if self.certainty()[0] != 'sure':
                raise ValueError("I'm not sure where I am yet, so I can't save this place")
            x, y, yaw = pose
            source = 'robot' if guess else 'owner'
        with self.places_lock:
            place = self.places.save(name, x, y, yaw, room, description, source,
                                     confirmed=not guess)
        self.places_changed()
        self.get_logger().info(f'saved {place.name} at ({x:.2f}, {y:.2f}) [{source}'
                               f'{", guess" if guess else ""}]')
        return place

    def edit_place(self, name, new_name='', description='', room='', confirm=False):
        with self.places_lock:
            place = self.places.edit(name, new_name, room, description, confirm)
        self.places_changed()
        self.get_logger().info(f'edited {name} -> {place.name}')
        return place

    def delete_place(self, name):
        with self.places_lock:
            place = self.places.delete(name)
        self.places_changed()
        self.get_logger().info(f'deleted {place.name}')
        return place

    def places_changed(self):
        self.publish_markers()
        self.publish_grammar()
        self.state_changed()

    def place_names(self):
        with self.places_lock:
            return [p.name for p in self.places.sorted_places()]

    def publish_grammar(self):
        self.grammar_pub.publish(String(data=json.dumps(phrases(self.place_names()))))

    # Camera and faces

    def on_faces_raw(self, raw):
        """Decode only arrays with detections: nearly every frame's is empty."""
        if detection_count(raw) == 0:
            return
        self.on_faces(deserialize_message(raw, Detection2DArray))

    def on_faces(self, msg):
        """Tell the agent who is in view; the Hailo node puts names in class_id."""
        now = self.get_clock().now().nanoseconds * 1e-9
        unknown = False
        someone = False
        faces = []                  # for the roster: (track id, name, x, y, area)
        with self.roster_lock:
            partner = self.roster.name_of(self.roster.partner) if self.roster.active else None
        for detection in msg.detections:
            for result in detection.results:
                label, _, name = result.hypothesis.class_id.partition(':')
                label, name = label.strip(), name.strip()
                if label in ('face', 'person') and result.hypothesis.score >= 0.4:
                    self.person_stamps.append(Time.from_msg(msg.header.stamp).nanoseconds)
                if label in ('face', 'person') and result.hypothesis.score >= 0.5:
                    someone = True
                if label != 'face':
                    continue        # the object detector's boxes (person, chair, ...)
                if name.lower() == 'unknown':
                    name = ''
                box = detection.bbox
                if detection.id.isdigit() and result.hypothesis.score >= 0.5 and all(
                        math.isfinite(v) for v in (box.center.position.x,
                                                   box.center.position.y,
                                                   box.size_x, box.size_y)):
                    faces.append((int(detection.id), name, box.center.position.x,
                                  box.center.position.y, box.size_x * box.size_y))
                    self.face_boxes[int(detection.id)] = (
                        box.center.position.x, box.center.position.y, box.size_x,
                        box.size_y, time.monotonic())
                if not name:
                    unknown = unknown or result.hypothesis.score >= 0.5
                    continue
                c = self.caller
                called = c is not None and time.monotonic() - c['at'] < self.caller_wait + 10.0
                if called and c['name'] is None:
                    c['name'] = name    # who called: greeted by name by the agent
                self.people.seen(name)
                if partner is not None and name != partner:
                    # Getting to know someone else: the roster announces them (joined)
                    self.faces_seen[name] = now
                    continue
                if now - self.faces_seen.get(name, -1e9) >= self.face_repeat:
                    # Greeted once per greet_gap_s, kept across restarts and the
                    # agent reconnecting (they reset faces_seen)
                    greet = self.greet and not called and self.people.should_greet(name)
                    self.get_logger().info(f'face seen: {name}'
                                           + ('' if greet else ' (greeted recently)'))
                    self.emit({'kind': 'face_seen', 'name': name, 'greet': greet,
                               **self.people.info(name)})
                    if greet:
                        self.people.greeted(name)
                        self.attention.extend(time.monotonic(), self.greet_talk_s)
                        if self.mode == 'local':
                            self.say(f'Hi {name}!')
                self.faces_seen[name] = now
        for tid in [t for t, b in self.face_boxes.items() if time.monotonic() - b[4] > 10.0]:
            del self.face_boxes[tid]
        with self.roster_lock:
            joined = self.roster.frame(now, faces)
        for name in joined:
            greet = not name or self.people.should_greet(name)
            self.get_logger().info(f'face joined: {name or "someone unknown"}'
                                   + ('' if greet else ' (greeted recently)'))
            event = {'kind': 'face_joined', 'name': name, 'greet': greet}
            if name:
                event.update(self.people.info(name))
                if greet:
                    self.people.greeted(name)
            self.emit(event)
            if greet:
                self.attention.extend(time.monotonic(), self.greet_talk_s)
                if self.mode == 'local':
                    self.say(f'Hi {name}!' if name else 'Hello there!')
        if someone:
            self.attention.seen(time.monotonic())
            self.busy()
        if not unknown or not self.greet or not self.ask_strangers:
            return      # a stranger is just a person: the look, no name asked
        if now - self.unknown_last > 1.0:
            self.unknown_since = now
        self.unknown_last = now
        if now - self.unknown_since >= self.unknown_after and \
                now - self.unknown_asked >= self.face_repeat:
            self.unknown_asked = now
            event = {'kind': 'face_unknown'}
            track_id = 0
            with self.roster_lock:
                started = self.roster.start()
            if started is not None:
                # The closest stranger; the others in view are told to the agent, which
                # asks whom to meet first (switch_face turns to the other one)
                track_id, others_known, others_unknown = started
                event.update(others_known=others_known, others_unknown=others_unknown)
                self.executor.create_task(self.face_partner, track_id)
            # Asking the name, then saving the face: keep them in view meanwhile
            self.attention.extend(time.monotonic(), self.greet_talk_s)
            self.executor.create_task(self.ask_stranger, event, track_id)

    async def ask_stranger(self, event, track_id):
        """Tell the agent about a stranger once the head has turned to their face and
        it is whole in the picture (or after frame_wait_s): it asked their name while
        the head was still turning, with the face half out of view."""
        framed_now = await self.wait_framed(track_id, self.frame_wait, centred=True)
        self.get_logger().info(f'face seen: someone unknown ({event}'
                               + ('' if framed_now else ', not framed') + ')')
        self.emit(event)
        if self.mode == 'local':
            self.say("Hello! I don't know you yet.")

    def face_box(self, track_id):
        """The latest box (x, y, w, h) of a face: track_id's (the partner's current id
        while getting to know someone), else the largest face in view; None."""
        with self.roster_lock:
            if self.roster.active and track_id:
                track_id = self.roster.partner      # a new id: out of view a moment
        now = time.monotonic()
        boxes = {t: b for t, b in list(self.face_boxes.items()) if now - b[4] < 0.5}
        if track_id:
            return boxes.get(track_id)
        return max(boxes.values(), key=lambda b: b[2] * b[3]) if boxes else None

    async def wait_framed(self, track_id, seconds, centred):
        """Wait until the face is whole in the picture (and centred); False after
        seconds."""
        end = time.monotonic() + seconds
        while True:
            box = self.face_box(track_id)
            if box is not None and framed(box, centred):
                return True
            if time.monotonic() >= end:
                return False
            await self.sleep(0.1)

    async def face_partner(self, track_id):
        """Turn the head to the face it is getting to know, if the greeting's look has
        the head (not when someone asked it to look or follow something else)."""
        if self.attention.attending and self.head_owner == 'greeting':
            await self.track('face', track_id)

    async def switch_face(self):
        """Talk to the other person in view instead (two in view, and they want the
        other one met first); returns (ok, message)."""
        with self.roster_lock:
            track_id = self.roster.switch()
            name = self.roster.name_of(track_id) if track_id is not None else ''
        if track_id is None:
            return False, 'I only see one person'
        self.unknown_asked = self.get_clock().now().nanoseconds * 1e-9
        self.attention.extend(time.monotonic(), self.greet_talk_s)
        if not (self.attention.attending and self.head_owner == 'greeting'):
            self.release_attention()
        await self.track('face', track_id)
        self.get_logger().info(f'switched to face {track_id} ({name or "unknown"})')
        if name:
            return True, f'I turned to {name}, whom I already know: talk to them now'
        return True, ('I turned to the other person; I do not know them yet: ask their '
                      'name')

    async def next_stranger(self, saved):
        """After saving someone's face: if another stranger is in view, turn to them
        and tell the agent (face_unknown with after), which asks their name."""
        with self.roster_lock:
            track_id = self.roster.next_unknown() if self.roster.active else None
        if track_id is None or not self.ask_strangers:
            return
        self.unknown_asked = self.get_clock().now().nanoseconds * 1e-9
        self.attention.extend(time.monotonic(), self.greet_talk_s)
        await self.face_partner(track_id)
        self.get_logger().info(f'next stranger: face {track_id}, after {saved}')
        self.emit({'kind': 'face_unknown', 'after': saved})

    # Greeting people

    def driving(self):
        """A move of ours, or motion on /cmd_vel within drive_hold_s."""
        last = self.last_motion
        return self.current is not None or (
            last is not None and time.monotonic() - last < self.drive_hold)

    def check_driving(self):
        """Driving started: end any look or tracking and centre the head."""
        driving = self.driving()
        if driving and not self.was_driving:
            self.call_search = None
            if self.attention.attending or self.tracking:
                self.get_logger().info('driving: head centred, not looking at people')
            if self.attention.attending:
                self.release_attention()
            self.stop_tracking()
            if self.center_client.service_is_ready():
                self.center_client.call_async(Trigger.Request())
        self.was_driving = driving

    def update_attention(self):
        self.check_conversation()
        idle = not self.driving() and not self.low_battery
        busy_head = bool(self.tracking) and not self.attention.attending
        change = self.attention.update(time.monotonic(), idle, self.greet, busy_head)
        if change == 'start':
            self.get_logger().info('someone is here: looking at them')
            self.unknown_asked = -1e9   # a stranger in this look is asked their name
            self.executor.create_task(self.greeting_look)
        elif change == 'end':
            self.get_logger().info('done looking at them')
            with self.roster_lock:
                self.roster.end()
            self.stop_tracking()

    def look_at_caller(self):
        """Called by the wake word: turn to the caller's face for the conversation that
        follows (start_call_look). During a trip the trip is stopped first (the owner,
        2026-12-12: the caller comes first); teleop is not stopped, and the look waits
        for the robot to stand still."""
        self.attention.resume()     # after a stop: greeting looks (if on) allowed again
        if self.low_battery:
            return
        if self.current is not None or self.driving():
            if self.current is not None:
                self.get_logger().info('called during a trip: stopping it to turn to them')
            self.stop()     # cancels every Nav2 goal (anyone's)
            self.attention.resume()
            self.executor.create_task(self.look_when_still)
            return
        self.start_call_look()

    async def look_when_still(self):
        """The look at the caller once the robot stands still (drive_hold_s after the
        last motion), at most 10 s later."""
        end = time.monotonic() + 10.0
        while self.current is not None or self.driving():
            if time.monotonic() >= end:
                self.get_logger().info('called while driving: still moving, no look')
                return
            await self.sleep(0.2)
        self.start_call_look()

    def start_call_look(self):
        """Look for the caller for the conversation (head_owner 'conversation'): someone
        in view (a person or a face) is followed, body first, then up to the face (the
        tracker's "face"); nobody in view: the head looks around for them first
        (search_for_caller). Not the greeting's look: no greeting, no stranger asked, no
        lost events to the agent. Ends with the conversation (the owner, 2026-12-12)."""
        if self.low_battery or self.attention.attending:
            return
        if self.tracking and self.head_owner != 'conversation':
            return          # following something they asked for ("watch the ball")
        self.head_owner = 'conversation'
        last = self.attention.last_seen
        if last is not None and time.monotonic() - last < 0.5:
            self.call_search = None
            self.get_logger().info('called: following the caller (body, then face)')
            self.executor.create_task(self.track, 'face')
        else:
            token = self.call_search = object()
            self.get_logger().info('called: nobody in view, looking around for them')
            self.executor.create_task(self.search_for_caller, token)

    async def search_for_caller(self, token):
        """Turn the head left, then right (pan +-35 deg, a little up) until a person or a
        face is in view, then follow them up to the face; nobody: back to the centre."""
        for pan, up in self.call_search_poses:
            if token is not self.call_search:
                return
            ok, _, _, _ = await self.look(pan, -up)     # the head's tilt is + down
            self.head_owner = 'conversation'            # look() handed the head over
            if not ok or token is not self.call_search:
                return
            arrived = time.monotonic()
            while time.monotonic() - arrived < self.call_search_dwell:
                if token is not self.call_search:
                    return
                last = self.attention.last_seen
                if last is not None and last > arrived + 0.2:
                    self.get_logger().info(f'called: found someone at {pan:.0f} deg, '
                                           'following them (body, then face)')
                    await self.track('face')
                    return
                await self.sleep(0.1)
        if token is self.call_search:
            self.get_logger().info('called: nobody found, head back to the centre')
            self.call_search = None
            await self.look(0.0, 0.0)
            self.head_owner = None

    async def greeting_look(self):
        """Start the greeting's look, unless it was stopped meanwhile: the task runs a
        moment after the look began, and a "stop" in between came before it (the head
        stopped, then followed the owner again)."""
        if not self.attention.attending:
            return
        await self.wait_awake('track')
        if not self.attention.attending:
            return
        self.head_owner = 'greeting'
        await self.track('face')
        if not self.attention.attending and self.head_owner == 'greeting':
            self.stop_tracking()        # stopped while the tracker was being started

    def release_attention(self):
        """The head is wanted for something else (a look, track or drive)."""
        self.head_owner = 'other'
        self.attention.release()

    def load_settings(self):
        try:
            with open(self.settings_path) as f:
                return json.load(f)
        except (OSError, ValueError):
            return {}

    def save_setting(self, key, value):
        settings = self.load_settings()
        settings[key] = value
        try:
            os.makedirs(self.data_dir, exist_ok=True)
            with open(self.settings_path, 'w') as f:
                json.dump(settings, f)
        except OSError as e:
            self.get_logger().error(f'could not save {self.settings_path}: {e}')

    def set_quiet(self, enabled):
        self.quiet = bool(enabled)
        self.save_setting('quiet', self.quiet)
        self.get_logger().info(f'quiet: {"on" if self.quiet else "off"}')
        self.state_changed()

    def set_persona(self, persona):
        """Switch the persona; returns (ok, message)."""
        persona = str(persona).strip().lower()
        if persona not in PERSONAS:
            return False, f'no persona {persona!r}: {" or ".join(PERSONAS)}'
        if persona == self.persona:
            return True, f'already the {persona}'
        self.persona = persona
        self.save_setting('persona', persona)
        if self.link is not None:
            self.link.set_enabled(persona == 'assistant')
        self.get_logger().info(f'persona: {persona}')
        self.state_changed()
        if persona == 'creature':
            return True, 'the creature: the agent is switched off'
        return True, 'the assistant: the agent may connect again'

    async def forget_me_by_voice(self):
        ok, message, name = await self.forget_face('me')
        self.say(f'Okay {name}, I forgot your face.' if ok else
                 "I don't know your face.")
        self.state_changed()

    async def on_remember_face(self, request, response):
        """The phone page's Remember me: the face in front of the camera, under a name."""
        ok, message, _ = await self.remember_face(request.name.strip())
        response.success, response.message = ok, message
        self.state_changed()
        return response

    async def on_forget_face(self, request, response):
        ok, message, _ = await self.forget_face(request.name.strip())
        response.success, response.message = ok, message
        self.state_changed()
        return response

    def on_set_persona(self, request, response):
        response.success, response.message = self.set_persona(request.persona)
        return response

    def on_set_quiet(self, request, response):
        self.set_quiet(request.data)
        response.success = True
        response.message = 'quiet: I only answer when asked' if self.quiet else 'talking again'
        return response

    def on_set_greet(self, request, response):
        self.set_greet(request.data)
        response.success = True
        response.message = ('I will look out for people' if self.greet else
                            'I will not follow or look at anyone until you say so')
        return response

    def set_greet(self, enabled):
        self.greet = bool(enabled)
        if self.greet:
            self.attention.resume()
            self.attention.rearm()      # look at whoever is here now, not only newcomers
        self.save_setting('greet_people', self.greet)
        if not self.greet:
            # "stop watching": off until switched on again, whatever the head followed
            self.attention.dismiss()
            self.stop_tracking()
        self.get_logger().info(f'greeting people: {"on" if self.greet else "off"}')
        self.state_changed()

    def faces_again(self):
        """Report the faces in view again (agent just connected, or a new look):
        face events sent while nobody answered them are not lost."""
        self.faces_seen = {}
        self.unknown_asked = -1e9

    def names_in_view(self, within=2.0):
        now = self.get_clock().now().nanoseconds * 1e-9
        return [n for n, t in self.faces_seen.items() if now - t < within]

    def on_head_moving(self, msg):
        self.head_moving = msg.data

    def on_tracker_status(self, msg):
        lost = msg.active and msg.lost
        if msg.target != self.tracking:
            self.tracking = msg.target
            self.state_changed()
        if lost and not self.tracking_lost:
            self.get_logger().info(f'tracking: lost {msg.target}')
            if self.attention.attending:
                self.attention.release()   # a look of its own: the agent did not ask
            elif self.head_owner == 'conversation':
                pass                       # the caller's look: the agent did not ask
            else:
                self.emit({'kind': 'track_lost', 'target': msg.target})
        self.tracking_lost = lost

    async def track(self, target, track_id=0):
        """Follow target with the head (tracker node), preferring the face with the
        Hailo's track_id (0 = any); returns (ok, message)."""
        if self.driving():
            return False, 'I keep my head straight ahead while driving'
        if not self.track_client.service_is_ready():
            return False, 'my head tracking is not running'
        await self.wait_awake('track')
        response = await self.track_client.call_async(
            Track.Request(target=target, track_id=int(track_id)))
        return response.success, response.message

    def stop_tracking(self):
        if self.untrack_client.service_is_ready():
            self.untrack_client.call_async(Trigger.Request())

    async def look(self, pan_deg, tilt_deg):
        """Point the head (degrees, 0, 0 = straight ahead); returns (ok, message, pan, tilt)."""
        if self.driving() and (pan_deg or tilt_deg):
            return False, 'I keep my head straight ahead while driving', None, None
        self.release_attention()
        # The tracker would turn the head straight back (and replace this move)
        if self.untrack_client.service_is_ready():
            await self.untrack_client.call_async(Trigger.Request())
        if not self.head_client.wait_for_server(timeout_sec=1.0):
            return False, 'my head is not working right now', None, None
        goal = MoveHead.Goal(pan=math.radians(pan_deg), tilt=math.radians(tilt_deg))
        handle = await self.head_client.send_goal_async(goal)
        if not handle.accepted:
            return False, 'my head refused to move', None, None
        response = await handle.get_result_async()
        result = response.result
        pan, tilt = math.degrees(result.pan), math.degrees(result.tilt)
        return response.status == GoalStatus.STATUS_SUCCEEDED, result.message, pan, tilt

    async def capture_photo(self, timeout=3.0):
        """Return one JPEG from the camera (shrunk to photo_width), or None.

        Frames that arrive while the head moves or settles are skipped (blurred,
        or not where the head points); the timeout counts from the call, or
        from waking up (the Hailo's first frames come ~3 s after its start).
        """
        if await self.wait_awake('photo'):
            timeout += 5.0
        with self.photo_lock:
            self.photo_wanted += 1
            self.photo_raw = None
        self.camera_tap.want('photo', True)
        try:
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                with self.photo_lock:
                    raw, self.photo_raw = self.photo_raw, None
                if raw is not None:
                    msg = deserialize_message(raw, CompressedImage)
                    return self.shrink(bytes(msg.data))
                await self.sleep(0.1)
            return None
        finally:
            with self.photo_lock:
                self.photo_wanted -= 1
                if not self.photo_wanted:
                    self.camera_tap.want('photo', False)

    # Photos on the move for relocalization

    def keyframe_blocked(self):
        """Why no photo can be kept now, or None."""
        if self.lifted or self.low_battery or self.localizing:
            return 'busy (lifted, low battery or looking around)'
        if self.map_session is not None:
            return 'mapping'
        if self.power_state not in (None, 'awake'):
            return f'power {self.power_state}'
        if self.head_moving:
            return 'head moving'
        if self.amcl is None:
            return 'no AMCL pose'
        if self.amcl_updates < self.kf_min_updates:
            return f'{self.amcl_updates} AMCL updates since the last pose estimate'
        if self.amcl_at is None or time.monotonic() - self.amcl_at > self.kf_amcl_fresh:
            return 'AMCL not updating'
        _, pos_std, yaw_std = self.certainty()
        if pos_std >= self.kf_max_pos_std or yaw_std >= self.kf_max_yaw_std:
            return f'not sure enough (+-{pos_std:.2f} m, +-{yaw_std:.2f} rad)'
        return None

    def camera_pose(self, t):
        """(x, y, yaw) of the camera in the map at time t, and its pitch on the robot.

        AMCL's latest map -> odom (it lags while driving and changes slowly) times the
        odometry's odom -> camera at t (smooth, follows the head); None without TF.
        """
        try:
            m = self.tf_buffer.lookup_transform(self.map_frame, self.odom_frame, Time())
            o = self.tf_buffer.lookup_transform(self.odom_frame, self.camera_frame, t)
            b = self.tf_buffer.lookup_transform(self.base_frame, self.camera_frame, t)
        except TransformException:
            return None
        mt, ot = m.transform, o.transform
        theta = yaw_of(mt.rotation)
        ox, oy = ot.translation.x, ot.translation.y
        x = mt.translation.x + math.cos(theta) * ox - math.sin(theta) * oy
        y = mt.translation.y + math.sin(theta) * ox + math.cos(theta) * oy
        yaw = math.atan2(math.sin(theta + yaw_of(ot.rotation)),
                         math.cos(theta + yaw_of(ot.rotation)))
        q = b.transform.rotation
        pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
        return x, y, yaw, pitch

    def motion_at(self, t, span=0.2):
        """(turn rate rad/s, speed m/s) of the robot over the span s before t, or None."""
        try:
            a = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame,
                                                t - Duration(seconds=span))
            b = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame, t)
        except TransformException:
            return None
        turn = yaw_of(b.transform.rotation) - yaw_of(a.transform.rotation)
        turn = math.atan2(math.sin(turn), math.cos(turn))
        dx = b.transform.translation.x - a.transform.translation.x
        dy = b.transform.translation.y - a.transform.translation.y
        return turn / span, math.hypot(dx, dy) / span

    def keyframe_tick(self):
        """Keep the frame wanted at the last tick; want the next one if a photo would help."""
        with self.kf_lock:
            raw, self.kf_frame = self.kf_frame, None
        if raw is not None:
            try:
                self.keep_keyframe(raw)
            except Exception as e:  # a photo is never worth stopping the brain
                self.get_logger().warning(f'keyframe: {type(e).__name__}: {e}')
        now = time.monotonic()
        why = self.keyframe_blocked()
        if why is None:
            pose = self.camera_pose(Time())
            if pose is None:
                why = 'no camera pose (TF)'
            elif abs(pose[3]) > self.kf_max_tilt:
                why = f'head tilted {math.degrees(pose[3]):.0f} deg'
            elif not self.keyframes.wants(*pose[:3]):
                why = 'this spot and direction has a recent photo'
        want = why is None
        if why is not None and self.driving():
            self.get_logger().info(f'photos for relocalization: none while driving: {why}',
                                   throttle_duration_sec=30.0)
        if want:
            self.kf_wanted_at = now
            self.camera_tap.want('keyframes', True)
        elif now - self.kf_wanted_at > self.kf_hold:
            self.camera_tap.want('keyframes', False)
        self.kf_want = want

    def on_camera_raw(self, raw):
        """A camera frame (serialized), on the camera tap's thread."""
        if self.kf_want:
            self.kf_want = False
            with self.kf_lock:
                self.kf_frame = raw
        # a photo: not while the head moves or settles (blurred, or not where it points)
        if self.photo_wanted and not self.head_moving:
            with self.photo_lock:
                self.photo_raw = raw

    def keep_keyframe(self, raw):
        """Keep a camera frame with the camera's pose when it was taken, if all is still well."""
        msg = deserialize_message(raw, CompressedImage)
        stamp = Time.from_msg(msg.header.stamp)
        why = 'no stamp on the frame' if stamp.nanoseconds == 0 else self.keyframe_blocked()
        pose = motion = None
        if why is None:
            t = stamp - Duration(seconds=self.kf_latency)
            pose, motion = self.camera_pose(t), self.motion_at(t)
            if pose is None or motion is None:
                why = "no TF at the frame's time"
            elif abs(motion[0]) > self.kf_max_turn_rate:
                why = f'turning at {motion[0]:.2f} rad/s'
            elif abs(pose[3]) > self.kf_max_tilt:
                why = f'head tilted {math.degrees(pose[3]):.0f} deg'
            elif not self.keyframes.wants(*pose[:3]):
                why = 'this spot and direction has a recent photo'
            elif self.person_near(stamp.nanoseconds):
                why = 'a person in view'
        if why is not None:
            self.get_logger().info(f'photos for relocalization: frame not kept: {why}',
                                   throttle_duration_sec=30.0)
            return
        x, y, yaw, _ = pose
        jpeg = self.shrink(bytes(msg.data))
        try:
            measured = measure(jpeg)
        except ImportError:
            measured = None
        _, pos_std, yaw_std = self.certainty()
        meta = {'x': round(x, 3), 'y': round(y, 3), 'yaw': round(yaw, 4),
                'pos_std': round(pos_std, 3), 'yaw_std': round(yaw_std, 4),
                'turn_rate': round(motion[0], 3), 'speed': round(motion[1], 3)}
        if measured is not None:
            meta['brightness'], meta['sharpness'] = round(measured[0], 1), round(measured[1], 1)
        if self.keyframes.add(jpeg, meta) is not None:
            self.kf_new += 1
            self.get_logger().info(
                f'photos for relocalization: {self.kf_new} new since start, '
                f'{len(self.keyframes.photos)} on this map', throttle_duration_sec=60.0)

    def person_near(self, stamp_ns):
        """Whether the Hailo saw a person or a face within keyframe_person_gap_s of a frame
        (the stills carry their detections' stamp; privacy: no photo of anyone is kept)."""
        gap = self.kf_person_gap * 1e9
        return any(abs(s - stamp_ns) <= gap for s in list(self.person_stamps))

    def shrink(self, jpeg):
        try:
            import cv2
            import numpy as np
        except ImportError:
            return jpeg
        image = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is None or image.shape[1] <= self.photo_width:
            return jpeg
        height = round(image.shape[0] * self.photo_width / image.shape[1])
        image = cv2.resize(image, (self.photo_width, height), interpolation=cv2.INTER_AREA)
        ok, out = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 80])
        return out.tobytes() if ok else jpeg

    async def remember_face(self, name, same_person=False):
        """Ask the Hailo node to save the face in view as name; returns (ok, message, next).

        same_person: they confirmed they are the one already saved under name (another
        angle or light), or this is one more view while enrolling: a face that looks
        different from the saved one is then added to that name. next: what the agent
        should do after (more views of a new face), or ''.
        """
        if not self.save_face_client.service_is_ready():
            return False, 'face recognition is not running', ''
        if name.islower():
            name = name.title()     # one spelling per person: "stefanos" -> "Stefanos"
        if not name or name.lower() in SELF_NAMES:
            return False, 'Type your name first', ''
        known = self.people.names()
        if name not in known and len(known) >= self.max_people:
            return False, (f'I already know {len(known)} people ({", ".join(known)}): '
                           f'forget someone first'), ''
        # The face it is getting to know (others may be in view), else the closest one
        with self.roster_lock:
            track_id, face_name = self.roster.save_target()
        if track_id:
            known = [face_name] if face_name and face_name != name else []
        else:
            known = [n for n in self.names_in_view() if n != name]

        async def save(append):
            r = await self.save_face_client.call_async(
                SaveGalleryItem.Request(id=name, append=append, track_id=track_id))
            return save_outcome(r.result, r.message), r.message

        # The head turns to them itself (greeting people may be off, or the look over):
        # a face at the picture's edge was never framed and saving failed (2026-12-12)
        if self.tracking != 'face' and not self.driving():
            await self.track('face', track_id)
        if not await self.wait_framed(track_id, 4.0, centred=False):
            # A face cut by the picture's edge saves badly (matched poorly later)
            self.get_logger().info(f'remember face {name}: not whole in the picture')
            return False, "I can't see their whole face", (
                'ask them to step back a little and look at you, then call remember_face '
                'again')
        outcome, raw = await save(False)
        if outcome == 'distant' and same_person:
            # Safe here: append only renames when the face is close to another name's
            outcome, raw = await save(True)
            if outcome == 'added':
                self.get_logger().info(f'added a view of {name}')
                return True, f'I added this view of {name}', ''
        self.get_logger().info(f'remember face {name}: {outcome} ({raw})')
        if outcome == 'added':
            self.people.seen(name)      # known from now on (the page's list, max_people)
            self.unknown_asked = self.get_clock().now().nanoseconds * 1e-9
            if same_person:
                return True, f'I added this view of {name}', ''
            self.executor.create_task(self.collect_views, name, track_id)
            return True, (f'I will remember {name}. Tell them to turn their head slowly to '
                          f'one side and the other, so I learn their face from more angles'), (
                'the extra views are added by themselves: call nothing')
        if outcome == 'same':
            return True, (f'I already know this view of {name}' if same_person
                          else f'I already know you, {name}'), ''
        if outcome == 'other_name':
            return False, (f'I already know this face as {known[0]}' if len(known) == 1
                           else 'I already know this face under another name'), ''
        if outcome == 'distant':
            return False, (f'I know a face called {name} that looks different'), (
                f'ask if they are the {name} you know (another angle or other light); if '
                f'yes, call remember_face again with same_person true; if not, ask for '
                f'another name, like with their last name')
        if outcome == 'many':
            return False, 'I see more than one face; only one person please', ''
        if outcome == 'none':
            if track_id:
                return False, "I can't see their face right now", (
                    'ask them to look at you, then call remember_face again')
            return False, "I can't see a face", ''
        return False, raw or 'face recognition failed', ''

    async def collect_views(self, name, track_id=0, seconds=12.0, views=2):
        """After a new face: add up to views more views of it while they turn their head
        (one photo from one angle recognises poorly). A view only goes in when it looks
        different from the saved ones ('distant'), so append cannot rename anyone.
        track_id: their face's (others may be in view). Then the next stranger in view."""
        added = 0
        end = time.monotonic() + seconds
        while added < views and time.monotonic() < end:
            await self.sleep(1.0)
            with self.roster_lock:
                if self.roster.active and track_id:
                    track_id = self.roster.partner      # a new id: out of view a moment
            box = self.face_box(track_id)
            if box is None or not framed(box, centred=False):
                continue            # this view cut by the edge: wait for a whole one
            r = await self.save_face_client.call_async(
                SaveGalleryItem.Request(id=name, append=False, track_id=track_id))
            outcome = save_outcome(r.result, r.message)
            if outcome in ('other_name', 'many'):
                break               # someone else, or more than one face: stop
            if outcome == 'distant':
                r = await self.save_face_client.call_async(
                    SaveGalleryItem.Request(id=name, append=True, track_id=track_id))
                if save_outcome(r.result, r.message) == 'added':
                    added += 1
        self.get_logger().info(f'{name}: {added} more view(s) saved')
        await self.next_stranger(name)

    async def forget_face(self, name):
        """Ask the Hailo node to delete a face; returns (ok, message, name).

        name "me" (or empty): the one talking, the caller or the only known face in
        view ("forget me", "delete my name")."""
        if not self.delete_face_client.service_is_ready():
            return False, 'face recognition is not running', name
        if name.lower() in SELF_NAMES:
            in_view = self.names_in_view()
            name = self.caller_name() or (in_view[0] if len(in_view) == 1 else '')
            if not name:
                return False, ('I cannot tell who you are: face recognition does not '
                               'know the face in front of me'), ''
        # The gallery's ids are exact: try the usual spellings
        for candidate in dict.fromkeys([name, name.title(), name.lower(), name.capitalize()]):
            response = await self.delete_face_client.call_async(
                DeleteGalleryItem.Request(id=candidate))
            if response.result == 0:
                self.faces_seen.pop(candidate, None)
                self.people.forget(candidate)
                if self.caller is not None and self.caller['name'] == candidate:
                    self.caller['name'] = None
                # Still in front of the robot, now a stranger: not asked their name
                # straight after asking to be forgotten
                self.unknown_asked = self.get_clock().now().nanoseconds * 1e-9
                self.get_logger().info(f'forgot the face of {candidate}')
                return True, f'I forgot the face and name of {candidate}', candidate
            if response.result != 1:
                return False, response.message or 'face recognition failed', name
        return False, f'I do not know a face called {name}', name

    def set_pose_estimate(self, place):
        """Tell AMCL the robot is at a place (startup localization from a photo)."""
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = place.x
        msg.pose.pose.position.y = place.y
        msg.pose.pose.orientation.z = math.sin(place.yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(place.yaw / 2.0)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.25   # 0.5 m
        msg.pose.covariance[35] = 0.25                           # 0.5 rad
        self.publish_pose(msg)
        self.get_logger().info(f'pose estimate: at {place.name}')

    # Voice

    def on_voice_stop(self, msg):
        self.get_logger().info('stop (voice): everything')
        self.stop_everything(hush=True)
        self.emit({'kind': 'stopped_by_voice'})

    def on_wake(self, _msg):
        # The wake word alone is no request: in quiet mode it opens no answer window
        self.busy()
        self.hush_until = self.end_until = 0.0     # a new conversation
        self.conversation_open = True
        self.heard_since_wake = False
        self.talk_at = time.monotonic()
        self.call_looked = False        # looked for once the agent hears real words
        self.caller = {'at': time.monotonic(), 'name': None, 'done': False}
        if self.greet:                  # a bare wake greets a known face only if greeting
            self.executor.create_task(self.greet_caller, self.caller)

    def on_heard(self):
        """The agent's Whisper heard real words after the wake word: a real caller (the
        wake word alone fired on music and the TV), so stop a trip and look for them."""
        if self.call_looked or not self.conversation_open:
            return
        self.call_looked = True
        self.get_logger().info('heard words after the wake word: looking for the caller')
        self.look_at_caller()

    def on_voice_nothing(self, msg):
        """Nothing said after the wake word (the voice node gave up, ~4 s): a false wake
        or a change of mind; the look for the caller ends now, not 15 s later."""
        if self.conversation_open and not self.heard_since_wake and self.reply_due is None:
            self.end_conversation_look(f'nothing said after the wake word: {msg.data}')

    def on_web_talk(self, msg):
        if self.mode != 'remote' or self.link is None:
            self.get_logger().warning('talk from the phone: no agent (Whisper) connected')
            return
        self.busy()
        audio = base64.b64encode(bytes(msg.samples.tobytes())).decode('ascii')
        self.link.send({'type': 'utterance', 'relay': True, 'audio': audio,
                        'rate': msg.sample_rate})
        seconds = len(msg.samples) / max(msg.sample_rate, 1)
        self.get_logger().info(f'talk from the phone: {seconds:.1f} s sent to the agent')

    def on_utterance(self, msg):
        self.busy()
        self.talked()
        self.conversation_open = True
        self.heard_since_wake = True
        command = None
        # An answer to the agent's question goes to the agent: Vosk squeezes anything
        # into its few phrases ("Stefanos", the answer to "what is your name?", came out
        # as "stop" at 1.00). "Rainbow, stop" still works then: a wake is no follow-up.
        answer = msg.follow_up and self.mode == 'remote'
        if msg.command and msg.command_confidence >= self.command_confidence and not answer:
            command = parse(msg.command, self.place_names())
        if command is not None:
            self.last_asked = time.monotonic()      # a command (stop closes it again)
            self.local_command(msg.command, command)
        elif self.mode == 'remote':
            self.last_asked = time.monotonic()      # a request for the agent
            audio = base64.b64encode(bytes(msg.samples.tobytes())).decode('ascii')
            out = {'type': 'utterance', 'audio': audio, 'rate': msg.sample_rate,
                   'follow_up': msg.follow_up}
            speaker = self.caller_name()
            if speaker:
                out['speaker'] = speaker    # face recognition: who is talking
                # Greeted by name once per greet_gap_s (the agent greets a new speaker)
                out['speaker_greet'] = self.people.should_greet(speaker)
                out['speaker_info'] = self.people.info(speaker)
                if out['speaker_greet']:
                    self.people.greeted(speaker)
            if self.caller is not None and not msg.follow_up:
                self.caller['done'] = True  # greeted with the reply, not on its own
            self.reply_due = time.monotonic()
            self.link.send(out)
        elif not msg.follow_up and not self.quiet:   # maybe only noise after the wake word
            if self.persona == 'creature':
                self.say("Sorry, I didn't catch that.")
            else:
                self.say("I'm offline right now. I can go to places I know, come back, "
                         'stop, look around, or go to sleep.')

    def caller_name(self):
        """The caller's name while their call is fresh, else None."""
        c = self.caller
        if c is None or time.monotonic() - c['at'] > self.caller_wait + 10.0:
            return None
        return c['name'] or next(iter(self.names_in_view()), None)

    async def greet_caller(self, caller):
        """Only "hey Rainbow" and no words after it: once the face is known, the agent
        greets them by name (with words, the name goes with the utterance instead)."""
        await self.sleep(self.caller_wait)
        if caller is not self.caller or caller['done'] or self.mode != 'remote':
            return
        name = caller['name'] or next(iter(self.names_in_view()), None)
        caller['done'] = True
        if name:
            greet = self.people.should_greet(name)
            recently = '' if greet else ' (greeted recently)'
            self.get_logger().info(f'called by {name}{recently}')
            self.emit({'kind': 'caller', 'name': name, 'greet': greet,
                       **self.people.info(name)})
            if greet:
                self.people.greeted(name)

    async def say_after(self, seconds, text):
        await self.sleep(seconds)
        self.say(text)

    async def sleep(self, seconds):
        """Wait without blocking the executor (for coroutines on it)."""
        future = Future()
        timer = self.create_timer(seconds, lambda: future.done() or future.set_result(True),
                                  callback_group=self.group)
        try:
            await future
        finally:
            self.destroy_timer(timer)

    # Relocalization (rainbow_brain.relocalize)

    def reloc_status(self, state, text, **extra):
        """Publish a step of the relocalization running (/relocalize/status)."""
        self.reloc_pub.publish(String(data=json.dumps(dict(state=state, text=text, **extra))))

    def load_matcher(self):
        try:
            started = time.monotonic()
            self.matcher = MapMatcher(self.map_yaml)
            self.get_logger().info(f'relocalization: map {self.map_yaml} ready '
                                   f'({time.monotonic() - started:.1f} s)')
        except Exception as e:  # no relocalization, the rest works
            self.get_logger().warning(f'relocalization off: cannot load {self.map_yaml}: {e}')

    def can_relocalize(self):
        return (self.matcher is not None and not self.low_battery and not self.lifted
                and self.map_session is None)

    def check_relocalize(self):
        """AMCL not sure for relocalize_after_s at rest: relocalize without moving."""
        now = time.monotonic()
        word = self.certainty()[0] if self.amcl is not None else ''
        if self.amcl is None or word == 'sure':
            self.unsure_since = None
            self.reloc_soon = False
            self.reloc_backoff = self.reloc_retry
            if self.amcl is not None:
                self.set_carried(False)
            return
        if self.unsure_since is None:
            self.unsure_since = now
        last = self.last_motion
        if self.carried and last is not None and last > self.carried_at and not self.lifted:
            # Driven since the put-down (teleop, a goal): a person drove it, so it is on the
            # floor; relocalize at rest, turning, as after a drive of its own (the owner,
            # 2026-12-12)
            self.get_logger().info('driven since the put-down: on the floor, relocalizing at '
                                   'rest again')
            self.set_carried(False)
            self.reloc_backoff = self.reloc_retry
        if (self.reloc_rest_pose and last is not None and last > self.reloc_rest_pose_at
                and not self.driving()):
            # Driven since that pose: a short drive gave AMCL one update (the lidar spins up
            # ~2.5 s into it), never the six that lifted this, so after pose_keeper's pose
            # it waited and never relocalized (2026-12-13)
            self.get_logger().info('driven since the pose estimate: relocalizing at rest '
                                   'if not sure')
            self.reloc_rest_pose = False
            self.unsure_since = now
        wait = self.reloc_after_lost if word == 'lost' else self.reloc_after
        blocked = (not self.can_relocalize() or self.localizing or self.reloc_rest_pose
                   or self.carried or self.power_state not in (None, 'awake') or self.driving()
                   or now - self.reloc_last < self.reloc_backoff)
        soon = not blocked and now - self.unsure_since >= wait - 3.0
        if soon != self.reloc_soon:
            self.reloc_soon = soon      # the lidar spins up (~2.5 s) before the search
            self.publish_lidar_wanted()
        if blocked or now - self.unsure_since < wait:
            return
        self.executor.create_task(self.relocalize_at_rest)

    async def relocalize_at_rest(self):
        # Not carried since it was last sure: it is on the floor, where it drove itself, so
        # it may turn to confirm (the owner: "why press Relocalize? it was not picked up")
        found, how = await self.relocalize('not sure at rest', move=not self.carried)
        if not found:
            self.reloc_backoff = min(2.0 * self.reloc_backoff, 600.0)
            self.get_logger().info(f'relocalization at rest: {how}; again in '
                                   f'{self.reloc_backoff:.0f} s')

    async def in_thread(self, fn, *args, **kwargs):
        """Run fn on a thread (the search takes seconds on the Pi) without blocking ROS."""
        out = {}

        def run():
            try:
                out['value'] = fn(*args, **kwargs)
            except Exception as e:  # handed back to the caller
                out['error'] = e

        thread = threading.Thread(target=run, daemon=True)
        thread.start()
        while thread.is_alive():
            await self.sleep(0.1)
        if 'error' in out:
            raise out['error']
        return out['value']

    def laser_in_base(self, frame):
        """(x, y, yaw) of the scan frame on base_frame (fixed; asked once)."""
        if frame not in self.laser_offsets:
            try:
                t = self.tf_buffer.lookup_transform(self.base_frame, frame, Time()).transform
            except TransformException as e:
                self.get_logger().warning(f'relocalization: no TF {self.base_frame} -> '
                                          f'{frame} ({e}); assuming the lidar at the centre')
                return 0.0, 0.0, 0.0
            self.laser_offsets[frame] = (t.translation.x, t.translation.y, yaw_of(t.rotation))
        return self.laser_offsets[frame]

    async def take_scan(self, min_points=100, timeout=10.0):
        """One lidar scan (ranges, angles, laser pose on base), or None; the lidar is asked
        for while localizing. Scans with fewer than min_points returns (spinning up from
        standby: a put-down's first search got none) are skipped."""
        self.publish_lidar_wanted()
        with self.scan_lock:
            self.scan_wanted += 1
            self.scan_msg = None
        try:
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                with self.scan_lock:
                    msg, self.scan_msg = self.scan_msg, None
                if msg is not None:
                    r, a = scan_points(list(msg.ranges), msg.angle_min, msg.angle_increment,
                                       msg.range_min, msg.range_max)
                    if len(r) >= min_points:
                        return r, a, self.laser_in_base(msg.header.frame_id)
                await self.sleep(0.1)
            return None
        finally:
            with self.scan_lock:
                self.scan_wanted -= 1

    async def send_pose_estimate(self, x, y, yaw, pos_std, yaw_std, repeat=3):
        """Tell AMCL the robot is at (x, y, yaw); sent a few times (one can be lost)."""
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.map_frame
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.pose.covariance[0] = msg.pose.covariance[7] = pos_std ** 2
        msg.pose.covariance[35] = yaw_std ** 2
        for i in range(repeat):
            msg.header.stamp = self.get_clock().now().to_msg()
            self.publish_pose(msg)
            await self.sleep(0.5)
        self.get_logger().info(f'pose estimate: x {x:.2f} y {y:.2f} '
                               f'yaw {math.degrees(yaw):.0f} deg (+-{pos_std:.2f} m)')

    async def search_pose(self, scan):
        """One look: the earlier look's candidates re-checked where they are now (~1 s), or
        the whole map (5-6 s on the Pi) when there are none or none fits; every candidate
        scored on the earlier looks too, averaged (relocalize.with_views)."""
        r, a, laser = scan
        odom, now, started = self.odom_pose(), time.monotonic(), time.monotonic()
        # Earlier looks only from (about) here: turning in place keeps the odometry good,
        # driving does not (a look before a 1.2 m trip spoiled every candidate, 2026-12-10)
        fresh = (lambda items, at, o: [
            i for i in items if now - i[at] < self.reloc_view_s
            and math.hypot(i[o][0] - odom[0], i[o][1] - odom[1]) < 0.25])
        views = fresh(self.reloc_views, 4, 3) if odom is not None else []
        pool = fresh(self.reloc_pool, 2, 1) if odom is not None else []

        async def scored(candidates):
            if not views:
                return (*decide(candidates, self.reloc_min_on_walls, self.reloc_max_through,
                                self.reloc_margin), candidates)
            seen = [((v[0], v[1], v[2]), compose(inverse(v[3]), odom)) for v in views[-3:]]
            # The best 8 only, closely (the odometry is good over a turn in place): 15 with
            # a wide search took 7-12 s a look on the Pi (2026-12-10)
            both = await self.in_thread(with_views, self.matcher, candidates[:8], seen)
            return (*decide(both, self.reloc_min_on_walls - 0.05,
                            self.reloc_max_through + 0.05, self.reloc_margin), both)

        how, status, best, candidates = 'whole map', 'none', None, []
        if pool:
            poses = [compose(p[0], compose(inverse(p[1]), odom)) for p in pool]
            near = await self.in_thread(local_candidates, self.matcher, r, a, poses, laser)
            status, best, candidates = await scored(near)
            how = 'earlier candidates'
        if status == 'none':
            whole = await self.in_thread(self.matcher.search, r, a, laser,
                                         min_on_walls=self.reloc_min_on_walls,
                                         max_through=self.reloc_max_through,
                                         margin=self.reloc_margin)
            status, best, candidates = await scored(whole.candidates)
            how = 'whole map'
        if odom is not None:
            self.reloc_pool = [(c.pose, odom, now) for c in candidates[:8]]
            self.reloc_views = (views + [(r, a, laser, odom, now)])[-4:]
        result = Result(status, best, candidates, time.monotonic() - started)
        self.get_logger().info(
            f'relocalization: {status} in {result.seconds:.1f} s ({how}, '
            f'{len(views) + 1} look{"s" if views else ""})' + (
                f': x {best.pose[0]:.2f} y {best.pose[1]:.2f} '
                f'yaw {math.degrees(best.pose[2]):.0f} deg, on walls {best.on_walls:.2f}, '
                f'through walls {best.through:.0%}' if best else ''))
        return result

    async def confirm_pose(self):
        """Turn there and back so AMCL takes in new scans, up to 3 times while it closes in;
        (ok, why not). A turn Nav2 refuses (its collision check: something close to the
        footprint, 2026-12-10 in the passage) is tried the other way, then half as far;
        'blocked' if none goes. Sure, the scan must still roughly fit at AMCL's pose."""
        self.reloc_status('active', 'Turning 30° there and back to check', move=True)
        half = self.reloc_confirm_turn / 2.0
        angle = None
        for angle_ in (self.reloc_confirm_turn, -self.reloc_confirm_turn, half, -half):
            if self.reloc_stopped:
                return False, 'stopped'
            ok, message = await self.free_turn(angle_)
            if ok:
                angle = angle_
                break
            if message in ('cancelled', 'replaced by a new goal'):
                return False, message
            self.get_logger().info(f'relocalization: a {math.degrees(angle_):.0f} deg turn '
                                   f'failed ({message})')
        if angle is None:
            return False, 'blocked'
        word = pos_std = yaw_std = None
        for settle in range(3):         # out (done the first time) and back, sides alternating
            if self.reloc_stopped:
                return False, 'stopped'
            if settle:
                # Close but not sure (0.18 m / 0.22 rad, 0.42 m on 2026-12-10): more turns let
                # AMCL settle; a new search sent a new pose, which reset it (sure, rough, lost)
                self.reloc_status('active', 'Not sure yet: one more turn', move=True)
                angle = -angle
                if not (await self.free_turn(angle))[0]:
                    break
            await self.free_turn(-angle)
            await self.sleep(1.0)
            word, pos_std, yaw_std = self.certainty()
            if word == 'sure' or pos_std >= 1.0:
                break
        if word != 'sure':
            return False, f'AMCL is not sure (+-{pos_std:.2f} m, +-{yaw_std:.2f} rad)'
        return await self.amcl_fits()

    async def amcl_fits(self):
        """AMCL sure, does the scan fit where it says? (ok, why not). Looser than the
        search: AMCL sure is evidence of its own; this catches "sure but wrong" (0.70 at a
        right pose in the passage failed the search's 0.7, 2026-12-10)."""
        pose, scan = self.pose(), await self.take_scan()
        if pose is None or scan is None:
            return False, 'no pose or no scan to check it'
        check = await self.in_thread(self.matcher.check, scan[0], scan[1], pose, scan[2],
                                     0.10, math.radians(3))
        if not check.passes(self.reloc_min_on_walls - 0.1, self.reloc_max_through + 0.05):
            return False, (f'the scan does not fit where AMCL says (on walls '
                           f'{check.on_walls:.2f}, through walls {check.through:.0%})')
        return True, ''

    async def relocalize(self, reason, move):
        """Work out where the robot is from the lidar and tell AMCL; (found, message).

        move: allowed to turn in place, to confirm the pose and to look again from
        another heading; without it the pose is only sent (AMCL confirms it when the
        robot next moves) and nothing moves.
        """
        if self.matcher is None:
            return False, 'relocalization is not available (no map loaded)'
        if self.low_battery:
            return False, BATTERY_EMPTY
        if self.lifted:
            return False, CARRIED
        if self.localizing:
            return False, 'already working out where I am'
        self.localizing = True
        self.reloc_stopped = False
        self.reloc_last = time.monotonic()
        self.get_logger().info(f'relocalization ({reason})' + (', may turn' if move else ''))
        self.state_changed()
        found, how = False, ''
        start = self.odom_yaw() if move else None
        try:
            if move and self.certainty()[0] == 'sure':
                found, how = await self._check_when_sure()
            else:
                found, how = await self._relocalize(move)
            if start is not None:
                await self.face_back(start)
            return found, how
        finally:
            self.localizing = False
            self.state_changed()
            state = ('done' if found else 'stopped' if how in (
                'stopped', 'cancelled', 'replaced by a new goal') else 'failed')
            self.reloc_status(state, how[0].upper() + how[1:] if how and how != 'found where I am'
                              else 'I know where I am' if found else state, move=move)

    def odom_pose(self):
        """(x, y, yaw) of the robot in the odometry frame, or None."""
        try:
            t = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame, Time())
        except TransformException:
            return None
        tr = t.transform
        return tr.translation.x, tr.translation.y, yaw_of(tr.rotation)

    def odom_yaw(self):
        """The robot's heading in the odometry frame (steady: the map frame jumps with each
        pose estimate), or None."""
        try:
            t = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame, Time())
        except TransformException:
            return None
        return yaw_of(t.transform.rotation)

    async def face_back(self, start, tolerance=math.radians(8)):
        """Turn back to the heading a relocalization started from (the owner: it ends where
        it was, not turned); not after a stop or a pick-up."""
        now = self.odom_yaw()
        if now is None or self.reloc_stopped or self.lifted or self.low_battery:
            return
        left = angle_diff(start, now)
        if abs(left) > tolerance:
            self.reloc_status('active', 'Turning back to where I was facing', move=True)
            await self.free_turn(left)

    async def _check_when_sure(self):
        """Asked to relocalize while sure (the phone's button): look, but never turn (the
        owner, 2026-12-10). The lidar fitting clearly elsewhere sends that pose."""
        self.reloc_status('active', 'Checking where I am with my lidar', move=False)
        scan = await self.take_scan()
        if scan is None:
            return True, 'I already know where I am'
        result = await self.search_pose(scan)
        here = self.pose()
        if result.status != 'found' or here is None or self.reloc_stopped:
            return True, 'I already know where I am'
        x, y, yaw = result.best.pose
        if math.hypot(here[0] - x, here[1] - y) < 0.4 and abs(angle_diff(here[2], yaw)) < 0.35:
            return True, 'I already know where I am, and my lidar agrees'
        await self.send_pose_estimate(x, y, yaw, self.reloc_pose_std, self.reloc_yaw_std)
        self.emit({'kind': 'relocalized', 'confirmed': False})
        return True, (f'my lidar fits x {x:.1f} y {y:.1f} better: sent that position '
                      '(it settles when I move)')

    async def _relocalize(self, move):
        """The search, pose and confirmation of relocalize; (found, message)."""
        result = None
        rounds = max(1, self.reloc_rounds) if move else 1
        for round_ in range(rounds):
            look = dict(move=move, round=round_ + 1, rounds=rounds)
            if round_ and self.certainty()[0] == 'sure' and (await self.amcl_fits())[0]:
                # AMCL got sure from the turns themselves: done (it kept turning for two
                # more looks, 2026-12-10)
                self.get_logger().info('relocalization: AMCL is sure now, and the scan fits')
                self.emit({'kind': 'relocalized', 'confirmed': True})
                return True, 'found where I am'
            self.reloc_status('active', 'Looking at the map with my lidar', **look)
            scan = await self.take_scan()
            if scan is None:
                return False, 'no lidar scan'
            result = await self.search_pose(scan)
            if self.reloc_stopped:
                self.get_logger().info('relocalization: stopped')
                return False, 'stopped'
            if result.status == 'found':
                x, y, yaw = result.best.pose
                self.reloc_found = (x, y, yaw)
                here = self.pose()
                agrees = (here is not None and self.certainty()[1] < 1.0
                          and math.hypot(here[0] - x, here[1] - y) < 0.4
                          and abs(angle_diff(here[2], yaw)) < 0.35)
                # Clear enough for AMCL as sure: when a person asked, or at rest unless it was
                # carried (it may stand on a desk then; only a person may say it is safe)
                strong = ((move or not self.carried)
                          and is_strong(result.best, result.candidates))
                if agrees and move:
                    # AMCL already has it: a new pose would only reset it to 0.3 m
                    self.reloc_status('active', f'Found: x {x:.1f} y {y:.1f}, as the map thinks',
                                      **look)
                else:
                    self.reloc_status('active', f'Found: x {x:.1f} y {y:.1f}, telling the map',
                                      **look)
                    std = self.reloc_strong_std if strong else self.reloc_pose_std
                    await self.send_pose_estimate(x, y, yaw, std,
                                                  std if strong else self.reloc_yaw_std)
                if not move:
                    self.reloc_rest_pose = True
                    self.reloc_rest_pose_at = time.monotonic()
                    self.emit({'kind': 'relocalized', 'confirmed': strong})
                    return True, ('found where I am (a clear fit)' if strong else
                                  'sent my position to the map; it settles when I move')
                if strong and not agrees:
                    # A clear fit: AMCL takes it as sure, no turn (the owner: it found the
                    # spot before turning, then turned anyway)
                    await self.sleep(1.5)
                    if self.certainty()[0] == 'sure':
                        self.get_logger().info('relocalization: a clear fit, no turn needed')
                        self.emit({'kind': 'relocalized', 'confirmed': True})
                        return True, 'found where I am'
                    self.get_logger().info('relocalization: clear fit, AMCL not sure yet: '
                                           'confirming with a turn')
                ok, why = await self.confirm_pose()
                if ok:
                    self.emit({'kind': 'relocalized', 'confirmed': True})
                    return True, 'found where I am'
                self.get_logger().info(f'relocalization: not confirmed: {why}')
                if why in ('blocked', 'stopped', 'cancelled', 'replaced by a new goal'):
                    # Something too close to turn (a 45 deg look again would be refused
                    # too): the pose stays sent, unconfirmed, so trips stay refused
                    return False, ('blocked: found where I probably am, but something is '
                                   'too close for me to turn and check' if why == 'blocked'
                                   else why)
            if round_ + 1 < rounds:
                if self.reloc_stopped:
                    return False, 'stopped'
                self.reloc_status('active', (
                    'Two places fit' if result.status == 'ambiguous' else
                    'Not confirmed' if result.status == 'found' else 'Nothing fits')
                    + ': turning 45° to look again', **look)
                ok, message = await self.free_turn(self.reloc_retry_turn)
                if not ok:
                    return False, f'could not turn to look again: {message}'
        if result is not None and self.mode == 'remote':
            # For the agent's photo fallback (docs/brain.md); v1 agents ignore it
            self.emit({'kind': 'relocalize_help', 'status': result.status,
                       'candidates': [{'x': round(c.pose[0], 2), 'y': round(c.pose[1], 2),
                                       'yaw': round(c.pose[2], 3),
                                       'on_walls': round(c.on_walls, 2),
                                       'through_walls': round(c.through, 2)}
                                      for c in (result.candidates or [])[:5]]})
        if (move and result is not None and result.status != 'found'
                and self.certainty()[1] >= 1.0
                and self.global_localization_client.service_is_ready()):
            # Nothing fit and AMCL has nothing either; a found pose AMCL could not yet
            # confirm stays (global localization threw a right one away, 2026-12-10)
            self.global_localization_client.call_async(EmptySrv.Request())
        if result is not None and result.status == 'found':
            return False, 'found where I probably am, but could not confirm it'
        return False, ('the lidar fits more than one place' if result is not None
                       and result.status == 'ambiguous' else 'the lidar fits no place')

    async def relocalize_fresh(self):
        """The phone's Relocalize button: forget the position first (the owner), then work
        it out again from the lidar, turning as needed."""
        self.reloc_views, self.reloc_pool = [], []
        self.set_amcl_stale(True)       # lost (trips refused) until AMCL has a new pose
        if self.global_localization_client.service_is_ready():
            self.global_localization_client.call_async(EmptySrv.Request())
        self.state_changed()
        self.get_logger().info('relocalize button: position forgotten')
        await self.relocalize('the Relocalize button (position forgotten first)', move=True)

    async def look_around(self):
        """"Look around" / "find yourself": relocalize, turning as needed, and say how it went."""
        if self.certainty()[0] == 'sure':
            self.say('I already know where I am.')
            return
        self.say('Let me look around.')
        found, how = await self.relocalize('asked to look around', move=True)
        if how in ('stopped', 'cancelled', 'replaced by a new goal'):
            self.get_logger().info(f'look around: {how}')    # "stop" already answered
        elif found:
            self.say('Got it, I know where I am now.')
            self.emit({'kind': 'localized'})
        elif how.startswith('blocked'):
            self.get_logger().info(f'look around: {how}')
            self.say('I think I know where I am, but something is too close for me to turn '
                     'and check. Can you move me a little?')
            self.emit({'kind': 'lost'})
        else:
            self.get_logger().info(f'look around: {how}')
            self.say("I'm not sure where I am. Can you help me?")
            self.emit({'kind': 'lost'})

    def local_command(self, text, command):
        """Do a recognised voice command; tell the agent it was done."""
        self.get_logger().info(f'voice command: {text}')
        self.last_command = text
        if command['action'] == 'stop':
            self.stop_everything(hush=True)
            done = 'stopped everything'
            if not self.quiet:
                self.executor.create_task(self.say_after, 0.7, 'Okay.')   # after the cut speech
        elif command['action'] == 'localize':
            self.executor.create_task(self.look_around)
            done = 'started working out where I am from my lidar (turning a little)'
        elif command['action'] == 'stop_watching':
            self.release_attention()
            self.stop_tracking()
            self.set_greet(False)
            done = 'stopped following with my head and switched greeting people off'
            self.say("Okay, I'll stop watching.")
        elif command['action'] == 'greet_on':
            self.set_greet(True)
            done = 'switched greeting people on'
            self.say("Okay, I'll look out for people.")
        elif command['action'] == 'sleep':
            self.stop()
            if self.request_sleep():
                done = 'went to sleep'
                self.say('Good night.')
            else:
                done = 'did not sleep: the power manager is not running'
                self.say("I can't sleep right now.")
        elif command['action'] == 'quiet':
            self.set_quiet(True)
            done = 'switched quiet mode on: I only speak when someone talks to me'
            self.say("Okay, I'll be quiet.")
        elif command['action'] == 'talk':
            self.set_quiet(False)
            done = 'switched quiet mode off'
            self.say('Okay, I can talk again.')
        elif command['action'] == 'forget_me':
            self.executor.create_task(self.forget_me_by_voice)
            done = 'deleting the face of the one in front of me'
        elif command['action'] == 'persona':
            ok, done = self.set_persona(command['persona'])
            if command['persona'] == 'creature':
                self.say("Okay. I'm a creature now." if ok else "I can't do that.")
            else:
                self.say("Okay. I'm your assistant again." if ok else "I can't do that.")
        elif command['action'] == 'watch_me':
            self.release_attention()        # asked for: not ended by the greeting's timer
            self.executor.create_task(self.track, 'face')
            done = 'started following the face in front of me with my head'
            self.say("Okay, I'm watching you.")
        else:
            try:
                place = self.find_place(command['place'])
            except ValueError:
                done = f"did not go: I don't know a place called {command['place']}"
                self.say(f"I don't know where {command['place']} is yet.")
            else:
                why = self.not_sure_why()
                if why is not None and not self.can_relocalize():
                    done = f'did not go to {place.name}: {why}'
                    self.say("I'm not sure where I am yet, so I won't drive there.")
                elif why is not None:   # asking for the trip is asking to look around
                    self.executor.create_task(self.go_to, place)
                    done = (f'started: looking around first to find where I am, then going '
                            f'to {place.name}')
                    self.say('Let me find where I am first.')
                else:
                    self.executor.create_task(self.go_to, place)
                    done = f'started going to {place.name}'
                    self.say('Going home.' if place.name == 'home' else
                             f'Going to the {place.name}.')
        if self.link is not None:
            self.link.send({'type': 'utterance', 'handled': True, 'text': text,
                            'action': done})

    # ROS actions and services

    @staticmethod
    def finish(goal_handle, result, success, message):
        result.success = success
        result.message = message
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    async def execute_go_to_place(self, goal_handle):
        result = GoToPlace.Result()
        try:
            place = self.find_place(goal_handle.request.place)
        except ValueError as e:
            return self.finish(goal_handle, result, False, str(e))

        def feedback(msg):
            t = msg.feedback.estimated_time_remaining
            goal_handle.publish_feedback(GoToPlace.Feedback(
                distance_remaining=msg.feedback.distance_remaining,
                seconds_remaining=t.sec + t.nanosec * 1e-9))

        ok, message = await self.go_to(place, goal_handle, feedback)
        return self.finish(goal_handle, result, ok, message)

    async def execute_turn(self, goal_handle):
        def feedback(msg):
            goal_handle.publish_feedback(
                Turn.Feedback(turned=msg.feedback.angular_distance_traveled))

        ok, message = await self.turn(goal_handle.request.angle, goal_handle, feedback)
        return self.finish(goal_handle, Turn.Result(), ok, message)

    async def execute_drive(self, goal_handle):
        def feedback(msg):
            goal_handle.publish_feedback(Drive.Feedback(driven=msg.feedback.distance_traveled))

        ok, message = await self.drive(goal_handle.request.distance, goal_handle, feedback)
        return self.finish(goal_handle, Drive.Result(), ok, message)

    def on_relocalize(self, request, response):
        if self.map_session is not None:
            response.success, response.message = False, 'not while mapping: SLAM has my pose'
        elif not self.can_relocalize():
            response.success, response.message = False, 'relocalization is not available now'
        else:
            self.executor.create_task(self.relocalize_fresh)
            response.success, response.message = True, 'started'
        return response

    def on_stop(self, request, response):
        self.stop()
        response.success = True
        response.message = 'stopping'
        return response

    def on_where_am_i(self, request, response):
        w = self.where_am_i()
        response.localized = w['localized']
        response.certainty = w['certainty']
        response.description = w['description']
        response.x, response.y, response.yaw = w.get('x', 0.0), w.get('y', 0.0), w.get('yaw', 0.0)
        response.nearest_place = w.get('nearest_place', '')
        response.nearest_distance = float(w.get('nearest_distance', 0.0))
        response.room = w.get('room', '')
        response.facing_place = w.get('facing_place', '')
        return response

    def on_get_state(self, request, response):
        s = self.state()
        response.mode = s['mode']
        response.map = s['map']
        response.localized = s['localized']
        response.certainty = s['certainty']
        response.x, response.y, response.yaw = s.get('x', 0.0), s.get('y', 0.0), s.get('yaw', 0.0)
        response.position_std = float(s['position_std'])
        response.yaw_std = float(s['yaw_std'])
        response.battery_volts = float(s['battery_volts'])
        response.activity = s['activity']
        return response

    def on_save_place(self, request, response):
        try:
            place = self.save_place(request.name, request.description, request.room,
                                    request.from_pick, request.guess)
        except (ValueError, OSError) as e:
            response.message = str(e)
            return response
        response.success = True
        response.message = f'saved {place.name}'
        response.place = to_msg(place)
        return response

    def on_edit_place(self, request, response):
        try:
            place = self.edit_place(request.name, request.new_name, request.description,
                                    request.room, request.confirm)
        except (ValueError, OSError) as e:
            response.message = str(e)
            return response
        response.success = True
        response.message = f'updated {place.name}'
        response.place = to_msg(place)
        return response

    def on_delete_place(self, request, response):
        try:
            place = self.delete_place(request.name)
        except (ValueError, OSError) as e:
            response.message = str(e)
            return response
        response.success = True
        response.message = f'deleted {place.name}'
        return response

    def on_list_places(self, request, response):
        response.map = self.map_name
        with self.places_lock:
            response.places = [to_msg(p) for p in self.places.sorted_places()]
        return response

    def publish_markers(self):
        """Publish an arrow and a label per place: green confirmed, orange guesses."""
        msg = MarkerArray()
        msg.markers.append(Marker(action=Marker.DELETEALL))
        with self.places_lock:
            places = self.places.sorted_places()
        for i, place in enumerate(places):
            color = (0.2, 0.8, 0.3) if place.confirmed else (1.0, 0.6, 0.1)
            for kind in (Marker.ARROW, Marker.TEXT_VIEW_FACING):
                m = Marker(ns='places', id=2 * i + (kind == Marker.TEXT_VIEW_FACING),
                           type=kind, action=Marker.ADD)
                m.header.frame_id = self.map_frame
                m.pose.position.x = place.x
                m.pose.position.y = place.y
                m.pose.orientation.z = math.sin(place.yaw / 2.0)
                m.pose.orientation.w = math.cos(place.yaw / 2.0)
                m.color.r, m.color.g, m.color.b = color
                m.color.a = 1.0
                if kind == Marker.ARROW:
                    m.scale.x, m.scale.y, m.scale.z = 0.3, 0.05, 0.05
                else:
                    m.pose.position.z = 0.25
                    m.scale.z = 0.15
                    m.text = place.name if place.confirmed else f'{place.name}?'
                msg.markers.append(m)
        self.markers_pub.publish(msg)


class LinkHandler:
    """The skills as the Mac agent calls them (rainbow_agent/skills.py, one to one).

    Calls arrive on the link's asyncio loop; each skill runs on the ROS executor
    (where the Nav2 clients and the TF buffer live) and the result comes back.
    Units are the agent's: degrees and metres.
    """

    def __init__(self, node):
        self.node = node

    def on_connected(self, connected):
        node = self.node
        node.mode = 'remote' if connected else 'local'
        node.get_logger().info(f'mode: {node.mode}')
        if not connected:
            node.on_agent_status({'phase': 'offline', 'skill': ''})
        else:
            node.publish_status()
            node.faces_again()      # who is in view now gets greeted or asked

    def on_agent_status(self, status):
        self.node.on_agent_status(status)

    def on_agent_log(self, level, text):
        self.node.on_agent_log(level, text)

    def on_heard(self):
        self.node.on_heard()

    def state(self):
        s = self.node.state()
        s.pop('ok', None)
        return s

    def say(self, text, answer=False, listen=None):
        if time.monotonic() < self.node.hush_until:
            # Someone said "stop": a reply the agent was still working on stays unsaid
            self.node.get_logger().info(f'stopped, not saying: {text}')
            return
        self.node.executor.create_task(self.node.say, text, answer, listen)

    async def call(self, skill, args):
        handler = getattr(self, f'skill_{skill}', None)
        if handler is None:
            return {'ok': False, 'message': f'unknown skill {skill}'}
        self.node.interaction('agent')
        return await self._in_ros(skill, handler, **args)

    def _in_ros(self, skill, fn, **kwargs):
        """Run fn (sync or async) on the ROS executor; an asyncio future for its result."""
        loop = asyncio.get_running_loop()
        future = loop.create_future()

        async def run():
            try:
                result = fn(**kwargs)
                if asyncio.iscoroutine(result):
                    result = await result
                outcome = (result, None)
            except TypeError:
                outcome = ({'ok': False, 'message': f'wrong arguments for {skill}'}, None)
            except (ValueError, OSError) as e:
                outcome = ({'ok': False, 'message': str(e)}, None)
            except Exception as e:  # report, do not lose the call
                outcome = (None, e)
            loop.call_soon_threadsafe(self._settle, future, outcome)

        self.node.executor.create_task(run)
        return future

    @staticmethod
    def _settle(future, outcome):
        if future.done():
            return
        result, error = outcome
        if error is not None:
            future.set_exception(error)
        else:
            future.set_result(result)

    # Skills (on the ROS executor)

    def skill_go_to_place(self, place):
        node = self.node
        if node.low_battery:
            return {'ok': False, 'message': BATTERY_EMPTY}
        target = node.find_place(place)
        why = node.not_sure_why()
        if why is not None and not node.can_relocalize():
            # refused at once (go_to refuses too): never "started"
            node.get_logger().warning(f'agent asked for {target.name}, refused: {why}')
            return {'ok': False, 'message': f'not started, and not possible now: {why}'}
        node.executor.create_task(node.go_to, target)
        if why is not None:     # asking for the trip is asking to look around (go_to)
            return {'ok': True, 'message': (
                f'started: I am not sure where I am, so I first turn in place to find '
                f'myself, then go to {target.name}; a robot event says if I arrive, or if I '
                'could not find myself')}
        return {'ok': True, 'message': f'started going to {target.name}'}

    async def skill_turn(self, degrees):
        ok, message = await self.node.turn(math.radians(float(degrees)))
        out = {'ok': ok, 'message': f'turned {float(degrees):.0f} degrees' if ok else message}
        if ok:
            out['now'] = self.node.where_am_i()['description']
        return out

    async def skill_drive_forward(self, meters):
        ok, message = await self.node.drive(float(meters))
        out = {'ok': ok, 'message': f'drove {float(meters):.2f} m' if ok else message}
        if ok:
            out['now'] = self.node.where_am_i()['description']
        return out

    def skill_stop(self):
        self.node.stop_everything(hush=False)
        return {'ok': True, 'message': 'stopped everything (moving, my head, talking, '
                'music); the conversation is over after your reply'}

    def skill_play_music(self, url, title='', headers=None):
        """A song the agent found: the speech node plays it until stop or the wake word."""
        if not str(url).startswith(('https://', 'http://')):
            return {'ok': False, 'message': 'not a song address'}
        self.node.play_pub.publish(String(data=json.dumps(
            {'url': str(url), 'title': str(title),
             'headers': headers if isinstance(headers, dict) else {}})))
        return {'ok': True, 'message': f'playing {title or "the song"}'}

    async def skill_where_am_i(self):
        return await self.node.where_am_i_looking()

    async def skill_relocalize(self):
        """Turn in place to find where it is: only offered after where_am_i asked whether
        it may turn and the person said yes (agent side)."""
        node = self.node
        node.say('Okay, let me look around.')
        found, how = await node.relocalize('asked by the agent: a person said it may turn',
                                           move=True)
        out = {'ok': found, 'message': how}
        if found:
            out['now'] = node.where_am_i()['description']
        return out

    def skill_get_state(self):
        return self.node.state()

    def skill_list_places(self):
        node = self.node
        with node.places_lock:
            places = [to_dict(p) for p in node.places.sorted_places()]
        return {'ok': True, 'places': places}

    def skill_save_place(self, name, description='', room='', guess=False):
        place = self.node.save_place(name, description, room, guess=bool(guess))
        return {'ok': True, 'message': f'saved {place.name}'}

    def skill_edit_place(self, name, new_name='', description='', room='', confirm=False):
        place = self.node.edit_place(name, new_name, description, room, bool(confirm))
        return {'ok': True, 'message': f'updated {place.name}'}

    def skill_delete_place(self, name):
        place = self.node.delete_place(name)
        return {'ok': True, 'message': f'deleted {place.name}'}

    async def skill_look(self, pan_degrees=0.0, tilt_degrees=0.0):
        # The agent's tilt is positive up; the head's (URDF) positive down
        self.node.call_search = None
        ok, message, pan, tilt = await self.node.look(float(pan_degrees), -float(tilt_degrees))
        out = {'ok': ok, 'message': message}
        if pan is not None:
            out['pan_degrees'], out['tilt_degrees'] = round(pan), round(-tilt)
            if ok:
                out['message'] = f'looking {round(pan)} deg left, {round(-tilt)} deg up'
                # Without this the model made up what was there
                out['seen'] = 'nothing yet: call capture_photo to see what is there'
        return out

    async def skill_track(self, what):
        self.node.release_attention()      # asked for: not ended by the greeting's timer
        self.node.call_search = None
        self.node.track_asked = time.monotonic()    # kept when the conversation ends
        ok, message = await self.node.track(str(what).strip())
        out = {'ok': ok, 'message': message}
        if ok:
            # As for look: without this the model made up where the thing was
            out['seen'] = ('not known: you do not know if it is in view now; you are '
                           'told if it is lost; call capture_photo to see')
        return out

    def skill_stop_tracking(self):
        # "stop following": nobody followed or looked at again until asked (the owner)
        self.node.set_greet(False)
        return {'ok': True, 'message': 'stopped following; my head is back in the middle and '
                'I will not follow or look at anyone until you say so'}

    async def skill_capture_photo(self):
        jpeg = await self.node.capture_photo()
        if jpeg is None:
            return {'ok': False, 'message': 'my camera is not sending pictures right now'}
        return {'ok': True, 'image': base64.b64encode(jpeg).decode('ascii'),
                'where': self.node.where_am_i()['description']}

    async def skill_remember_face(self, name, same_person=False):
        if not self.node.voice_enrolment:
            return {'ok': False, 'message': (
                'faces are saved only on purpose, from the phone page (Remember me): '
                'tell them so; do not ask again')}
        ok, message, next_step = await self.node.remember_face(
            str(name).strip(), same_person in (True, 'true', 'True', 1))
        out = {'ok': ok, 'message': message}
        if next_step:
            out['next'] = next_step
        return out

    def skill_sleep(self):
        node = self.node
        node.stop()
        if not node.request_sleep():
            return {'ok': False, 'message': 'cannot sleep: the power manager is not running'}
        return {'ok': True, 'message': 'going to sleep: navigation and the camera are off '
                'until someone talks to me, calls a skill or uses the phone page'}

    def skill_set_quiet(self, enabled):
        self.node.set_quiet(enabled in (True, 'true', 'True', 1))
        return {'ok': True, 'message': 'quiet: I will only speak when someone talks to me'
                if self.node.quiet else 'I can talk on my own again'}

    def skill_greet_people(self, enabled):
        self.node.set_greet(enabled in (True, 'true', 'True', 1))
        return {'ok': True, 'message': 'I will greet people I see' if self.node.greet
                else 'I will not turn to people or greet them until you say so'}

    async def skill_switch_face(self):
        ok, message = await self.node.switch_face()
        return {'ok': ok, 'message': message}

    async def skill_forget_face(self, name):
        ok, message, name = await self.node.forget_face(str(name).strip())
        return {'ok': ok, 'message': message, 'name': name}

    def skill_set_pose_estimate(self, place='', x=None, y=None, yaw=None):
        """At a named place, or at (x, y, yaw) in the map (m, rad): for the photo fallback."""
        node = self.node
        if place:
            target = node.find_place(place)
            node.set_pose_estimate(target)
            return {'ok': True, 'message': f'told the map I am at {target.name}'}
        if x is None or y is None or yaw is None:
            return {'ok': False, 'message': 'give a place, or x, y and yaw'}
        node.executor.create_task(node.send_pose_estimate, float(x), float(y), float(yaw),
                                  node.reloc_pose_std, node.reloc_yaw_std)
        return {'ok': True, 'message': f'told the map I am at x {float(x):.2f} y {float(y):.2f}'}

    async def skill_check_pose(self, x, y, yaw):
        """How well the lidar fits a pose (m, rad): for the photo fallback (docs/brain.md)."""
        node = self.node
        if node.matcher is None:
            return {'ok': False, 'message': 'relocalization is not available (no map loaded)'}
        node.localizing = True      # keeps the lidar on for the scan
        try:
            scan = await node.take_scan()
        finally:
            node.localizing = False
        if scan is None:
            return {'ok': False, 'message': 'no lidar scan'}
        c = await node.in_thread(node.matcher.check, scan[0], scan[1],
                                 (float(x), float(y), float(yaw)), scan[2])
        return {'ok': True, 'on_walls': round(c.on_walls, 3), 'through_walls': round(c.through, 3),
                'passes': c.passes(node.reloc_min_on_walls, node.reloc_max_through)}


def spin_inputs(node):
    """Spin the brain's frequent inputs (BrainNode.inputs) on their own thread."""
    # Events executor: /tf at ~50 Hz cost ~7% of a core in the single-threaded one
    # (the ToF node: ~9% -> ~3.5% for /tf and the IMU)
    executor = EventsExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except ExternalShutdownException:
        pass


def main(args=None):
    rclpy.init(args=args)
    node = BrainNode()
    threading.Thread(target=spin_inputs, args=(node.inputs,), daemon=True).start()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.inputs.destroy_node()
        node.camera_tap.destroy()
        node.destroy_node()
        rclpy.try_shutdown()
