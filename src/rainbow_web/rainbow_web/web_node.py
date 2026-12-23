"""Rainbow's phone remote: a web page served from the robot, http://rainbow.local/.

One process serves the page (static files from this package's share/static) and a
WebSocket (/ws) over which the page drives the robot, moves the head, and gets
the camera, the map and the robot's state. Everything the Foxglove layout does,
in a layout for a phone held sideways.

Nothing is subscribed while no page is open: the node subscribes to a topic only
while some page needs it (the camera only while it is on screen, the map, scan,
plan and TF only while the map is, costmaps only when switched on).

Page -> robot (JSON):
  {"t": "want", "camera": bool, "map": bool, "global_costmap": bool,
   "local_costmap": bool, "local_voxels": bool, "system": bool,
   "quality": "h264" | "h264_high" | "low" | "high", "boxes": bool}
      local_voxels: the local costmap's voxels (/local_costmap/voxel_grid, the
      ToF's obstacles), as columns seen from above with their top height, 2 Hz
While the map is wanted, the page also gets the state of Nav2's current goal
(navigate_to_pose, from any sender: the map, a place trip, the brain), "goal":
  {"t": "goal", "state": "active", "remaining": m, "eta": s, "recoveries": n}
  {"t": "goal", "state": "succeeded" | "aborted" | "canceled"}   at the end
  {"t": "goal", "state": "idle"}   no longer followed (no page shows the map)
A trip trying again or given up (the brain's /brain/trip, every page), "trip":
  {"t": "trip", "state": "retrying" | "failed", "label", "text", "map_goal"}
Relocalization (the brain's /relocalize/status, every page), "relocalize":
  {"t": "relocalize", "state": "active", "text", "move", "round", "rounds"}  each step
  {"t": "relocalize", "state": "done" | "failed" | "stopped", "text"}   at the end
  {"t": "speeds", "max_linear", "min_linear", "nav", "nav_min", "nav_max"}  m/s: the
      teleop slider's range and Nav2's top speed (call nav_speed {value} sets it;
      kept in <data_dir>/web_settings.json and set again after a Nav2 restart)
  {"t": "speed", "v": m/s (negative: reversing), "w": rad/s}   the speedometer, from
      the EKF's /odom, 5 times a second to visible pages (want speed)
  call talk {audio: base64 16 kHz mono 16-bit PCM, up to 15 s}   "talk through the
      robot": on /web/talk to the brain, whose agent (Whisper) writes it out and the
      robot says it; refused without the agent (status mode not remote)
  {"t": "map_view", "rot": rad, "span": m, "follow": bool, "x", "y"}   the page's map
      view, shared by every device: rotation, zoom (metres across the screen's shorter
      side), following the robot, else the centre (call map_view saves it in
      web_settings.json)
      quality: where the browser can play H.264 (WebCodecs on HTTPS or localhost,
      else Media Source Extensions), the page's "Fast" is h264 (640 px, ~1.6
      Mbit/s) and "Sharp" h264_high (1280x720, ~4 Mbit/s): the Hailo container's own
      H.264 (video_topics, encoded in its GStreamer pipeline only while subscribed,
      unknown faces blurred), forwarded as it is. Where the Hailo publishes no video
      (an older Hailo image), the Hailo's JPEG re-encoded by an ffmpeg process here
      instead (~21% / ~29% of a core), each only while some page shows the camera in
      its quality. Without H.264, low: JPEG at low_width px (~3 Mbit/s); high: the
      Hailo's JPEG as it is (1280x720, ~23 Mbit/s); both with the boxes drawn in.
      boxes: the detections' boxes drawn into the Hailo's video (its live parameter
      video_boxes, on while any page watching its H.264 wants them; set again every
      10 s, a restarted Hailo starts without)
      system: the System tab is open (Pi health, programs, BNO055, Wi-Fi every 2 s)
      audio: the page's Listen button is on: the robot's microphone, read from the
      voice node's audio tap (a Unix socket, audio_tap) only while some page
      listens, sent as G.711 mu-law (16 kHz mono, 128 kbit/s; no encoder process)
  {"t": "drive", "x": -1..1 (forward), "z": -1..1 (turn left), "top": m/s}
      top: the page's top speed (its slider, up to max_linear); or "speed": 0..1
      sent at ~20 Hz while the stick is held. Published on cmd_vel_stamped (the
      velocity watchdog's input, like Foxglove's Teleop panel; past Nav2's
      collision monitor). The watchdog stops the robot 0.2 s after the last one,
      so a dropped connection stops it.
  {"t": "kinematics", "mecanum": bool}   the page's strafe toggle: while any page
      has it on, /esp/kinematics_request 1 (mecanum) is renewed every second
      (esp_config switches the ESP and falls back to skid-steer 5 s after the
      last one, so a closed page leaves the robot skid-steer); 0 when the last
      page turns it off or closes
  {"t": "head", "x": -1..1 (right), "y": -1..1 (up)}   on /head/jog
  {"t": "call", "id": n, "op": "...", "args": {...}}    answered with a "result"
  call map {command, name, new_name}   the mapper's /maps/command (mapping on demand,
      the saved maps, auto map: the Map tab); its state comes as {"t": "maps", ...}
      (/maps/state, every page). GET /mapthumb/<name>.png: a saved map's picture
Sleep (power_manager, rainbow_drivers): every command (drive, head, call, the
camera switched on) and, while a page shows the camera, its pings (every 2 s)
go to /power/interaction (at most once every 5 s per source): they keep the
robot awake and wake it from sleep (Nav2 paused, the Hailo and its camera off).
Robot -> page: JSON messages (status, map, pose, scan, plan, places, log, result)
and binary messages: camera frames, JPEG (starts FF D8) or one H.264 access unit
(Annex B, starts with an access unit delimiter 00 00 00 01 09; baseline, a
keyframe every second), or audio: "AU" then 80 ms of mu-law samples (16 kHz mono).
While some page listens: {"t": "audio", "ok": bool} when the microphone's stream
starts or cannot be had (the voice program stopped).

Parameters: port (80), camera_topic, video_topics (the Hailo's H.264 for h264 and
h264_high), hailo_node (its parameters: video_boxes), max_linear (m/s),
reverse_ratio (reverse speed / forward, 1/3),
max_lateral (m/s, sideways on mecanum wheels), max_angular (rad/s),
max_head_rate (rad/s), low_width (px, the "low" camera quality's width),
h264_width (px), audio_tap (the voice node's socket), camera_enabled (live: false
sends no camera frames).
"""

import array
import asyncio
import base64
from collections import deque
from functools import partial
import http
import json
import math
import mimetypes
import os
import re
import signal
import socket
import ssl
import subprocess
import threading
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import numpy as np
from rainbow_interfaces.action import GoToPlace
from rainbow_interfaces.msg import BrainStatus, TrackerStatus, Utterance
from rainbow_interfaces.srv import (DeletePlace, FaceName, ListPlaces, MapCommand, SavePlace, Say,
                                    SetExpression, SetHeadPose, SetPersona, Track)
from rainbow_web import grids, system, tls, wifi
from rcl_interfaces.msg import Log, Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, qos_profile_sensor_data, QoSProfile,
                       ReliabilityPolicy)
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, LaserScan, PointCloud2, Temperature
from std_msgs.msg import Bool, String, UInt8
from std_srvs.srv import SetBool, Trigger
import tf2_ros
from visualization_msgs.msg import MarkerArray
import websockets
# websockets 14+ (Ubuntu 26.04 has 15) changed serve(); the legacy server is the
# 10.4 behaviour these handlers were written for (process_request(path, headers))
from websockets.legacy.server import serve as ws_serve

try:
    import cv2
except ImportError:  # only the "low" camera quality needs it
    cv2 = None

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
RELIABLE_1 = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
# Nav2's big display topics (costmaps, voxels): a reliable reader that falls
# behind makes Nav2's writer resend; on 2026-11-28 Nav2's DDS sender then sat at
# 100% of a core and Nav2 dropped out of discovery. Losing a frame is harmless.
BEST_EFFORT_1 = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
LOG_KEEP = 60
TALK_MAX_BYTES = 16000 * 2 * 15    # 15 s of 16 kHz 16-bit audio
GOAL_STATES = {GoalStatus.STATUS_ACCEPTED: 'active', GoalStatus.STATUS_EXECUTING: 'active',
               GoalStatus.STATUS_CANCELING: 'active', GoalStatus.STATUS_SUCCEEDED: 'succeeded',
               GoalStatus.STATUS_CANCELED: 'canceled', GoalStatus.STATUS_ABORTED: 'aborted'}
AUDIO_TAG = b'AU'      # binary messages starting with it are audio (JPEG: FF D8, H.264: 00)
# H.264 qualities: (width px, 0 for the h264_width parameter, -1 for the camera's
# own; crf; max bitrate)
H264_QUALITIES = {'h264': (0, 23, '1500k'), 'h264_high': (-1, 23, '4M')}
VIDEO_QUEUE = 15        # access units (1 s) a page may fall behind before skipping
LOG_NAMES = {10: 'debug', 20: 'info', 30: 'warn', 40: 'error', 50: 'fatal'}
MAP_NAME = re.compile(r'^[a-z0-9][a-z0-9_-]{0,39}$')   # rainbow_brain.maps
THUMB_PX = 360          # a saved map's picture on the Map tab, longest side


class Client:
    """One open page."""

    def __init__(self, ws):
        self.ws = ws
        self.want = {'camera': False, 'map': False, 'global_costmap': False,
                     'local_costmap': False, 'local_voxels': False, 'system': False,
                     'speed': False,
                     'audio': False, 'boxes': False}
        self.quality = 'low'
        self.camera_busy = False
        self.audio_busy = False
        self.need_key = True        # h264: wait for a keyframe before sending
        self.video = deque()        # h264: access units waiting to be sent
        self.video_task = None
        self.driving = False
        self.mecanum = False   # the page's strafe toggle
        self.last_drive = 0.0


class WebNode(Node):

    def __init__(self):
        super().__init__('web')
        param = self.declare_parameter
        self.port = param('port', 80).value
        # HTTPS with the robot's own certificate authority (rainbow_web.tls): the page
        # on https_port, plain http on port only for /ca (install the authority, once
        # per phone) and a redirect; empty tls_dir: plain http only, as before
        self.https_port = param('https_port', 443).value
        self.tls_dir = param('tls_dir', '/data/rainbow/tls').value
        self.tls_hosts = list(param('tls_hosts', ['rainbow.local', 'localhost']).value)
        self.camera_topic = param(
            'camera_topic', '/hailo_face_recognition/image_bbx/compressed').value
        topics = list(param('video_topics', ['/hailo_face_recognition/video_640',
                                             '/hailo_face_recognition/video_1280']).value)
        self.video_topics = dict(zip(H264_QUALITIES, topics))
        self.hailo_node = param('hailo_node', '/hailo_face_recognition').value
        self.hailo_served = frozenset()   # H.264 qualities the Hailo encodes (ROS thread)
        self.max_linear = param('max_linear', 0.45).value
        self.reverse_ratio = param('reverse_ratio', 1.0 / 3.0).value
        self.max_lateral = param('max_lateral', 0.15).value
        self.max_angular = param('max_angular', 1.8).value
        self.max_head_rate = param('max_head_rate', 1.2).value
        # Speed sliders (m/s): teleop from min_linear up to max_linear; Nav2's top speed
        # (the controller's FollowPath.v_linear_max and the velocity smoother's
        # max_velocity) from nav_speed_min to nav_speed_max, kept in data_dir
        self.min_linear = param('min_linear', 0.10).value
        self.nav_speed_min = param('nav_speed_min', 0.10).value
        self.nav_speed_max = param('nav_speed_max', 0.60).value
        self.data_dir = param('data_dir', '/data/rainbow').value
        self.low_width = param('low_width', 640).value
        self.h264_width = param('h264_width', 640).value
        self.audio_tap = param('audio_tap', '/tmp/rainbow_audio.sock').value
        # Live switch: ros2 param set /web camera_enabled false stops the camera stream
        param('camera_enabled', True)
        self.static_dir = os.path.join(get_package_share_directory('rainbow_web'), 'static')

        self.loop = None          # the asyncio loop, set by Server
        self.server = None
        self.lock = threading.Lock()
        self.wanted = set()       # topic groups some page needs (written by the loop)
        self.subs = {}            # group -> [subscriptions]
        self.tf_buffer = None
        self.tf_listener = None
        self.scan = None
        self.scan_sent = 0.0
        self.plan_sent = 0.0
        self.costmap_sent = {}
        self.voxels_sent = 0.0
        self.goal_id = None       # Nav2's current goal (bytes), while it runs
        self.goal_sent = 0.0
        self.speed_sent = 0.0
        self.map_frame = 'map'
        self.base_frame = 'base_footprint'
        self.map_sent = 0.0       # SLAM publishes its growing map every second

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel_stamped', 10)
        self.kinematics_pub = self.create_publisher(UInt8, '/esp/kinematics_request', 10)
        self.want_mecanum = False
        self.create_timer(1.0, self.renew_kinematics)
        self.jog_pub = self.create_publisher(Twist, '/head/jog', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        # Map goals go through the brain (its retries) while it runs, else to Nav2 directly
        self.brain_goal_pub = self.create_publisher(PoseStamped, '/brain/goal', 10)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.pick_pub = self.create_publisher(PoseStamped, '/places/pick', 10)
        self.interaction_pub = self.create_publisher(String, '/power/interaction', 10)
        # "Talk through the robot": the phone's recording to the brain (agent's Whisper)
        self.talk_pub = self.create_publisher(Utterance, '/web/talk', 10)
        # The creature's chirps (the speech node plays them; the page's Sounds buttons)
        self.chirp_pub = self.create_publisher(String, '/speech/chirp', 10)
        self.interaction_sent = {}

        self.srv = {
            'stop': self.create_client(Trigger, '/brain/stop'),
            'sleep': self.create_client(Trigger, '/power/sleep'),
            'quiet': self.create_client(SetBool, '/brain/set_quiet'),
            'persona': self.create_client(SetPersona, '/brain/set_persona'),
            'remember_face': self.create_client(FaceName, '/brain/remember_face'),
            'forget_face': self.create_client(FaceName, '/brain/forget_face'),
            'greet': self.create_client(SetBool, '/brain/set_greet_people'),
            'relocalize': self.create_client(Trigger, '/brain/relocalize'),
            'head_center': self.create_client(Trigger, '/head/center'),
            'head_pose': self.create_client(SetHeadPose, '/head/set_pose'),
            'eyes': self.create_client(SetExpression, '/eyes/set_expression'),
            'say': self.create_client(Say, '/speech/say'),
            'track': self.create_client(Track, '/tracker/start'),
            'track_stop': self.create_client(Trigger, '/tracker/stop'),
            'places': self.create_client(ListPlaces, '/places/list'),
            'place_save': self.create_client(SavePlace, '/places/save'),
            'place_delete': self.create_client(DeletePlace, '/places/delete'),
            'map': self.create_client(MapCommand, '/maps/command'),
            'ctrl_get': self.create_client(GetParameters, '/controller_server/get_parameters'),
            'ctrl_set': self.create_client(SetParameters, '/controller_server/set_parameters'),
            'smooth_get': self.create_client(GetParameters,
                                             '/velocity_smoother/get_parameters'),
            'smooth_set': self.create_client(SetParameters,
                                             '/velocity_smoother/set_parameters'),
            'ctrl_state': self.create_client(GetState, '/controller_server/get_state'),
            'smooth_state': self.create_client(GetState, '/velocity_smoother/get_state'),
            'hailo_set': self.create_client(SetParameters,
                                            self.hailo_node + '/set_parameters'),
        }
        self.go_client = ActionClient(self, GoToPlace, '/brain/go_to_place')

        self.create_timer(0.25, self.reconcile)
        self.create_timer(0.1, self.send_pose)
        self.cpu_last = None
        self.create_timer(2.0, self.send_cpu)
        self.battery_log = deque(maxlen=60)   # (time, volts) every 30 s: the last 30 min
        self.bno = {}                          # BNO055 temperature and calibration
        self.bno_temp_sub = None               # made for one reading every 5 s (it is 50 Hz)
        self.bno_temp_time = 0.0
        self.bno_temp_asked = 0.0
        self.sampler = system.Sampler()
        threading.Thread(target=self.system_loop, daemon=True).start()

    # ---- from the ROS thread to the pages -------------------------------------

    def push(self, fn, *args):
        if self.server is not None:
            self.loop.call_soon_threadsafe(fn, *args)

    def broadcast(self, message, group=None):
        self.push(self.server.broadcast, message, group)

    # ---- subscriptions, made and dropped as pages need them --------------------

    def set_wanted(self, groups):
        with self.lock:
            self.wanted = set(groups)

    def resolve(self, wanted):
        """Topic groups for the pages' wishes: video:<quality> becomes the Hailo's
        H.264 (hailo:<quality>) while it publishes one, else its JPEG (camera) for
        ffmpeg here."""
        # Known before a page asks: else its first moment went to ffmpeg here
        served = {q for q, topic in self.video_topics.items()
                  if self.count_publishers(topic) > 0}
        groups = set()
        for group in wanted:
            if group.startswith('video:'):
                quality = group[len('video:'):]
                groups.add('hailo:' + quality if quality in served else 'camera')
            else:
                groups.add(group)
        if served != self.hailo_served:
            self.hailo_served = frozenset(served)
            self.push(self.server.video_source_changed)
        return groups

    def reconcile(self):
        with self.lock:
            wanted = self.resolve(self.wanted)
        for group in list(self.subs):
            if group not in wanted:
                for sub in self.subs.pop(group):
                    self.destroy_subscription(sub)
                if group == 'map':
                    self.stop_tf()
                    self.goal_id = None    # no status while unsubscribed: forget it
                    self.broadcast({'t': 'goal', 'state': 'idle'})
        for group in wanted - set(self.subs):
            self.subs[group] = self.make_subs(group)
        self.sample_bno_temp('system' in self.subs)

    def sample_bno_temp(self, wanted):
        now = time.monotonic()
        if self.bno_temp_sub is not None and (
                not wanted or self.bno_temp_time >= self.bno_temp_asked or
                now - self.bno_temp_asked > 2.0):
            self.destroy_subscription(self.bno_temp_sub)
            self.bno_temp_sub = None
        elif (self.bno_temp_sub is None and wanted and
              now - max(self.bno_temp_time, self.bno_temp_asked) >= 5.0):
            self.bno_temp_asked = now
            self.bno_temp_sub = self.create_subscription(
                Temperature, '/bno055/temp', self.on_bno_temp, qos_profile_sensor_data)

    def make_subs(self, group):
        sub = self.create_subscription
        if group == 'base':
            return [
                sub(BrainStatus, '/brain/status', self.on_status, LATCHED),
                sub(Bool, '/head/moving', partial(self.on_flag, 'head_moving'), LATCHED),
                sub(Bool, '/lifted', partial(self.on_flag, 'lifted'), LATCHED),
                sub(TrackerStatus, '/tracker/status', self.on_tracker, LATCHED),
                sub(Temperature, '/rpi5_temperature', self.on_temperature, 10),
                sub(String, '/esp_firmware', self.on_firmware, LATCHED),
                sub(String, '/power/state', partial(self.on_flag, 'power'), LATCHED),
                sub(Bool, '/sensors/active', partial(self.on_flag, 'sensors'), LATCHED),
                sub(MarkerArray, '/places/markers', self.on_markers, LATCHED),
                sub(String, '/relocalize/status', self.on_relocalize, LATCHED),
                sub(String, '/maps/state', self.on_maps, LATCHED),
                sub(String, '/brain/trip', self.on_trip, 10),
                sub(Log, '/agent/log', partial(self.on_log, 'agent'), 50),
                sub(Log, '/rosout', partial(self.on_log, 'ros'), 50),
            ]
        if group == 'speed':
            # the speedometer, while a page is visible: the EKF's speed (wheels + gyro),
            # ~30 Hz, sent at 5 Hz
            return [sub(Odometry, '/odom', self.on_odom, 10)]
        if group == 'camera':
            # reliable: best effort lost ~8% of the 225 KB frames, with gaps up to
            # 0.46 s (reliable: all 15 fps, gaps under 0.11 s; 2026-12-05)
            return [sub(CompressedImage, self.camera_topic, self.on_image,
                        QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
                        raw=True)]
        if group.startswith('hailo:'):
            quality = group[len('hailo:'):]
            # reliable: H.264 frames depend on each other
            return [sub(CompressedImage, self.video_topics[quality],
                        partial(self.on_video, quality),
                        QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE),
                        raw=True)]
        if group == 'map':
            self.start_tf()
            return [
                sub(OccupancyGrid, '/map', self.on_map, LATCHED),
                sub(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data),
                sub(Path, '/plan_viz', self.on_plan, RELIABLE_1),
                sub(GoalStatusArray, '/navigate_to_pose/_action/status',
                    self.on_goal_status, LATCHED),
                sub(NavigateToPose.Impl.FeedbackMessage,
                    '/navigate_to_pose/_action/feedback', self.on_goal_feedback, 10),
            ]
        if group == 'system':
            self.bno = {}
            return [sub(String, '/bno055/calib_status', self.on_bno_calib, 10)]
        if group in ('global_costmap', 'local_costmap'):
            self.costmap_sent[group] = 0.0
            return [sub(OccupancyGrid, f'/{group}/costmap',
                        partial(self.on_costmap, group), BEST_EFFORT_1)]
        if group == 'local_voxels':
            self.voxels_sent = 0.0
            return [sub(PointCloud2, '/local_costmap/voxel_grid', self.on_voxels,
                        BEST_EFFORT_1)]
        return []

    def start_tf(self):
        if self.tf_listener is None:
            self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=5.0))
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self, spin_thread=False)

    def stop_tf(self):
        if self.tf_listener is not None:
            self.tf_listener.unregister()
            self.tf_listener = None
            self.tf_buffer = None
            self.scan = None

    def lookup(self, frame):
        """Return the latest pose of frame in the map, (x, y, yaw), or None."""
        if self.tf_buffer is None or not frame:
            return None
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, frame, Time())
        except tf2_ros.TransformException:
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                grids.yaw_from_quaternion(q.x, q.y, q.z, q.w))

    # ---- topic callbacks ------------------------------------------------------

    def on_status(self, msg):
        a = msg.agent
        now = time.monotonic()
        if msg.battery_volts > 0 and (not self.battery_log or now - self.battery_log[-1][0] >= 30):
            self.battery_log.append((now, round(msg.battery_volts, 2)))
        self.broadcast({
            't': 'status', 'mode': msg.mode, 'map': msg.map, 'activity': msg.activity,
            'localized': msg.localized, 'certainty': msg.certainty,
            'x': msg.x, 'y': msg.y, 'yaw': msg.yaw,
            'position_std': msg.position_std, 'yaw_std': msg.yaw_std,
            'battery': round(msg.battery_volts, 2),
            'battery_age': round(msg.battery_age, 1), 'scan_age': round(msg.scan_age, 1),
            'odom_age': round(msg.odom_age, 1),
            'nav2': msg.nav2_ready, 'speech': msg.speech_ready, 'faces': msg.faces_ready,
            'places': msg.places, 'quiet': msg.quiet, 'persona': msg.persona,
            'people': list(msg.people),
            'last_event': msg.last_event,
            'last_command': msg.last_command, 'uptime': round(msg.uptime),
            'agent': {k: getattr(a, k) for k in a.get_fields_and_field_types()
                      if isinstance(getattr(a, k), (bool, int, float, str))},
        })

    def on_flag(self, name, msg):
        self.broadcast({'t': 'flag', 'name': name, 'value': msg.data})

    def on_tracker(self, msg):
        self.broadcast({'t': 'tracker', 'target': msg.target, 'active': msg.active,
                        'seen': msg.seen, 'lost': msg.lost, 'label': msg.label})

    def on_temperature(self, msg):
        self.broadcast({'t': 'flag', 'name': 'temperature',
                        'value': round(msg.temperature, 1)})

    def send_cpu(self):
        # The whole Pi's CPU load (/proc/stat is the host's in the container), only
        # while a page is open
        if 'base' not in self.subs:
            self.cpu_last = None
            return
        cur = system.cpu_times(system.read('/proc/stat'))[:1]
        last, self.cpu_last = self.cpu_last, cur
        busy = system.cpu_percent(last, cur) if last else [None]
        if busy and busy[0] is not None:
            self.broadcast({'t': 'flag', 'name': 'cpu', 'value': busy[0]})

    def system_loop(self):
        # The System tab's numbers every 2 s while a page shows it; it walks /proc and
        # asks two supervisords, so it runs off the ROS thread
        while rclpy.ok():
            if 'system' in self.subs:
                try:
                    msg = self.sampler.sample(time.monotonic())
                except Exception as e:  # noqa: B902 - a bad read must not end the loop
                    self.get_logger().warning(f'system sample failed: {e}')
                else:
                    now = time.monotonic()
                    msg['bno055'] = dict(self.bno)
                    if now - self.bno_temp_time > 15.0:
                        msg['bno055'].pop('temperature', None)
                    msg['battery_log'] = [[round(t - now), v] for t, v in self.battery_log]
                    self.broadcast(msg, 'system')
            else:
                self.sampler.cpu_before = None
                self.sampler.before_time = None
            time.sleep(2.0)

    def on_bno_temp(self, msg):
        self.bno['temperature'] = round(msg.temperature, 1)
        self.bno_temp_time = time.monotonic()

    def on_bno_calib(self, msg):
        try:
            self.bno['calibration'] = json.loads(msg.data)
        except ValueError:
            pass

    def on_firmware(self, msg):
        self.broadcast({'t': 'flag', 'name': 'firmware', 'value': msg.data})

    def on_markers(self, _msg):
        # The places changed (the brain republishes its markers): send the new list
        self.push(self.server.refresh_places)

    def on_log(self, source, msg):
        if source == 'ros' and msg.level < 30:
            return
        entry = {'t': 'log', 'source': source, 'level': LOG_NAMES.get(msg.level, 'info'),
                 'name': msg.name, 'msg': msg.msg[:500],
                 'time': msg.stamp.sec + msg.stamp.nanosec * 1e-9}
        self.push(self.server.add_log, entry)

    def on_image(self, raw):
        if self.server.camera_ready():
            self.push(self.server.on_frame, grids.jpeg_from_cdr(raw))

    def on_video(self, quality, raw):
        # one access unit (starting with its delimiter), the data of a CompressedImage
        if self.get_parameter('camera_enabled').value:
            self.push(self.server.on_unit, quality, grids.jpeg_from_cdr(raw))

    def on_map(self, msg):
        # at most every 2 s (SLAM: every second, each a new PNG); map_server's one map
        # always comes through
        now = time.monotonic()
        if now - self.map_sent < 2.0:
            return
        self.map_sent = now
        info = msg.info
        o = info.origin
        png = grids.encode_png(grids.map_rgba(msg.data, info.width, info.height))
        self.map_frame = msg.header.frame_id or 'map'
        self.push(self.server.on_map, {
            't': 'map', 'width': info.width, 'height': info.height,
            'resolution': info.resolution,
            'origin': [o.position.x, o.position.y, grids.yaw_from_quaternion(
                o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w)],
            'png': base64.b64encode(png).decode('ascii')})

    def on_costmap(self, group, msg):
        now = time.monotonic()
        if now - self.costmap_sent.get(group, 0.0) < 1.0:
            return
        frame = self.lookup(msg.header.frame_id)
        if frame is None:
            return
        self.costmap_sent[group] = now
        info = msg.info
        o = info.origin
        origin = grids.compose(frame, (o.position.x, o.position.y, grids.yaw_from_quaternion(
            o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w)))
        png = grids.encode_png(grids.costmap_rgba(msg.data, info.width, info.height))
        self.broadcast({'t': 'costmap', 'name': group, 'width': info.width,
                        'height': info.height, 'resolution': info.resolution,
                        'origin': list(origin),
                        'png': base64.b64encode(png).decode('ascii')}, group)

    def on_voxels(self, msg):
        now = time.monotonic()
        if now - self.voxels_sent < 0.5:
            return
        frame = self.lookup(msg.header.frame_id)
        offsets = {f.name: f.offset for f in msg.fields}
        if frame is None or not all(k in offsets for k in 'xyz'):
            return
        self.voxels_sent = now
        cols = grids.voxel_columns(msg.data, msg.point_step,
                                   [offsets[k] for k in 'xyz'], frame)
        self.broadcast({'t': 'voxels', 'cell': 2,
                        'data': base64.b64encode(cols.tobytes()).decode('ascii')},
                       'local_voxels')

    def on_trip(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(data, dict):
            self.broadcast({**data, 't': 'trip'})

    def on_relocalize(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(data, dict):
            self.broadcast({**data, 't': 'relocalize'})

    def on_maps(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(data, dict):
            self.broadcast({**data, 't': 'maps'})

    def on_goal_status(self, msg):
        if not msg.status_list:
            return
        latest = max(msg.status_list,
                     key=lambda g: (g.goal_info.stamp.sec, g.goal_info.stamp.nanosec))
        gid = bytes(latest.goal_info.goal_id.uuid)
        state = GOAL_STATES.get(latest.status)
        if state == 'active':
            if gid != self.goal_id:
                self.goal_id = gid
                self.broadcast({'t': 'goal', 'state': 'active'}, 'map')
        elif state and gid == self.goal_id:   # ends seen by this node, once
            self.goal_id = None
            self.broadcast({'t': 'goal', 'state': state}, 'map')

    def on_goal_feedback(self, msg):
        now = time.monotonic()
        if bytes(msg.goal_id.uuid) != self.goal_id or now - self.goal_sent < 1.0:
            return
        self.goal_sent = now
        fb = msg.feedback
        self.broadcast({'t': 'goal', 'state': 'active',
                        'remaining': round(fb.distance_remaining, 2),
                        'eta': fb.estimated_time_remaining.sec,
                        'recoveries': fb.number_of_recoveries}, 'map')

    def on_scan(self, msg):
        now = time.monotonic()
        if now - self.scan_sent < 0.2:
            return
        laser = self.lookup(msg.header.frame_id)
        if laser is None:
            return
        self.scan_sent = now
        step, ranges = grids.compact_scan(msg.ranges, msg.range_min, msg.range_max)
        self.broadcast({'t': 'scan', 'pose': [round(v, 3) for v in laser],
                        'angle_min': msg.angle_min, 'angle_inc': msg.angle_increment * step,
                        'ranges': ranges, 'time': time.time()}, 'map')

    def on_plan(self, msg):
        now = time.monotonic()
        if msg.poses and now - self.plan_sent < 0.5:
            return
        self.plan_sent = now
        pts = grids.thin_path([(p.pose.position.x, p.pose.position.y) for p in msg.poses])
        self.broadcast({'t': 'plan', 'points': pts}, 'map')

    def on_odom(self, msg):
        now = time.monotonic()
        if now - self.speed_sent < 0.2:
            return
        self.speed_sent = now
        t = msg.twist.twist
        v = math.copysign(math.hypot(t.linear.x, t.linear.y), t.linear.x)
        self.broadcast({'t': 'speed', 'v': round(v, 3), 'w': round(t.angular.z, 2)}, 'speed')

    def send_pose(self):
        if self.tf_buffer is None:
            return
        pose = self.lookup(self.base_frame)
        if pose is not None:
            self.broadcast({'t': 'pose', 'x': round(pose[0], 3), 'y': round(pose[1], 3),
                            'yaw': round(pose[2], 3)}, 'map')

    # ---- commands from the pages (called on the ROS side via the loop) ---------

    def interaction(self, source):
        """Tell power_manager someone uses the page (at most every 5 s per source)."""
        now = time.monotonic()
        if now - self.interaction_sent.get(source, -1e9) >= 5.0:
            self.interaction_sent[source] = now
            self.interaction_pub.publish(String(data=f'web {source}'))

    def drive(self, x, z, speed, y=0.0):
        linear, angular = grids.drive_command(x, z, speed, self.max_linear,
                                              self.reverse_ratio, self.max_angular)
        msg = Twist()
        msg.linear.x = linear
        msg.linear.y = grids.strafe_command(y, speed, self.max_lateral)
        msg.angular.z = angular
        self.cmd_pub.publish(msg)

    def set_mecanum(self, on):
        """Ask esp_config for mecanum (renewed every second) or skid-steer."""
        if on != self.want_mecanum:
            self.want_mecanum = on
            self.kinematics_pub.publish(UInt8(data=1 if on else 0))

    def renew_kinematics(self):
        if self.want_mecanum:
            self.kinematics_pub.publish(UInt8(data=1))

    def jog(self, x, y):
        msg = Twist()
        msg.angular.z = -grids.clamp(float(x), -1.0, 1.0) * self.max_head_rate
        msg.linear.x = grids.clamp(float(y), -1.0, 1.0) * self.max_head_rate
        self.jog_pub.publish(msg)

    def pose_stamped(self, args):
        msg = PoseStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = float(args['x'])
        msg.pose.position.y = float(args['y'])
        q = grids.quaternion_from_yaw(float(args.get('yaw', 0.0)))
        o = msg.pose.orientation
        o.x, o.y, o.z, o.w = q
        return msg

    def initial_pose(self, args):
        p = self.pose_stamped(args)
        msg = PoseWithCovarianceStamped()
        msg.header = p.header
        msg.pose.pose = p.pose
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.25 ** 2      # as Foxglove's pose estimate
        cov[35] = 0.26 ** 2
        msg.pose.covariance = cov
        return msg


class Server:
    """The asyncio side: HTTP for the page, a WebSocket per open page."""

    def __init__(self, node):
        self.node = node
        self.loop = asyncio.get_running_loop()
        node.loop = self.loop
        node.server = self
        self.pages = set()
        self.logs = []
        self.last = {}           # latest status-like messages, for new pages
        self.map_msg = None
        self.thumbs = {}            # map name -> (pgm mtime, PNG)
        self.places_msg = None
        self.frame = None
        self.frame_low = None
        self.low_task = None
        self.encoders = {}          # quality -> task running its ffmpeg, while a page wants it
        self.encoder_procs = {}     # quality -> the running ffmpeg
        self.encoder_retry = {}     # quality -> when to try again after a failure
        self.video_boxes = False    # boxes drawn into the Hailo's video (some page wants)
        self.audio = None           # task reading the microphone, while a page listens
        self.nav = None          # the running go-to-place goal, as {'place', 'remaining'}
        self.ca_path = None         # the robot's certificate authority (HTTPS on)
        self.wifi = wifi.Wifi(node.get_logger())   # the host's Wi-Fi (System tab)
        self.nav_speed_path = os.path.join(node.data_dir, 'web_settings.json')
        self.nav_speed = self.load_settings().get('nav_speed')   # None: Nav2's own
        self.nav_speed_now = None   # what Nav2 runs with (read back)
        self.send_speeds()
        # The map's rotation on the page (rad), the same on every device
        settings = self.load_settings()
        view = settings.get('map_view') or {'rot': float(settings.get('map_rot', 0.0))}
        self.broadcast(dict(view, t='map_view'))

    # ---- HTTP ------------------------------------------------------------------

    async def http(self, path, headers):
        if path.split('?')[0] == '/ws':
            return None          # go on with the WebSocket handshake
        if path.split('?')[0] == '/ping':
            # the page on http probes https://.../ping: it loads only if the browser
            # trusts the robot's certificate, and then the page moves to HTTPS
            return http.HTTPStatus.NO_CONTENT, [('Access-Control-Allow-Origin', '*'),
                                                ('Cache-Control', 'no-store'),
                                                ('Content-Length', '0'),
                                                ('Connection', 'close')], b''
        if path.startswith('/mapthumb/'):
            return await self.map_thumb(path.split('?')[0][len('/mapthumb/'):])
        name = path.split('?')[0].lstrip('/') or 'index.html'
        # normpath, not realpath: with colcon's --symlink-install the files are
        # symlinks into build/
        root = os.path.normpath(self.node.static_dir)
        full = os.path.normpath(os.path.join(root, name))
        if not full.startswith(root + os.sep) or not os.path.isfile(full):
            return http.HTTPStatus.NOT_FOUND, [('Content-Type', 'text/plain')], b'not found\n'
        with open(full, 'rb') as f:
            body = f.read()
        kind = mimetypes.guess_type(full)[0] or 'application/octet-stream'
        if full.endswith('.webmanifest'):
            kind = 'application/manifest+json'
        headers = [('Content-Type', kind), ('Content-Length', str(len(body))),
                   ('Cache-Control', 'no-cache'), ('Connection', 'close')]
        return http.HTTPStatus.OK, headers, body

    async def map_thumb(self, file):
        """Serve a saved map's picture (PNG, THUMB_PX at most), cropped to what was mapped."""
        name = file[:-4] if file.endswith('.png') else ''
        pgm = os.path.join(self.node.data_dir, 'maps', name + '.pgm')
        if not MAP_NAME.match(name) or not os.path.isfile(pgm) or cv2 is None:
            return http.HTTPStatus.NOT_FOUND, [('Content-Type', 'text/plain')], b'not found\n'
        mtime = os.path.getmtime(pgm)
        cached = self.thumbs.get(name)
        if cached is None or cached[0] != mtime:
            body = await self.loop.run_in_executor(None, map_thumb_png, pgm, THUMB_PX)
            if body is None:
                return http.HTTPStatus.NOT_FOUND, [('Content-Type', 'text/plain')], b'bad map\n'
            cached = self.thumbs[name] = (mtime, body)
        return http.HTTPStatus.OK, [('Content-Type', 'image/png'),
                                    ('Content-Length', str(len(cached[1]))),
                                    ('Cache-Control', 'no-cache'), ('Connection', 'close')], \
            cached[1]

    async def run(self):
        # 1 MiB: a "talk" recording (up to 15 s of 16 kHz PCM, base64) fits
        common = {'max_size': 2 ** 20, 'ping_interval': 5, 'ping_timeout': 10}
        ctx = self.tls_context()
        if ctx is None:
            async with ws_serve(self.serve, None, self.node.port,  # IPv4 and IPv6
                                process_request=self.http, **common):
                self.node.get_logger().info(
                    f'web UI on port {self.node.port} (http://rainbow.local/)')
                await self.serve_forever()
            return
        async with ws_serve(self.serve, None, self.node.https_port, ssl=ctx,
                            process_request=self.http, **common), \
                ws_serve(self.serve, None, self.node.port,
                         process_request=self.http_plain, **common):
            self.node.get_logger().info(
                f'web UI on https://rainbow.local/ (port {self.node.https_port}); '
                f'http port {self.node.port}: /ca, and the page without the certificate')
            asyncio.ensure_future(self.tls_renew_loop(ctx))
            await self.serve_forever()

    # ---- HTTPS -------------------------------------------------------------------

    def tls_certs(self):
        n = self.node
        return tls.ensure(n.tls_dir, n.tls_hosts, ['127.0.0.1'] + tls.home_ipv4())

    def tls_context(self):
        """Return the server's SSL context, or None (no tls_dir, or no certificates)."""
        if not self.node.tls_dir:
            return None
        try:
            crt, key, self.ca_path = self.tls_certs()
            ctx = ssl.create_default_context(ssl.Purpose.CLIENT_AUTH)
            ctx.load_cert_chain(crt, key)
            return ctx
        except (OSError, subprocess.SubprocessError, ssl.SSLError) as e:
            self.node.get_logger().error(f'no HTTPS ({e}); plain http only')
            return None

    async def tls_renew_loop(self, ctx):
        """Once a day: renew the server certificate when due (new connections use it)."""
        while True:
            await asyncio.sleep(86400)
            try:
                crt, key, _ = await asyncio.to_thread(self.tls_certs)
                ctx.load_cert_chain(crt, key)
            except (OSError, subprocess.SubprocessError, ssl.SSLError) as e:
                self.node.get_logger().warning(f'certificate renewal failed: {e}')

    async def http_plain(self, path, headers):
        """Serve plain http: the authority to install, and the page as before.

        /ca (instructions) and /ca.crt (the authority). The page itself is served too:
        it moves to HTTPS by itself when the browser trusts the robot's certificate
        (it probes https://.../ping), and stays on http when not.
        """
        name = path.partition('?')[0]
        if name == '/ca.crt':
            with open(self.ca_path, 'rb') as f:
                body = f.read()
            return http.HTTPStatus.OK, [
                ('Content-Type', 'application/x-x509-ca-cert'),
                ('Content-Disposition', 'attachment; filename="rainbow-robot-ca.crt"'),
                ('Content-Length', str(len(body))), ('Connection', 'close')], body
        if name == '/ca':
            return await self.http('/ca.html', headers)
        return await self.http(path, headers)

    # ---- speeds ------------------------------------------------------------------

    def load_settings(self):
        try:
            with open(self.nav_speed_path) as f:
                return json.load(f)
        except (OSError, ValueError):
            return {}

    def save_settings(self, **values):
        settings = self.load_settings()
        settings.update(values)
        try:
            os.makedirs(os.path.dirname(self.nav_speed_path), exist_ok=True)
            with open(self.nav_speed_path, 'w') as f:
                json.dump(settings, f)
        except OSError as e:
            self.node.get_logger().warning(f'cannot save {self.nav_speed_path}: {e}')

    def send_speeds(self):
        n = self.node
        self.broadcast({'t': 'speeds', 'max_linear': n.max_linear, 'min_linear': n.min_linear,
                        'nav': self.nav_speed_now, 'nav_min': n.nav_speed_min,
                        'nav_max': n.nav_speed_max})

    async def serve_forever(self):
        # The Nav2 speed upkeep runs beside the servers: nothing in it can stop them
        # (2026-12-09: an empty answer from a starting Nav2 ended the whole web node)
        asyncio.ensure_future(self.nav_speed_loop())
        asyncio.ensure_future(self.video_boxes_loop())
        await asyncio.Future()

    async def nav_speed_loop(self):
        """Keep Nav2 at the chosen top speed: a Nav2 restart (sleep, wake) loads its own."""
        last_error = None
        while True:
            try:
                await self.apply_nav_speed()
                last_error = None
            except (RuntimeError, asyncio.TimeoutError):
                pass                # Nav2 not running (asleep, starting): next time
            except Exception as e:  # noqa: B902 - never let the upkeep die
                if repr(e) != last_error:
                    self.node.get_logger().warning(f'Nav2 top speed upkeep: {e!r}')
                last_error = repr(e)
            await asyncio.sleep(10.0)

    async def apply_nav_speed(self):
        """Read Nav2's top speed and set the chosen one where it differs."""
        ctrl_res = await self.ros_call('ctrl_get', GetParameters.Request(
            names=['FollowPath.v_linear_max']), 5.0)
        smooth_res = await self.ros_call('smooth_get', GetParameters.Request(
            names=['max_velocity']), 5.0)
        if not ctrl_res.values or not smooth_res.values:
            raise RuntimeError('Nav2 is starting: its parameters are not declared yet')
        ctrl = ctrl_res.values[0].double_value
        smooth = list(smooth_res.values[0].double_array_value)
        want, changed = self.nav_speed, False
        if want is not None and (abs(ctrl - want) > 1e-4 or (
                smooth and abs(smooth[0] - want) > 1e-4)):
            # Only once both are active: they take live changes from then on. Set while
            # Nav2 was starting (a wake), the value read back right but both kept
            # nav2.yaml's 0.50 m/s (2026-12-12: the page said 0.30, Nav2 drove 0.50)
            for client in ('ctrl_state', 'smooth_state'):
                res = await self.ros_call(client, GetState.Request(), 5.0)
                if res.current_state.id != State.PRIMARY_STATE_ACTIVE:
                    raise RuntimeError('Nav2 is starting: not active yet')
        if want is not None and abs(ctrl - want) > 1e-4:
            await self.set_param('ctrl_set', 'FollowPath.v_linear_max', ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE, double_value=want))
            ctrl, changed = want, True
        if want is not None and smooth and abs(smooth[0] - want) > 1e-4:
            await self.set_param('smooth_set', 'max_velocity', ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                double_array_value=[want] + smooth[1:]))
            changed = True
        if changed:
            self.node.get_logger().info(f'Nav2 top speed set to {want:.2f} m/s')
        if ctrl != self.nav_speed_now:
            self.nav_speed_now = round(ctrl, 3)
            self.send_speeds()

    async def video_boxes_loop(self):
        """Keep the Hailo's video_boxes as the pages want: a restarted Hailo starts off."""
        while True:
            await asyncio.sleep(10.0)
            if self.node.hailo_served and self.pages:
                await self.apply_video_boxes()

    async def apply_video_boxes(self):
        try:
            await self.set_param('hailo_set', 'video_boxes', ParameterValue(
                type=ParameterType.PARAMETER_BOOL, bool_value=self.video_boxes))
        except (RuntimeError, asyncio.TimeoutError):
            pass                    # the Hailo not running (asleep, starting): next time

    async def set_param(self, client, name, value):
        res = await self.ros_call(client, SetParameters.Request(
            parameters=[Parameter(name=name, value=value)]), 5.0)
        if not res.results[0].successful:
            raise RuntimeError(f'{name}: {res.results[0].reason}')

    async def set_nav_speed(self, value):
        n = self.node
        value = round(min(max(float(value), n.nav_speed_min), n.nav_speed_max), 2)
        self.nav_speed = value
        self.save_settings(nav_speed=value)
        await self.apply_nav_speed()
        return True, f'Nav2 top speed {value:.2f} m/s'

    # ---- pages -----------------------------------------------------------------

    async def serve(self, ws, path=None):
        page = Client(ws)
        self.pages.add(page)
        self.update_wanted()
        try:
            for msg in self.last.values():
                await ws.send(json.dumps(msg))
            if self.places_msg:
                await ws.send(json.dumps(self.places_msg))
            if self.logs:
                await ws.send(json.dumps({'t': 'logs', 'entries': self.logs}))
            self.refresh_places()
            async for raw in ws:
                if isinstance(raw, str):
                    await self.on_message(page, raw)
        except websockets.ConnectionClosed:
            pass
        finally:
            self.pages.discard(page)
            if page.driving:
                self.node.drive(0.0, 0.0, 0.0)
            self.update_wanted()
            self.node.set_mecanum(any(p.mecanum for p in self.pages))

    def update_wanted(self):
        groups = set()
        if self.pages:
            groups.add('base')
        for page in self.pages:
            for group, on in page.want.items():
                if not on or group == 'boxes':
                    continue
                if group == 'camera' and page.quality in H264_QUALITIES:
                    group = 'video:' + page.quality
                groups.add(group)
        self.node.set_wanted(groups)
        self.update_encoders()
        self.update_audio()
        boxes = any(p.want['camera'] and p.want['boxes'] and p.quality in H264_QUALITIES
                    for p in self.pages)
        if boxes != self.video_boxes:
            self.video_boxes = boxes
            asyncio.ensure_future(self.apply_video_boxes())

    async def on_message(self, page, raw):
        try:
            msg = json.loads(raw)
        except ValueError:
            return
        kind = msg.get('t')
        if kind == 'drive':
            x, z = float(msg.get('x', 0.0)), float(msg.get('z', 0.0))
            y = float(msg.get('y', 0.0))
            page.driving = x != 0.0 or z != 0.0 or y != 0.0
            page.last_drive = time.monotonic()
            if page.driving:
                self.node.interaction('drive')
            if 'top' in msg:        # the page's top speed in m/s
                speed = float(msg['top']) / self.node.max_linear
            else:
                speed = float(msg.get('speed', 1.0))
            self.node.drive(x, z, speed, y)
        elif kind == 'kinematics':
            page.mecanum = bool(msg.get('mecanum'))
            self.node.set_mecanum(any(p.mecanum for p in self.pages))
        elif kind == 'head':
            self.node.interaction('head')
            self.node.jog(msg.get('x', 0.0), msg.get('y', 0.0))
        elif kind == 'want':
            had_map = page.want['map']
            before = (page.want['camera'], page.quality)
            for key in page.want:
                if key in msg:
                    page.want[key] = bool(msg[key])
            if msg.get('quality') in ('h264', 'h264_high', 'low', 'high'):
                page.quality = msg['quality']
            if (page.want['camera'], page.quality) != before:
                page.need_key = True
                page.video.clear()      # nothing of the old stream after the new one
            if page.want['camera']:
                self.node.interaction('camera')
            self.update_wanted()
            if page.want['map'] and not had_map and self.map_msg:
                await page.ws.send(json.dumps(self.map_msg))
        elif kind == 'call':
            self.node.interaction(str(msg.get('op')))
            asyncio.ensure_future(self.call(page, msg))
        elif kind == 'ping':
            if page.want['camera']:
                self.node.interaction('camera')
            await page.ws.send(json.dumps({'t': 'pong', 'time': msg.get('time')}))

    def broadcast(self, message, group=None):
        kind = message.get('t')
        if kind in ('status', 'tracker', 'speeds', 'map_view', 'maps') or (kind == 'flag'):
            key = kind if kind != 'flag' else 'flag:' + message['name']
            self.last[key] = message
        elif kind == 'relocalize':    # a page opened meanwhile sees it; ends are not replayed
            if message.get('state') == 'active':
                self.last['relocalize'] = message
            else:
                self.last.pop('relocalize', None)
        elif kind == 'goal':          # a page opened mid-trip sees it; ends are not replayed
            if message['state'] == 'active':
                self.last['goal'] = message
            else:
                self.last.pop('goal', None)
        data = json.dumps(message)
        for page in list(self.pages):
            if group is None or page.want.get(group):
                asyncio.ensure_future(self.send(page, data))

    async def send(self, page, data):
        try:
            await page.ws.send(data)
        except websockets.ConnectionClosed:
            pass

    def add_log(self, entry):
        self.logs.append(entry)
        del self.logs[:-LOG_KEEP]
        self.broadcast(entry)

    def on_map(self, message):
        self.map_msg = message
        self.broadcast(message, 'map')

    # ---- camera ----------------------------------------------------------------

    def camera_ready(self):
        """Whether some page would take a frame now (from the ROS thread)."""
        if not self.node.get_parameter('camera_enabled').value:
            return False
        if self.encoder_procs:
            return True             # the encoders take every frame
        for page in list(self.pages):
            if page.want['camera'] and not page.camera_busy:
                if page.quality == 'high' or self.low_task is None or self.low_task.done():
                    return True
        return False

    def on_frame(self, jpeg):
        self.frame = jpeg
        self.update_encoders()          # after an ffmpeg failure, once its retry time passed
        for proc in list(self.encoder_procs.values()):
            if not proc.stdin.is_closing():
                if proc.stdin.transport.get_write_buffer_size() < 2 ** 20:
                    proc.stdin.write(jpeg)  # else ffmpeg is behind: drop the frame
        if any(p.want['camera'] and p.quality == 'high' for p in self.pages):
            for page in self.pages:
                if page.want['camera'] and page.quality == 'high':
                    self.send_frame(page, jpeg)
        if any(p.want['camera'] and p.quality == 'low' for p in self.pages):
            if self.low_task is None or self.low_task.done():
                self.low_task = asyncio.ensure_future(self.make_low(jpeg))

    async def make_low(self, jpeg):
        if cv2 is None:
            low = jpeg
        else:
            low = await self.loop.run_in_executor(None, shrink, jpeg, self.node.low_width)
        for page in list(self.pages):
            if page.want['camera'] and page.quality == 'low':
                self.send_frame(page, low)

    # ---- h264 (ffmpeg) ------------------------------------------------------------

    def h264_wanted(self, quality):
        """Whether ffmpeg must encode this quality here (the Hailo does not)."""
        return quality not in self.node.hailo_served and any(
            p.want['camera'] and p.quality == quality for p in self.pages)

    def video_source_changed(self):
        """The Hailo started or stopped encoding: every H.264 page starts afresh at a
        keyframe of the new source (a mix of two encoders' frames breaks the picture)."""
        for page in self.pages:
            if page.quality in H264_QUALITIES:
                page.need_key = True
                page.video.clear()
        self.update_encoders()

    def update_encoders(self):
        now = time.monotonic()
        for quality in H264_QUALITIES:
            wanted = self.h264_wanted(quality)
            task = self.encoders.get(quality)
            if wanted and task is None and now >= self.encoder_retry.get(quality, 0.0):
                self.encoders[quality] = asyncio.ensure_future(self.run_encoder(quality))
            elif not wanted and task is not None:
                task.cancel()
                del self.encoders[quality]

    async def run_encoder(self, quality):
        width, crf, maxrate = H264_QUALITIES[quality]
        width = width or self.node.h264_width
        scale = ['-vf', f'scale={width}:-2'] if width > 0 else []
        cmd = ['ffmpeg', '-hide_banner', '-loglevel', 'error',
               '-fflags', 'nobuffer', '-probesize', '32', '-analyzeduration', '0',
               # image2pipe: ffmpeg 6.1's mjpeg demuxer on a pipe passed on 2 frames in 60
               '-f', 'image2pipe', '-c:v', 'mjpeg', '-framerate', '15', '-i', 'pipe:0',
               *scale,
               '-c:v', 'libx264', '-preset', 'ultrafast', '-tune', 'zerolatency',
               '-profile:v', 'baseline', '-g', '15', '-crf', str(crf),
               '-maxrate', maxrate, '-bufsize', maxrate,
               '-x264-params', 'aud=1:repeat-headers=1', '-f', 'h264', 'pipe:1']
        size = f'{width} px' if width > 0 else 'full size'
        log = self.node.get_logger()
        try:
            proc = await asyncio.create_subprocess_exec(
                *cmd, stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE)
        except OSError as e:
            log.error(f'cannot start ffmpeg for the {quality} camera: {e}')
            self.encoders.pop(quality, None)
            self.encoder_retry[quality] = time.monotonic() + 10.0
            return
        self.encoder_procs[quality] = proc
        log.info(f'{quality} camera: encoding ({size}) while a page watches')
        buf = b''
        try:
            while True:
                data = await proc.stdout.read(65536)
                if not data:
                    break
                units, buf = grids.split_access_units(buf + data)
                for unit in units:
                    self.on_unit(quality, unit)
            log.warning(f'ffmpeg ({quality} camera) ended, code {await proc.wait()}')
            self.encoders.pop(quality, None)
            self.encoder_retry[quality] = time.monotonic() + 5.0
        finally:
            self.encoder_procs.pop(quality, None)
            if proc.returncode is None:
                proc.kill()
                await proc.wait()
                log.info(f'{quality} camera: stopped (no page watching)')

    def on_unit(self, quality, unit):
        key = grids.is_keyframe(unit)
        for page in list(self.pages):
            if not (page.want['camera'] and page.quality == quality):
                continue
            if len(page.video) >= VIDEO_QUEUE:
                page.video.clear()      # a second behind: start again at a keyframe
                page.need_key = True
            if page.need_key and not key:
                continue                # a skipped frame breaks the ones after it
            page.need_key = False
            page.video.append(unit)
            if page.video_task is None or page.video_task.done():
                page.video_task = asyncio.ensure_future(self.send_video(page))

    async def send_video(self, page):
        # In order, one at a time; a slow moment fills the queue instead of
        # skipping to the next keyframe (up to a second of still picture)
        try:
            while page.video:
                await page.ws.send(page.video.popleft())
        except websockets.ConnectionClosed:
            page.video.clear()

    def send_frame(self, page, jpeg):
        if page.camera_busy:
            return               # still sending the last one: drop this frame
        page.camera_busy = True

        async def go():
            try:
                await page.ws.send(jpeg)
            except websockets.ConnectionClosed:
                pass
            finally:
                page.camera_busy = False
        asyncio.ensure_future(go())

    # ---- audio (the robot's microphone) --------------------------------------------

    def update_audio(self):
        wanted = any(p.want['audio'] for p in self.pages)
        if wanted and self.audio is None:
            self.audio = asyncio.ensure_future(self.run_audio())
        elif not wanted and self.audio is not None:
            self.audio.cancel()
            self.audio = None

    async def run_audio(self):
        """Read the voice node's audio tap and send it on, retrying while it is away."""
        log = self.node.get_logger()
        ok = None
        while True:
            sock = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
            sock.setblocking(False)
            try:
                await self.loop.sock_connect(sock, self.node.audio_tap)
                log.info('microphone: streaming while a page listens')
                ok = True
                self.broadcast({'t': 'audio', 'ok': True}, 'audio')
                while True:
                    pcm = await self.loop.sock_recv(sock, 8192)
                    if not pcm:
                        break
                    frame = AUDIO_TAG + grids.mulaw_encode(pcm)
                    for page in list(self.pages):
                        if page.want['audio'] and not page.audio_busy:
                            self.send_audio(page, frame)
                log.warning('microphone: the voice node closed its audio tap')
            except OSError as e:
                if ok is not False:
                    log.warning(f'microphone: no audio tap at {self.node.audio_tap} ({e}); '
                                'is rainbow_voice running?')
            finally:
                sock.close()
                if ok is True:
                    log.info('microphone: stopped')
            if ok is not False:
                self.broadcast({'t': 'audio', 'ok': False}, 'audio')
            ok = False
            await asyncio.sleep(3.0)

    def send_audio(self, page, frame):
        page.audio_busy = True

        async def go():
            try:
                await page.ws.send(frame)
            except websockets.ConnectionClosed:
                pass
            finally:
                page.audio_busy = False
        asyncio.ensure_future(go())

    # ---- calls -----------------------------------------------------------------

    async def ros_call(self, name, request, timeout=10.0):
        client = self.node.srv[name]
        if not client.service_is_ready():
            raise RuntimeError(f'{client.srv_name} is not available')
        return await self.ros_future(client.call_async(request), timeout)

    async def ros_future(self, rfut, timeout):
        afut = self.loop.create_future()

        def done(f):
            self.loop.call_soon_threadsafe(lambda: afut.done() or afut.set_result(f))
        rfut.add_done_callback(done)
        f = await asyncio.wait_for(afut, timeout)
        return f.result()

    def refresh_places(self):
        asyncio.ensure_future(self._refresh_places())

    async def _refresh_places(self):
        try:
            res = await self.ros_call('places', ListPlaces.Request(), 5.0)
        except (RuntimeError, asyncio.TimeoutError):
            return False
        self.places_msg = {'t': 'places', 'map': res.map, 'places': [
            {'name': p.name, 'x': p.x, 'y': p.y, 'yaw': p.yaw, 'room': p.room,
             'description': p.description, 'source': p.source, 'confirmed': p.confirmed}
            for p in res.places]}
        self.broadcast(self.places_msg)
        return True

    async def call(self, page, msg):
        op, args, cid = msg.get('op'), msg.get('args') or {}, msg.get('id')
        data = None
        try:
            res = await self.do(op, args)
            ok, text = res[0], res[1]
            data = res[2] if len(res) > 2 else None    # extra answer for the page
        except asyncio.TimeoutError:
            ok, text = False, f'{op}: no answer'
        except Exception as e:  # noqa: B902 - any failure goes back to the page
            ok, text = False, str(e) or type(e).__name__
        try:
            await page.ws.send(json.dumps({'t': 'result', 'id': cid, 'op': op,
                                           'ok': ok, 'message': text, 'data': data}))
        except websockets.ConnectionClosed:
            pass

    async def do(self, op, args):
        node = self.node
        if op == 'stop':
            res = await self.ros_call('stop', Trigger.Request())
            if args.get('people'):      # the STOP button: and follow nobody until asked
                await self.ros_call('greet', SetBool.Request(data=False))
            return res.success, res.message
        if op == 'sleep':
            res = await self.ros_call('sleep', Trigger.Request())
            return res.success, res.message
        if op == 'quiet':
            res = await self.ros_call('quiet', SetBool.Request(data=bool(args.get('on'))))
            return res.success, res.message
        if op in ('remember_face', 'forget_face'):
            # the head turns to the face and waits for it to be whole in the picture
            res = await self.ros_call(op, FaceName.Request(name=str(args.get('name', ''))),
                                      20.0)
            return res.success, res.message
        if op == 'persona':
            res = await self.ros_call('persona', SetPersona.Request(
                persona=str(args.get('persona', ''))))
            return res.success, res.message
        if op == 'relocalize':
            res = await self.ros_call('relocalize', Trigger.Request())
            return res.success, ('forgot my position: working it out again from the lidar, '
                                 'turning as needed' if res.success else res.message)
        if op == 'head_center':
            res = await self.ros_call('head_center', Trigger.Request())
            return res.success, res.message
        if op == 'head_pose':
            res = await self.ros_call('head_pose', SetHeadPose.Request(
                pan=float(args.get('pan', 0.0)), tilt=float(args.get('tilt', 0.0))))
            return res.success, res.message
        if op == 'eyes':
            res = await self.ros_call('eyes', SetExpression.Request(
                expression=str(args.get('expression', 'happy'))))
            return res.success, res.message
        if op == 'chirp':
            self.node.chirp_pub.publish(String(data=str(args.get('name', ''))[:40]))
            return True, ''
        if op == 'say':
            res = await self.ros_call('say', Say.Request(text=str(args.get('text', ''))[:300]),
                                      60.0)
            return res.success, res.message or 'said'
        if op == 'track':
            res = await self.ros_call('track', Track.Request(
                target=str(args.get('target', 'face'))))
            return res.success, res.message
        if op == 'greet':
            res = await self.ros_call('greet', SetBool.Request(data=bool(args.get('on'))))
            return res.success, res.message
        if op == 'track_stop':
            if args.get('people'):      # "Stop following": nobody followed until asked
                await self.ros_call('greet', SetBool.Request(data=False))
            res = await self.ros_call('track_stop', Trigger.Request())
            return res.success, res.message
        if op == 'goal':
            if node.go_client.server_is_ready():
                node.brain_goal_pub.publish(node.pose_stamped(args))
            else:
                node.goal_pub.publish(node.pose_stamped(args))
            return True, 'going there'
        if op == 'initialpose':
            node.pose_pub.publish(node.initial_pose(args))
            return True, 'pose set'
        if op == 'place_save':
            from_pick = 'x' in args
            if from_pick:
                node.pick_pub.publish(node.pose_stamped(args))
                await asyncio.sleep(0.3)     # let the brain take the pick first
            res = await self.ros_call('place_save', SavePlace.Request(
                name=str(args.get('name', '')).strip(), room=str(args.get('room', '')),
                description=str(args.get('description', '')), from_pick=from_pick))
            self.refresh_places()
            return res.success, res.message
        if op == 'place_delete':
            res = await self.ros_call('place_delete', DeletePlace.Request(
                name=str(args.get('name', ''))))
            self.refresh_places()
            return res.success, res.message
        if op == 'place_go':
            return await self.go_to_place(str(args.get('place', '')))
        if op == 'talk':
            if (self.last.get('status') or {}).get('mode') != 'remote':
                return False, 'no Whisper: the agent on the Mac is not connected'
            raw = base64.b64decode(str(args.get('audio', '')))[:TALK_MAX_BYTES]
            if len(raw) < 16000:        # under half a second
                return False, 'too short: hold the button while you speak'
            msg = Utterance(sample_rate=16000)
            msg.samples = array.array('h', raw[:len(raw) // 2 * 2])
            node.talk_pub.publish(msg)
            return True, 'sent: Rainbow will say it (Whisper on the Mac writes it out)'
        if op == 'map_view':
            view = {'rot': math.remainder(float(args.get('rot', 0.0)), 2 * math.pi),
                    'follow': bool(args.get('follow', True))}
            if args.get('span') is not None:
                view['span'] = min(max(float(args['span']), 0.2), 200.0)
            if not view['follow'] and args.get('x') is not None and args.get('y') is not None:
                view['x'], view['y'] = float(args['x']), float(args['y'])
            self.save_settings(map_view=view)
            self.broadcast(dict(view, t='map_view'))
            return True, 'map view saved'
        if op == 'nav_speed':
            return await self.set_nav_speed(args.get('value', node.nav_speed_max))
        if op == 'map':
            res = await self.ros_call('map', MapCommand.Request(
                command=str(args.get('command', '')), name=str(args.get('name', '')),
                new_name=str(args.get('new_name', ''))), 30.0)
            return res.success, res.message
        if op == 'places':
            ok = await self._refresh_places()
            return ok, '' if ok else 'the brain is not answering'
        if op.startswith('wifi_'):
            return await self.do_wifi(op, args)
        return False, f'unknown command {op}'

    async def do_wifi(self, op, args):
        """The System tab's Wi-Fi: the host's NetworkManager (rainbow_web/wifi.py)."""
        w = self.wifi
        if op == 'wifi_status':
            return True, '', await w.status()
        if op == 'wifi_scan':
            nets = await w.scan()
            return True, f'{len(nets)} networks' if nets else 'no networks found', nets
        if op == 'wifi_connect':
            ssid = str(args.get('ssid', ''))
            password = str(args.get('password', ''))
            error = w.check(ssid, password)
            if error:
                return False, error
            asyncio.ensure_future(w.switch(ssid, password, bool(args.get('hidden'))))
            return True, (f'joining {ssid}: this page drops now. Put your phone on {ssid} '
                          'and open rainbow.local. If it fails, the robot goes back to the '
                          'network it was on (its own one: within about a minute)')
        if op == 'wifi_forget':
            return await w.forget(str(args.get('ssid', '')))
        return False, f'unknown command {op}'

    async def go_to_place(self, place):
        client = self.node.go_client
        if not client.server_is_ready():
            return False, 'the brain is not running'

        def feedback(fb):
            self.loop.call_soon_threadsafe(self.broadcast, {
                't': 'nav', 'place': place, 'active': True,
                'remaining': round(fb.feedback.distance_remaining, 2),
                'eta': round(fb.feedback.seconds_remaining)})
        handle = await self.ros_future(
            client.send_goal_async(GoToPlace.Goal(place=place), feedback_callback=feedback),
            10.0)
        if not handle.accepted:
            return False, f'not going to {place}'
        self.broadcast({'t': 'nav', 'place': place, 'active': True})
        asyncio.ensure_future(self.nav_result(place, handle))
        return True, f'going to {place}'

    async def nav_result(self, place, handle):
        try:
            res = await self.ros_future(handle.get_result_async(), 3600.0)
            ok, text = res.result.success, res.result.message
        except Exception as e:  # noqa: B902
            ok, text = False, str(e)
        self.broadcast({'t': 'nav', 'place': place, 'active': False, 'ok': ok,
                        'message': text})


def shrink(jpeg, width):
    """Return the JPEG at half its size or less (width px at most), quality 70."""
    buf = np.frombuffer(jpeg, dtype=np.uint8)
    img = cv2.imdecode(buf, cv2.IMREAD_REDUCED_COLOR_2)
    if img is None:
        return jpeg
    h, w = img.shape[:2]
    if w > width:
        img = cv2.resize(img, (width, int(round(h * width / w))), interpolation=cv2.INTER_AREA)
    ok, out = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])
    return out.tobytes() if ok else jpeg


def map_thumb_png(path, size):
    """PNG of a map_server image: the mapped part, at most size px, in the page's colours."""
    img = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
    if img is None:
        return None
    rows, cols = np.nonzero(img != 205)
    if len(rows):
        pad = 4
        img = img[max(rows.min() - pad, 0):rows.max() + pad + 1,
                  max(cols.min() - pad, 0):cols.max() + pad + 1]
    out = np.zeros(img.shape + (4,), dtype=np.uint8)   # BGRA, as grids.map_rgba
    out[...] = grids.UNKNOWN_BGR + (255,)               # unexplored
    out[img > 230] = (232, 232, 232, 255)               # explored, free
    out[img < 100] = (24, 24, 24, 255)                  # walls
    h, w = img.shape
    scale = min(1.0, size / max(h, w))
    if scale < 1.0:
        out = cv2.resize(out, (max(1, int(w * scale)), max(1, int(h * scale))),
                         interpolation=cv2.INTER_AREA)
    ok, png = cv2.imencode('.png', out)
    return png.tobytes() if ok else None


def main():
    rclpy.init()
    node = WebNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass
    threading.Thread(target=spin, daemon=True).start()

    async def serve():
        # Stop on SIGINT / SIGTERM (supervisor). rclpy's own SIGTERM handler
        # does not end the process while the asyncio loop runs.
        loop = asyncio.get_running_loop()
        stopped = asyncio.Event()
        for sig in (signal.SIGINT, signal.SIGTERM):
            loop.add_signal_handler(sig, stopped.set)
        server = asyncio.ensure_future(Server(node).run())
        waiter = asyncio.ensure_future(stopped.wait())
        await asyncio.wait({server, waiter}, return_when=asyncio.FIRST_COMPLETED)
        for task in (server, waiter):
            task.cancel()
        if server.done() and not server.cancelled() and server.exception():
            raise server.exception()
    try:
        asyncio.run(serve())
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.drive(0.0, 0.0, 0.0)
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
