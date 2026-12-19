"""Mapping on demand, the saved maps and auto map: the phone page's Map tab.

The node 'mapper' (in web.launch.py, beside the page it serves; restarting the brain
does not stop it). The maps are on the data volume (rainbow_brain.maps).

Mapping: start stops rainbow_localization (map_server + AMCL) and starts rainbow_slam
(slam_toolbox, never both: both publish map -> odom); Nav2 keeps running on SLAM's
map, so goals, teleop and auto map work while mapping. A new map starts empty, in a
map frame of its own. Continuing the active map loads its pose graph (map_file_name)
with the robot where AMCL has it (map_start_pose, so AMCL must be sure): the map frame
stays, and so do its places and photos. The start parameters are in
<data_dir>/maps/slam_session.yaml (slam.launch.py reads it), removed once SLAM has
published its first map, so a later restart of rainbow_slam cannot load a stale pose.

Save writes the pose graph (/slam_toolbox/serialize_map: mapping can go on later) and
the map image (map_server's format, from /map), keeps an updated map's old version in
maps/backup/, saves where the robot is (pose_keeper's file: AMCL starts there), then
goes back to localization on the saved map and restarts the brain (its places, photos
and relocalization are per map). Saved under a new name from a continued map, the
places and photos are copied (the same frame). Discard goes back without saving.

Use, rename and delete work on the saved maps while not mapping. Use forgets the
map's saved pose (the robot is likely elsewhere than when it was last there): AMCL
starts with global localization and the brain relocalizes at rest.

The state follows supervisor: rainbow_slam running means mapping, whoever started it
(a run started by hand is a new map), stopped means not (a low battery stops it: the
unsaved map is lost).

Auto map (explore) drives Nav2 to frontier goals (rainbow_brain.frontiers: only
through gaps the robot can turn round in, goals with room to turn, away from what the
global costmap has, the ToF's low obstacles too) one after another, best first, until
none is left; with none in reach, short moves to see more. Started right after New
map, it waits for SLAM's first map, and with nothing to go for yet (the robot off
SLAM's first scrap of map) it drives kick_m in the most open direction on the map (Nav2's
spin there, then drive_on_heading, both costmap-checked; with no direction it can turn to,
it backs up 10 cm first, as Nav2's recovery does) and looks again. Each goal is first planned
(compute_path_to_pose): one without a path is skipped in seconds instead of Nav2
trying for minutes. A goal whose frontier gets mapped on the way is cut short, one the
robot gets no closer to for explore_no_progress_s is given up. Reached goals whose
frontier stays (glass, black things) and failed goals are not tried again. Only auto
map does this: goals from the page, places and the brain are Nav2's as before.
It stops on explore_stop, a goal cancelled by anyone else (the page's STOP, the
brain's stop), a pick-up, max_failures failed goals in a row, the end of mapping or
explore_max_s. Nav2 does the driving: its costmaps (lidar and ToF),
the collision monitor and its recoveries.

/maps/state (std_msgs/String, JSON, latched): {active, mapping, kind ('new' |
'continue'), base (the continued map), started (epoch s), busy (the step running, or
''), sure (the brain is sure where the robot is: continuing is possible), nav2, maps:
[rainbow_brain.maps info + active], explore: {state: off | running | done | stopped |
failed, text, goals (reached), started}, notice: {id, text, bad} (the last outcome,
for a toast)}.
/maps/command (rainbow_interfaces/MapCommand): see the service file.
"""

import json
import math
import os
import subprocess
import threading
import time
import uuid

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import BackUp, ComputePathToPose, DriveOnHeading, NavigateToPose, Spin
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid
from rainbow_brain import frontiers
from rainbow_brain.goal_client import GoalClient, GoalHandle
from rainbow_brain.maps import clean_name, MapStore
from rainbow_brain.nav_errors import describe as describe_nav2_error
from rainbow_brain.tap import Tap
from rainbow_interfaces.msg import BrainStatus
from rainbow_interfaces.srv import MapCommand
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from slam_toolbox.srv import SerializePoseGraph
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener
from unique_identifier_msgs.msg import UUID
import yaml

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class StopExplore(Exception):
    pass


class Mapper(Node):

    def __init__(self):
        super().__init__('mapper')
        param = self.declare_parameter
        self.data_dir = param('data_dir', '/data/rainbow').value
        seed_dir = param('seed_dir', '').value
        default = param('default_map', '').value
        self.slam_program = param('slam_program', 'rainbow_slam').value
        self.loc_program = param('localization_program', 'rainbow_localization').value
        self.brain_program = param('brain_program', 'rainbow_brain').value
        self.map_frame = param('map_frame', 'map').value
        self.base_frame = param('base_frame', 'base_footprint').value
        # Auto map (rainbow_brain.frontiers)
        self.passage = param('explore_passage_m', 0.26).value
        self.turn_room = param('explore_turn_m', 0.20).value
        # edges shorter than this are left: 0.3 m slivers at mapped rooms' borders (under
        # furniture, dark spots) sent it back across explored rooms again and again (0.25)
        self.min_frontier = param('explore_min_frontier_m', 0.5).value
        self.reach = param('explore_reach_m', 0.8).value
        self.explore_max = param('explore_max_s', 1200.0).value
        self.goal_timeout = param('explore_goal_timeout_s', 90.0).value
        # a goal the robot gets explore_progress_m no closer to in this long is given up
        self.no_progress = param('explore_no_progress_s', 20.0).value
        self.progress_m = param('explore_progress_m', 0.15).value
        # goal spots this costly on the global costmap (0-100; ~50: ~20 cm from an
        # obstacle, the ToF's included) are not chosen
        self.max_cost = param('explore_max_cost', 50).value
        self.plan_tries = param('explore_plan_tries', 5).value
        # right after New map: wait this long for SLAM's map and pose, then up to
        # explore_kicks drives of explore_kick_m when there is nothing to go for: in the
        # most open directions, up to explore_kick_tries of them (turning there first)
        self.map_wait = param('explore_map_wait_s', 15.0).value
        self.kicks = param('explore_kicks', 3).value
        self.kick_tries = param('explore_kick_tries', 3).value
        self.kick_m = param('explore_kick_m', 0.3).value
        self.max_failures = param('explore_max_failures', 5).value
        # short moves in a row when no edge is in reach (a new map round a robot at rest)
        self.max_nudges = param('explore_max_nudges', 3).value
        # every goal checked without a path: the robot is boxed in on the costmap, not
        # the goals (2026-12-19: 26 goals marked tried in 4 s at one spot, then "done"
        # with half a room left); up to this many moves to get out
        self.max_escapes = param('explore_max_escapes', 3).value
        # before "done": look again this many times at spots that failed (from another
        # spot, or once the ToF's ghosts have faded, they are often fine)
        self.second_looks = param('explore_second_looks', 1).value
        # an edge gone for this many times (reached or not) and still there is left: the
        # lidar cannot see into it (2026-12-19: four trips to one 2.4 m edge in a minute)
        self.edge_tries = param('explore_edge_tries', 2).value

        self.store = MapStore(self.data_dir, seed_dir, default)
        try:
            seeded = self.store.seed()
            if seeded:
                self.get_logger().info(f'maps copied to {self.store.root}: {seeded}')
        except OSError as e:
            self.get_logger().error(f'cannot seed {self.store.root}: {e}')
        self.session_path = os.path.join(self.store.root, 'session.json')
        self.slam_params = os.path.join(self.store.root, 'slam_session.yaml')

        self.lock = threading.RLock()
        self.work = threading.Lock()        # one long step at a time
        self.mapping = False
        self.session = self.load_session()
        self.busy = ''
        self.notice = {'id': 0, 'text': '', 'bad': False}
        self.explore = {'state': 'off', 'text': '', 'goals': 0, 'started': 0}
        self.explore_thread = None
        self.explore_stop = threading.Event()
        self.nav_handle = None
        self.grid = None                    # the latest /map
        self.map_count = 0                  # /map messages since mapping started
        self.certainty = ''                 # the brain's (AMCL, and lost after a put-down)
        self.lifted = False
        self.tf_buffer = None
        self.tf_listener = None
        self.last_sent = ''

        g = {'callback_group': ReentrantCallbackGroup()}
        self.state_pub = self.create_publisher(String, '/maps/state', LATCHED)
        self.interaction_pub = self.create_publisher(String, '/power/interaction', 10)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED, **g)
        self.create_subscription(BrainStatus, '/brain/status', self.on_brain, LATCHED, **g)
        self.create_subscription(Bool, '/lifted', self.on_lifted, LATCHED, **g)
        self.serialize_client = self.create_client(
            SerializePoseGraph, '/slam_toolbox/serialize_map', **g)
        self.nav = GoalClient(self, NavigateToPose, 'navigate_to_pose', **g)
        # Auto map's own tree: a goal is reached within 0.35 m, any heading (nav2.yaml's
        # explore_goal_checker); page goals, places and the brain's trips keep the default
        self.explore_bt = os.path.join(get_package_share_directory('rainbow_bringup'),
                                       'behavior_trees', 'navigate_to_pose_explore.xml')
        self.planner = GoalClient(self, ComputePathToPose, 'compute_path_to_pose', **g)
        self.drive = GoalClient(self, DriveOnHeading, 'drive_on_heading', **g)
        self.spin = GoalClient(self, Spin, 'spin', **g)
        self.backup = GoalClient(self, BackUp, 'backup', **g)
        self.clear_global = self.create_client(
            ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap', **g)
        # Nav2's global costmap (the ToF's low obstacles), only while auto map runs; best
        # effort (a slow reliable reader of Nav2's big topics once stalled it, AGENTS.md)
        self.costmap = None
        self.costmap_tap = Tap('mapper_costmap', OccupancyGrid, '/global_costmap/costmap',
                               QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
                               self.on_costmap)
        self.create_service(MapCommand, '/maps/command', self.on_command, **g)
        self.create_timer(10.0, self.publish_state, **g)    # the list's dates, AMCL "sure"
        # Before the first state: a restart while mapping must not say "not mapping" for a
        # moment (the brain relocalized on the saved map then, turning, 2026-12-10)
        if self.slam_program in self.running(self.slam_program):
            self.mapping = True
            if not self.session:
                self.save_session({'kind': 'new', 'base': '', 'started': time.time()})
            self.get_logger().info(f'{self.slam_program} is running: mapping '
                                   f'({self.session.get("kind")} map)')
        threading.Thread(target=self.watch, daemon=True).start()
        self.publish_state()

    # State

    def load_session(self):
        try:
            with open(self.session_path) as f:
                data = json.load(f)
            return data if isinstance(data, dict) else {}
        except (OSError, ValueError):
            return {}

    def save_session(self, session):
        self.session = session
        tmp = self.session_path + '.tmp'
        os.makedirs(os.path.dirname(tmp), exist_ok=True)
        with open(tmp, 'w') as f:
            json.dump(session, f)
        os.replace(tmp, self.session_path)

    def end_session(self):
        self.session = {}
        for path in (self.session_path, self.slam_params):
            try:
                os.remove(path)
            except OSError:
                pass

    def sure(self):
        return self.certainty == 'sure'

    def publish_state(self):
        with self.lock:
            try:
                maps = self.store.catalog()
            except OSError as e:
                maps = []
                self.get_logger().warning(f'cannot list maps: {e}')
            state = {
                'active': self.store.active(), 'mapping': self.mapping,
                'kind': self.session.get('kind', '') if self.mapping else '',
                'base': self.session.get('base', '') if self.mapping else '',
                'started': self.session.get('started', 0) if self.mapping else 0,
                'busy': self.busy, 'sure': self.sure(), 'maps': maps,
                'explore': dict(self.explore), 'notice': dict(self.notice),
                'nav2': self.nav.server_is_ready()}
            text = json.dumps(state)
            if text != self.last_sent:
                self.last_sent = text
                self.state_pub.publish(String(data=text))

    def tell(self, text, bad=False):
        # two calls: rclpy refuses one call site logging at two severities (it raised
        # here and killed auto map's thread, 2026-12-13)
        if bad:
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)
        with self.lock:
            self.notice = {'id': self.notice['id'] + 1, 'text': text, 'bad': bad}
        self.publish_state()

    def set_busy(self, text):
        with self.lock:
            self.busy = text
        if text:
            self.get_logger().info(text)
        self.publish_state()

    # Inputs

    def on_map(self, msg):
        with self.lock:
            self.grid = msg
            self.map_count += 1
            loaded = self.mapping
        if loaded and os.path.exists(self.slam_params):
            # SLAM has loaded the map: a restart must not load it again at that pose
            try:
                os.remove(self.slam_params)
            except OSError:
                pass

    def on_costmap(self, raw):
        """Nav2's global costmap (on the tap's thread, while auto map runs)."""
        self.costmap = deserialize_message(raw, OccupancyGrid)

    def on_brain(self, msg):
        if msg.certainty != self.certainty:
            self.certainty = msg.certainty
            self.publish_state()

    def on_lifted(self, msg):
        self.lifted = msg.data
        if msg.data and self.explore['state'] == 'running':
            self.explore_stop.set()

    # Supervisor

    def supervisorctl(self, *args, timeout=90):
        try:
            out = subprocess.run(['supervisorctl', *args], capture_output=True, text=True,
                                 timeout=timeout)
            return out.stdout
        except (OSError, subprocess.SubprocessError) as e:
            self.get_logger().error(f'supervisorctl {" ".join(args)}: {e}')
            return ''

    def running(self, *programs):
        out = self.supervisorctl('status', *programs, timeout=20)
        return {line.split()[0] for line in out.splitlines()
                if len(line.split()) > 1 and line.split()[1] in ('RUNNING', 'STARTING')}

    def watch(self):
        """Follow rainbow_slam: running means mapping, whoever started or stopped it."""
        while rclpy.ok():
            time.sleep(3.0)
            if self.work.locked():
                continue
            slam = self.slam_program in self.running(self.slam_program)
            if self.work.locked() or slam == self.mapping:
                continue
            with self.lock:
                self.mapping = slam
                self.map_count = 0
            if slam:
                if not self.session:
                    self.save_session({'kind': 'new', 'base': '', 'started': time.time()})
                self.tell(f'{self.slam_program} is running: mapping '
                          f'({self.session.get("kind")} map)')
            else:
                self.explore_stop.set()
                self.end_session()
                self.tell(f'Mapping ended: {self.slam_program} stopped (the map was not '
                          'saved)', bad=True)
                self.stop_tf()

    # Where the robot is

    def start_tf(self):
        with self.lock:
            if self.tf_listener is None:
                self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
                self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)

    def stop_tf(self):
        with self.lock:
            if self.tf_listener is not None:
                self.tf_listener.unregister()
                self.tf_listener = None
                self.tf_buffer = None

    def pose(self, wait=3.0):
        """(x, y, yaw) of the robot in the map, or None (TF while mapping or asked)."""
        self.start_tf()
        deadline = time.monotonic() + wait
        while True:
            buf = self.tf_buffer
            if buf is not None:
                try:
                    t = buf.lookup_transform(self.map_frame, self.base_frame, Time())
                    return (t.transform.translation.x, t.transform.translation.y,
                            yaw_of(t.transform.rotation))
                except TransformException:
                    pass
            if time.monotonic() > deadline:
                return None
            time.sleep(0.2)

    # Commands

    def on_command(self, request, response):
        cmd = request.command.strip()
        try:
            text = self.command(cmd, request.name.strip(), request.new_name.strip())
            response.success, response.message = True, text
        except (ValueError, OSError) as e:
            response.success, response.message = False, str(e)
        self.get_logger().info(f'{cmd} {request.name} {request.new_name}: '
                               f'{response.message}')
        return response

    def command(self, cmd, name, new_name):
        if cmd == 'explore':
            return self.start_explore()
        if cmd == 'explore_stop':
            self.explore_stop.set()
            return 'stopping auto map'
        if self.work.locked():
            raise ValueError(f'busy: {self.busy or "a step is running"}')
        if cmd == 'start':
            return self.start(name)
        if cmd == 'save':
            return self.save(name)
        if cmd == 'discard':
            if not self.mapping:
                raise ValueError('not mapping')
            self.background(self.finish, None)
            return 'stopping mapping without saving'
        if self.mapping:
            raise ValueError('not while mapping: save or discard the map first')
        if cmd == 'use':
            if not self.store.exists(name):
                raise ValueError(f'there is no map {name}')
            if name == self.store.active():
                raise ValueError(f'{name} is in use already')
            self.background(self.use, name)
            return f'switching to {name}'
        if cmd == 'rename':
            was_active = self.store.active() == name
            new = self.store.rename(name, new_name)
            if was_active:
                self.background(self.restart_localization, f'Renamed {name} to {new}')
            else:
                self.publish_state()
            return f'renamed {name} to {new}'
        if cmd == 'delete':
            self.store.delete(name)
            self.publish_state()
            return f'deleted {name}'
        raise ValueError(f'unknown command {cmd}')

    def background(self, fn, *args):
        """Run a long step on a thread, one at a time; failures go to the notice."""
        if not self.work.acquire(blocking=False):
            raise ValueError(f'busy: {self.busy or "a step is running"}')

        def run():
            try:
                fn(*args)
            except Exception as e:  # noqa: B902 - reported on the page
                self.tell(f'{e}', bad=True)
            finally:
                self.set_busy('')
                self.work.release()
        threading.Thread(target=run, daemon=True).start()

    def interaction(self, what):
        self.interaction_pub.publish(String(data=f'mapper {what}'))

    # Mapping

    def start(self, name):
        if self.mapping:
            raise ValueError('mapping already')
        if self.lifted:
            raise ValueError('put me on the floor first')
        if name:
            if name != self.store.active():
                raise ValueError(f'only the map in use can be continued: use {name} first')
            if not self.store.can_continue(name):
                raise ValueError(f'{name} has no pose graph to go on from (only maps made '
                                 'with SLAM have one)')
            if not self.sure():
                raise ValueError('I must be sure where I am on the map to go on mapping it '
                                 f'(I am {self.certainty or "not told by the brain"})')
        self.background(self.start_slam, name)
        return f'continuing {name}' if name else 'starting a new map'

    def start_slam(self, base):
        self.set_busy('Starting SLAM')
        self.interaction('start')
        if base:
            pose = self.pose()
            if pose is None:
                raise ValueError('no position on the map: cannot continue it')
            params = {'slam_toolbox': {'ros__parameters': {
                'map_file_name': self.store.path(base, ''),
                'map_start_pose': [round(v, 4) for v in pose]}}}
            os.makedirs(self.store.root, exist_ok=True)
            with open(self.slam_params, 'w') as f:
                yaml.safe_dump(params, f)
        elif os.path.exists(self.slam_params):
            os.remove(self.slam_params)
        self.save_session({'kind': 'continue' if base else 'new', 'base': base,
                           'started': time.time()})
        self.supervisorctl('stop', self.loc_program)
        with self.lock:
            self.map_count = 0
            self.grid = None
        self.supervisorctl('start', self.slam_program)
        if self.slam_program not in self.running(self.slam_program):
            self.end_session()
            self.supervisorctl('start', self.loc_program)
            raise ValueError(f'{self.slam_program} did not start: back on the saved map')
        with self.lock:
            self.mapping = True
        self.tell(f'Mapping: continuing {base}' if base else
                  'Mapping a new map: drive around, then save it with a name')

    def save(self, name):
        if not self.mapping:
            raise ValueError('not mapping')
        name = clean_name(name)
        base = self.session.get('base', '')
        if self.store.exists(name) and name != base:
            raise ValueError(f'a map called {name} exists already: choose another name '
                             '(or delete that map first)')
        if self.grid is None or self.map_count == 0:
            raise ValueError('SLAM has no map yet')
        self.background(self.save_map, name, base)
        return f'saving {name}'

    def save_map(self, name, base):
        self.set_busy(f'Saving {name}')
        self.stop_exploring()
        tmp = os.path.join(self.store.root, f'.tmp-{name}')
        graph = False
        if self.serialize_client.wait_for_service(timeout_sec=5.0):
            future = self.serialize_client.call_async(SerializePoseGraph.Request(filename=tmp))
            res = self.wait(future, 120.0)
            graph = res is not None and res.result == 0 and os.path.exists(tmp + '.posegraph')
        if not graph:
            self.get_logger().warning('pose graph not saved: this map cannot be continued')
            for ext in ('.posegraph', '.data'):
                if os.path.exists(tmp + ext):
                    os.remove(tmp + ext)
        grid = self.grid
        info = grid.info
        o = info.origin
        self.store.write_grid(tmp, grid.data, info.width, info.height, info.resolution,
                              (o.position.x, o.position.y, yaw_of(o.orientation)))
        pose = self.pose()
        self.store.install(tmp, name)
        if base and name != base:
            self.store.copy_extras(base, name)
        if pose is not None:
            self.store.save_pose(name, *pose)
        else:
            self.store.forget_pose(name)
        what = 'updated' if name == base else 'saved'
        self.finish(name, f'Map {name} {what}' + ('' if graph else
                                                  ' (without its pose graph)'))

    def finish(self, name, text=''):
        """End mapping: localization on map name (None: the active map, unsaved)."""
        self.set_busy('Back to localization')
        self.stop_exploring()
        session = dict(self.session)
        if name is None:
            base = session.get('base')
            pose = self.pose(1.0) if base else None
            if pose is not None:
                self.store.save_pose(base, *pose)       # the same map frame
            else:
                # a new map's frame is not the active map's: where on it is unknown
                self.store.forget_pose(self.store.active())
        self.supervisorctl('stop', self.slam_program)
        with self.lock:
            self.mapping = False
        self.end_session()
        self.stop_tf()
        if name is not None:
            self.store.set_active(name)
        self.restart_localization(text or 'Mapping discarded: back on '
                                  f'{self.store.active()}')

    def use(self, name):
        self.set_busy(f'Switching to {name}')
        self.store.forget_pose(name)
        self.store.set_active(name)
        self.restart_localization(f'Using {name}: finding where I am on it')

    def restart_localization(self, text):
        """Localization and the brain on the active map (both read it at start)."""
        self.set_busy('Starting localization')
        # side by side: one after the other took ~17 s before the brain could look
        brain = threading.Thread(target=self.supervisorctl,
                                 args=('restart', self.brain_program), daemon=True)
        brain.start()
        self.supervisorctl('stop', self.loc_program)
        self.supervisorctl('start', self.loc_program)
        brain.join(timeout=90.0)
        self.tell(text)

    # Auto map

    def start_explore(self):
        if not self.mapping or self.work.locked():
            raise ValueError('auto map works while mapping: start mapping first')
        if self.explore_thread is not None and self.explore_thread.is_alive():
            raise ValueError('auto map is running already')
        if self.lifted:
            raise ValueError('put me on the floor first')
        if not self.nav.server_is_ready():
            raise ValueError('navigation is not running')
        self.explore_stop.clear()
        self.explore_thread = threading.Thread(target=self.explore_loop, daemon=True)
        self.explore_thread.start()
        return 'auto map started'

    def stop_exploring(self):
        thread = self.explore_thread
        if thread is not None and thread.is_alive():
            self.explore_stop.set()
            thread.join(timeout=15.0)

    def set_explore(self, state, text, **extra):
        with self.lock:
            self.explore.update(state=state, text=text, **extra)
        self.publish_state()

    def explore_loop(self):
        started = time.monotonic()
        self.set_explore('running', 'Looking for unexplored edges', goals=0,
                         started=time.time())
        self.get_logger().info('auto map: started')
        self.costmap = None
        self.costmap_tap.want('explore', True)
        # spots not to go for: reached with the edge still there (for good), and spots
        # that failed (Nav2 failed there, or no path from where the robot was): looked
        # at again before "done"; no-path ones also whenever the robot has moved
        reached_spots, failed, nopath = [], [], []
        failures, reached, nudges, kicks, escapes, looks = 0, 0, 0, 0, 0, 0
        edge_visits = []        # [x, y, trips] of each edge gone for (its middle)
        waited = time.monotonic()
        state, text = 'failed', ''
        try:
            while True:
                if self.explore_stop.is_set() or not self.mapping:
                    raise StopExplore('Stopped')
                if self.lifted:
                    raise StopExplore('Stopped: I was picked up')
                if time.monotonic() - started > self.explore_max:
                    state, text = 'done', (f'Time is up ({self.explore_max / 60:.0f} min): '
                                           'save the map, or start auto map again')
                    break
                self.interaction('auto map')
                grid, pose = self.grid, self.pose()
                if grid is None or pose is None:
                    if time.monotonic() - waited < self.map_wait:
                        self.set_explore('running', "Waiting for SLAM's first map",
                                         goals=reached)
                        time.sleep(1.0)
                        continue
                    state, text = 'failed', 'No map or no position from SLAM'
                    break
                info = grid.info
                cost = self.costmap
                blocked = None if cost is None else frontiers.costmap_blocked(
                    cost.data, cost.info.width, cost.info.height, cost.info.resolution,
                    (cost.info.origin.position.x, cost.info.origin.position.y), self.max_cost)
                goals, summary = frontiers.plan(
                    grid.data, info.width, info.height, info.resolution,
                    (info.origin.position.x, info.origin.position.y), pose[:2],
                    passage_m=self.passage, turn_m=self.turn_room,
                    min_frontier_m=self.min_frontier, reach_m=self.reach,
                    avoid=reached_spots + failed + nopath, blocked=blocked,
                    avoid_edges=[(x, y) for x, y, n in edge_visits if n >= self.edge_tries])
                # no path for Nav2 (the ToF's obstacles, a closed gap): skipped in seconds
                planned, tries, boxed, stuck_in = [], goals[:self.plan_tries], 0, False
                for g in tries:
                    path, code, msg = self.plan_path(g)
                    if path is not None:
                        planned = [g]
                        break
                    if self.start_blocked(code, msg):
                        # the robot stands in an obstacle's padding (by a wall): no plan
                        # to anywhere; the spot is fine (2026-12-19: the next spot in the
                        # room was dropped so, and it left for the far side of the house)
                        stuck_in = True
                        tries = tries[:tries.index(g)]
                        break
                    nopath.append((g['x'], g['y']))
                    boxed += code == ComputePathToPose.Result.NO_VALID_PATH
                    self.get_logger().info(f'auto map: no path to x {g["x"]:.2f} y '
                                           f'{g["y"]:.2f}: skipped (code {code})')
                if stuck_in and not planned:
                    if escapes < self.max_escapes:
                        escapes += 1
                        self.set_explore('running', 'Too close to something: moving out',
                                         goals=reached)
                        ok, why = self.kick(grid, pose)
                        self.get_logger().info('auto map: standing in the padding of an obstacle:'
                                               f' escape {escapes}: {why}')
                        self.clear_costmap()
                        self.fresh_map()
                        continue
                    stuck_in = False    # no escapes left: as before, the spots are skipped
                    nopath.append((goals[len(tries)]['x'], goals[len(tries)]['y']))
                if goals and not planned:
                    if len(tries) >= 2 and boxed == len(tries) and escapes < self.max_escapes:
                        # no way to any of them: the robot is boxed in on the costmap
                        # (ghosts, a chair's legs); move out, then try them again
                        escapes += 1
                        del nopath[-len(tries):]
                        self.set_explore('running', 'Boxed in: moving out a little',
                                         goals=reached)
                        ok, why = self.kick(grid, pose)
                        self.get_logger().info(f'auto map: no path to any of {len(tries)} '
                                               f'goals: boxed in, escape {escapes}: {why}')
                        self.clear_costmap()
                        time.sleep(2.0)
                    continue            # those are avoided now: look again
                goals = planned or goals
                if not goals and summary['nudge'] is not None and nudges < self.max_nudges:
                    # nothing in reach yet (a new map round a robot at rest): a short move
                    # to see more, then look again
                    nudges += 1
                    goal = summary['nudge']
                    self.get_logger().info(f'auto map: no edge in reach: nudge {nudges} to x '
                                           f'{goal["x"]:.2f} y {goal["y"]:.2f} '
                                           f'({goal["distance"]:.1f} m)')
                    self.set_explore('running', 'Nothing to explore in reach yet: moving a '
                                     'little to see more', goals=reached)
                    if self.has_path(goal)[0]:
                        self.drive_to(goal, check_frontier=False)
                    reached_spots.append((goal['x'], goal['y']))    # not back and forth
                    continue
                if not goals and kicks < self.kicks and (
                        summary['why'] or summary['nudge'] is None):
                    # nothing to go for yet (a new map's first scrap, or a cramped start):
                    # a little way where it is most open
                    kicks += 1
                    self.set_explore('running', 'Moving a little to start the map',
                                     goals=reached)
                    ok, why = self.kick(grid, pose)
                    self.get_logger().info(f'auto map: kick {kicks} ({self.kick_m:.1f} m): {why}')
                    time.sleep(2.0)             # SLAM adds the new scan
                    continue
                if not goals and (failed or nopath) and looks < self.second_looks:
                    looks += 1
                    self.get_logger().info(f'auto map: second look ({looks}) at '
                                           f'{len(failed) + len(nopath)} spots that failed')
                    failed.clear()
                    nopath.clear()
                    self.clear_costmap()
                    time.sleep(1.0)
                    continue
                if not goals:
                    state = 'done'
                    text = summary['why'] or 'Explored everything I can reach'
                    if summary['blocked']:
                        text += (f' ({summary["blocked"]} unexplored edges left behind gaps '
                                 f'under {self.passage * 100:.0f} cm or tried already)')
                    break
                goal = goals[0]
                if goal['distance'] > 2.0:
                    # a long trip: why the edges near the robot were left
                    near = [e for e in summary['skipped']
                            if math.hypot(e['x'] - pose[0], e['y'] - pose[1]) <= 3.0]
                    if near:
                        self.get_logger().info('auto map: near edges left: ' + ', '.join(
                            f'({e["x"]:.1f}, {e["y"]:.1f}) {e["size_m"]:.1f} m {e["why"]}'
                            for e in near))
                self.get_logger().info(
                    f'auto map: goal x {goal["x"]:.2f} y {goal["y"]:.2f} ({goal["distance"]:.1f}'
                    f' m away, edge {goal["size_m"]:.1f} m; {len(goals)} edges, '
                    f'{summary["blocked"]} out of reach)')
                self.set_explore('running', f'Driving to an unexplored edge {goal["distance"]:.1f}'
                                 f' m away ({len(goals)} to go)', goals=reached)
                ok, why, code = self.drive_to(goal)
                if not ok and code == 0 and why.startswith('no closer'):
                    # Nav2's controller turns the short way only: with that side blocked
                    # (a wall at the corner) it gave up (2026-12-19). Turn towards the path
                    # ourselves, the other way round first, then try the goal once more
                    turned, how = self.turn_toward(goal)
                    self.get_logger().info(f'auto map: no progress: {how}')
                    if turned:
                        ok, why, code = self.drive_to(goal)
                self.fresh_map()
                if code != ComputePathToPose.Result.GOAL_OCCUPIED:
                    for v in edge_visits:
                        if math.hypot(v[0] - goal['cx'], v[1] - goal['cy']) <= 0.75:
                            v[0], v[1], v[2] = goal['cx'], goal['cy'], v[2] + 1
                            break
                    else:
                        edge_visits.append([goal['cx'], goal['cy'], 1])
                if ok:
                    reached += 1
                    failures = 0
                    nudges = 0
                    nopath.clear()      # from here, paths may well be there
                    if why == 'reached' and self.frontier_left(goal):
                        reached_spots.append((goal['x'], goal['y']))   # it cannot see it
                elif code == ComputePathToPose.Result.GOAL_OCCUPIED:
                    # the spot became an obstacle on the costmap since it was picked: a
                    # poor pick, not a failed drive (two of the three that ended a run)
                    failed.append((goal['x'], goal['y']))
                    self.get_logger().info(f'auto map: goal failed ({why}): not counted')
                else:
                    failures += 1
                    failed.append((goal['x'], goal['y']))
                    self.get_logger().info(f'auto map: goal failed ({why})')
                    if failures >= self.max_failures:
                        state, text = 'failed', (f'Gave up after {failures} goals in a row '
                                                 f'failed: {why}')
                        break
        except StopExplore as e:
            state, text = 'stopped', str(e)
        except Exception as e:  # noqa: B902 - reported on the page
            state, text = 'failed', f'Auto map failed: {e}'
            self.get_logger().error(text)
        self.costmap_tap.want('explore', False)
        self.set_explore(state, text, goals=reached)
        self.get_logger().info(f'auto map: {state}: {text}')
        self.tell(f'Auto map: {text}', bad=state == 'failed')

    def turn_toward(self, goal):
        """Turn in place to face the path to goal, the long way first; (turned, why)."""
        pose = self.pose()
        path, code, msg = self.plan_path(goal)
        if pose is None or not path:
            return False, f'no path to turn to (code {code})'
        ahead = next((p.pose.position for p in path
                      if math.hypot(p.pose.position.x - pose[0],
                                    p.pose.position.y - pose[1]) >= 0.3),
                     path[-1].pose.position)
        want = math.atan2(ahead.y - pose[1], ahead.x - pose[0])
        turn = math.atan2(math.sin(want - pose[2]), math.cos(want - pose[2]))
        if abs(turn) < math.radians(25):
            return False, f'facing the path already ({math.degrees(turn):+.0f} deg)'
        tried = []
        for long_way in (True, False):
            yaw = turn - math.copysign(2.0 * math.pi, turn) if long_way else turn
            goal_msg = Spin.Goal(target_yaw=float(yaw))
            goal_msg.time_allowance.sec = int(abs(yaw) / 0.4) + 5
            ok, why = self.behavior(self.spin, goal_msg, 'spin')
            if ok:
                return True, f'turned {math.degrees(yaw):+.0f} deg to the path'
            tried.append(f'{math.degrees(yaw):+.0f} deg: {why}')
            pose = self.pose() or pose      # after a partial turn: the short way from here
            turn = math.atan2(math.sin(want - pose[2]), math.cos(want - pose[2]))
        return False, 'could not turn: ' + '; '.join(tried)

    def fresh_map(self, timeout=4.0):
        """Wait for a /map drawn after now (SLAM redraws ~1 s, slower on a big map).

        Planned on the map from before it arrived, the edge it came for was still there:
        the spot was marked "cannot see it from here" and, the others by it tried, it
        left a room half done for the far side of the house (2026-12-19).
        """
        with self.lock:
            count = self.map_count
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not self.explore_stop.is_set():
            time.sleep(0.2)
            with self.lock:
                if self.map_count >= count + 2:     # the first may have been drawn before
                    return

    def frontier_left(self, goal):
        grid = self.grid
        if grid is None:
            return False
        i = grid.info
        return frontiers.frontier_near(
            grid.data, i.width, i.height, i.resolution,
            (i.origin.position.x, i.origin.position.y), (goal['x'], goal['y']),
            self.reach + 0.2, self.min_frontier)

    def kick(self, grid, pose):
        """Drive kick_m where the map is most open (turning there first); (ok, why).

        Straight ahead alone failed at once when it started facing an obstacle
        (2026-12-12): the directions with room for kick_m are tried best first; when it
        can turn to none of them, it backs up 10 cm (lidar-checked) for the next kick.
        """
        i = grid.info
        cost = self.costmap
        blocked = None if cost is None else frontiers.costmap_blocked(
            cost.data, cost.info.width, cost.info.height, cost.info.resolution,
            (cost.info.origin.position.x, cost.info.origin.position.y), self.max_cost)
        headings = frontiers.open_headings(
            grid.data, i.width, i.height, i.resolution,
            (i.origin.position.x, i.origin.position.y), pose[:2], blocked=blocked)
        headings = [h for h in headings if h[1] >= self.kick_m + 0.1][:self.kick_tries]
        if not headings:
            headings = [(pose[2], 0.0)]         # the map shows no room: ahead, as before
        tried, turned = [], False
        for yaw, room in headings:
            turn = math.atan2(math.sin(yaw - pose[2]), math.cos(yaw - pose[2]))
            where = f'{math.degrees(turn):+.0f} deg'
            if abs(turn) > math.radians(20):
                goal = Spin.Goal(target_yaw=float(turn))
                goal.time_allowance.sec = 15
                ok, why = self.behavior(self.spin, goal, 'spin')
                if not ok:
                    tried.append(f'{where}: turn {why}')
                    continue
                turned = True
                pose = self.pose() or (pose[0], pose[1], yaw)
            goal = DriveOnHeading.Goal(speed=0.1)
            goal.target.x = float(self.kick_m)
            goal.time_allowance.sec = int(self.kick_m / 0.1) + 8
            ok, why = self.behavior(self.drive, goal, 'drive_on_heading')
            if ok:
                return True, f'done at {where} ({room:.1f} m open)'
            tried.append(f'{where}: {why}')
            pose = self.pose() or pose
        if not turned:
            # nose against something, no room to turn: back off a little, as Nav2's
            # recovery does (10 cm at 5 cm/s, costmap-checked)
            goal = BackUp.Goal(speed=0.05)
            goal.target.x = 0.10
            goal.time_allowance.sec = 10
            ok, why = self.behavior(self.backup, goal, 'backup')
            tried.append(f'backed up 10 cm: {why}' if ok else f'back up: {why}')
        return False, '; '.join(tried)

    def behavior(self, client, goal, name):
        """Run one of Nav2's behaviors to the end; (ok, why)."""
        if not client.server_is_ready():
            return False, f'{name} is not running'
        request = client.action_type.Impl.SendGoalService.Request()
        request.goal_id = UUID(uuid=list(uuid.uuid4().bytes))
        request.goal = goal
        res = self.wait(client.send.call_async(request), 5.0)
        if res is None or not res.accepted:
            return False, 'refused'
        handle = GoalHandle(client, request.goal_id, True)
        result = handle.get_result_async()
        deadline = time.monotonic() + goal.time_allowance.sec + 5
        while not result.done():
            if self.explore_stop.is_set() or self.lifted or time.monotonic() > deadline:
                handle.cancel_goal_async()
                self.wait(result, 3.0)
                if self.explore_stop.is_set():
                    raise StopExplore('Stopped')
                if self.lifted:
                    raise StopExplore('Stopped: I was picked up')
                return False, 'too slow'
            time.sleep(0.1)
        response = result.result()
        if response.status == GoalStatus.STATUS_SUCCEEDED:
            return True, 'done'
        if response.status == GoalStatus.STATUS_CANCELED:
            raise StopExplore('Stopped: the move was cancelled (STOP)')
        r = response.result
        return False, describe_nav2_error(r.error_code, r.error_msg)

    def clear_costmap(self):
        """Clear Nav2's global costmap (the ToF's ghosts); no wait for the answer."""
        if self.clear_global.service_is_ready():
            self.clear_global.call_async(ClearEntireCostmap.Request())

    def has_path(self, goal):
        """(found, error code): Nav2's planner finds a path (found when it cannot be asked)."""
        path, code, _ = self.plan_path(goal)
        return path is not None, code

    @staticmethod
    def start_blocked(code, msg):
        """Whether a planner failure is the robot's spot (in an obstacle or its padding)."""
        return (code == ComputePathToPose.Result.START_OCCUPIED
                or 'start or goal pose are an obstacle' in msg)

    def plan_path(self, goal):
        """(path poses or None, error code, error message) from Nav2's planner.

        [] (found, no poses known) when the planner cannot be asked.
        """
        if not self.planner.server_is_ready():
            return [], 0, ''
        msg = ComputePathToPose.Goal(use_start=False)
        msg.goal.header.frame_id = self.map_frame
        msg.goal.header.stamp = self.get_clock().now().to_msg()
        msg.goal.pose.position.x, msg.goal.pose.position.y = goal['x'], goal['y']
        msg.goal.pose.orientation.z = math.sin(goal['yaw'] / 2.0)
        msg.goal.pose.orientation.w = math.cos(goal['yaw'] / 2.0)
        request = ComputePathToPose.Impl.SendGoalService.Request()
        request.goal_id = UUID(uuid=list(uuid.uuid4().bytes))
        request.goal = msg
        res = self.wait(self.planner.send.call_async(request), 5.0)
        if res is None or not res.accepted:
            return [], 0, ''            # no answer: let Nav2 itself try
        handle = GoalHandle(self.planner, request.goal_id, True)
        response = self.wait(handle.get_result_async(), 10.0)
        if response is None:
            handle.cancel_goal_async()
            return [], 0, ''
        r = response.result
        if response.status == GoalStatus.STATUS_SUCCEEDED and len(r.path.poses) > 0:
            return list(r.path.poses), 0, ''
        return None, int(r.error_code), r.error_msg

    def wait(self, future, timeout):
        deadline = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > deadline:
                return None
            time.sleep(0.05)
        return future.result()

    def drive_to(self, goal, check_frontier=True):
        """Nav2 to the goal; (ok, why, Nav2's error code or 0).

        Raises StopExplore when someone else stopped it.
        """
        msg = NavigateToPose.Goal()
        msg.pose.header.frame_id = self.map_frame
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = goal['x'], goal['y']
        msg.pose.pose.orientation.z = math.sin(goal['yaw'] / 2.0)
        msg.pose.pose.orientation.w = math.cos(goal['yaw'] / 2.0)
        msg.behavior_tree = self.explore_bt
        request = NavigateToPose.Impl.SendGoalService.Request()
        request.goal_id = UUID(uuid=list(uuid.uuid4().bytes))
        request.goal = msg
        if not self.nav.server_is_ready():
            raise StopExplore('Stopped: navigation is not running')
        res = self.wait(self.nav.send.call_async(request), 10.0)
        if res is None or not res.accepted:
            return False, 'navigation refused the goal', 0
        handle = GoalHandle(self.nav, request.goal_id, True)
        result = handle.get_result_async()
        started = last_check = best_at = time.monotonic()
        best = goal['distance'] + 1.0   # the closest to the goal so far (m)
        ours = ''               # why we cancelled it ourselves
        while not result.done():
            time.sleep(0.2)
            now = time.monotonic()
            if not ours:
                if self.explore_stop.is_set() or not self.mapping:
                    ours = 'stop'
                elif self.lifted:
                    ours = 'lifted'
                elif now - started > self.goal_timeout:
                    ours = 'timeout'
                elif now - last_check > 2.0:
                    last_check = now
                    self.interaction('auto map')
                    if check_frontier and not self.frontier_left(goal):
                        ours = 'mapped'
                    pose = self.pose(0.5)
                    if pose is not None:
                        d = math.hypot(goal['x'] - pose[0], goal['y'] - pose[1])
                        if d < best - self.progress_m:
                            best, best_at = d, now
                        elif now - best_at > self.no_progress:
                            ours = 'stuck'
                if ours:
                    handle.cancel_goal_async()
            elif now - started > self.goal_timeout + 15.0:
                break
        response = result.result() if result.done() else None
        status = response.status if response is not None else GoalStatus.STATUS_UNKNOWN
        if ours == 'stop':
            raise StopExplore('Stopped')
        if ours == 'lifted':
            raise StopExplore('Stopped: I was picked up')
        if ours == 'mapped':
            return True, 'mapped on the way', 0
        if ours == 'timeout':
            return False, f'not there after {self.goal_timeout:.0f} s', 0
        if ours == 'stuck':
            return False, f'no closer in {self.no_progress:.0f} s', 0
        if status == GoalStatus.STATUS_SUCCEEDED:
            return True, 'reached', 0
        if status == GoalStatus.STATUS_CANCELED:
            raise StopExplore('Stopped: the goal was cancelled (STOP)')
        r = response.result if response is not None else None
        if r is None:
            return False, 'no answer from navigation', 0
        return False, describe_nav2_error(r.error_code, r.error_msg), int(r.error_code)


def main(args=None):
    rclpy.init(args=args)
    node = Mapper()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.explore_stop.set()
        node.costmap_tap.destroy()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
