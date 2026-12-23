"""Puts the robot to sleep after a while without interaction, and wakes it again.

Two levels below fully on:
  idle   (lidar_power, rest_delay_s 30 s): lidar and ToF off while nothing moves
         or asks for them; this node keeps the rest on.
  asleep (this node, after sleep_after_s without interaction): Nav2's program
         (rainbow_navigation) and the Hailo's face recognition program (camera,
         faces, objects) stopped. Voice, base, localization, brain and the web
         page stay on. Nav2 is stopped, not paused: a paused Nav2 keeps its ~12
         TF listeners decoding /tf (~37% of a core at rest, 2026-11-29).

Interaction (keeps it awake, wakes it from sleep):
  - /sensors/active true (lidar_power: motion, goals, pose estimates, mapping,
    a move asking for the lidar);
  - /voice/wake (wake word) and /voice/utterance (anything said after it);
  - /power/interaction (std_msgs/String, the source): the web page on its
    commands and while it shows the camera, the brain on the agent's skills.
Waking starts Nav2 again and waits until it is active (bt_navigator; ~10 s)
before "awake", and starts the Hailo program meanwhile (~4 s to its first
detections). A /goal_pose that arrives while asleep or waking (Nav2 is not
there then) is sent again once awake. The brain waits for /power/state "awake"
before a move or a photo.

What it turned off is written to <state_dir>/asleep, so a restart of this node
while asleep wakes the robot properly. While asleep it checks every
check_period_s that Nav2 and the Hailo program are still off (a restart of
either turns them on again) and turns them off again.

Publishes: /power/state (std_msgs/String, latched): awake, sleeping, asleep, waking.
Service:   /power/sleep (std_srvs/Trigger): sleep now, without waiting for
           sleep_after_s (any interaction still wakes it, the page's camera view too).

Parameters:
  sleep_after_s      300.0
  nav2_program       'rainbow_navigation'  (supervisor program)
  nav2_probe_node    'bt_navigator'  (active once Nav2 is up)
  nav2_start_timeout_s 90.0
  hailo_program      'face_recognition'
  check_period_s     30.0
  state_dir          '/data/rainbow/power'
"""

import os
from pathlib import Path
import subprocess
import threading
import time

from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from rainbow_interfaces.msg import Utterance
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger


def read(path):
    try:
        with open(path, 'rb') as f:
            return f.read().replace(b'\0', b' ').decode(errors='replace')
    except OSError:
        return ''


def hailo_supervisor_socket(proc='/proc'):
    """Find the Hailo container's supervisor socket (this container shares the host PIDs)."""
    try:
        own_root = os.stat('/').st_ino
    except OSError:
        return None
    for name in os.listdir(proc):
        if not name.isdigit() or 'supervisord' not in read(f'{proc}/{name}/cmdline'):
            continue
        try:
            root_ino = os.stat(f'{proc}/{name}/root/').st_ino
        except OSError:
            continue
        sock = f'{proc}/{name}/root/run/supervisor.sock'
        # inode 2 is the host's own root
        if root_ino not in (own_root, 2) and os.path.exists(sock):
            return sock
    return None


def should_sleep(now, last_interaction, sleep_after):
    """Whether it is time to sleep."""
    return now - last_interaction >= sleep_after


class PowerManager(Node):
    """Sleeps and wakes Nav2 and the Hailo."""

    def __init__(self):
        super().__init__('power_manager')
        self.sleep_after = self.declare_parameter('sleep_after_s', 300.0).value
        self.nav2_program = self.declare_parameter('nav2_program', 'rainbow_navigation').value
        probe = self.declare_parameter('nav2_probe_node', 'bt_navigator').value
        self.nav2_start_timeout = self.declare_parameter('nav2_start_timeout_s', 90.0).value
        self.hailo_program = self.declare_parameter('hailo_program', 'face_recognition').value
        self.check_period = self.declare_parameter('check_period_s', 30.0).value
        self.marker = Path(self.declare_parameter('state_dir', '/data/rainbow/power').value,
                           'asleep')

        self.probe_client = self.create_client(GetState, f'/{probe}/get_state')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.state_pub = self.create_publisher(String, '/power/state', latched)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.create_subscription(Bool, '/sensors/active', self.on_sensors, latched)
        self.create_subscription(Empty, '/voice/wake', lambda _m: self.touch('wake word'), 10)
        self.create_subscription(Utterance, '/voice/utterance',
                                 lambda _m: self.touch('voice'), 10)
        self.create_subscription(String, '/power/interaction',
                                 lambda m: self.touch(m.data or 'interaction'), 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 10)
        self.create_service(Trigger, '/power/sleep', self.on_sleep_request)

        self.lock = threading.Lock()
        self.last_interaction = time.monotonic()
        self.last_source = 'start'
        self.sensors_active = False
        self.pending_goal = None
        self.state = None
        self.slept_at = 0.0
        self.turned_off = set()     # what this node turned off: 'nav2', 'hailo'
        self.sleep_requested = False
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    # ---- inputs ---------------------------------------------------------------

    def touch(self, source):
        with self.lock:
            self.last_interaction = time.monotonic()
            self.last_source = source

    def on_sensors(self, msg):
        with self.lock:
            self.sensors_active = msg.data
        if msg.data:
            self.touch('activity')

    def on_sleep_request(self, _request, response):
        with self.lock:
            state = self.state
            if state == 'awake':
                self.sleep_requested = True
        response.success = state == 'awake'
        response.message = 'going to sleep' if response.success else f'not awake ({state})'
        return response

    def on_goal(self, msg):
        with self.lock:
            if self.state != 'awake':
                self.pending_goal = msg   # Nav2 is stopped: send it again once awake
        self.touch('goal')

    # ---- state ----------------------------------------------------------------

    def set_state(self, state):
        with self.lock:
            self.state = state
        self.state_pub.publish(String(data=state))
        self.get_logger().info(f'power: {state}')

    def run(self):
        """Worker thread: the service calls and supervisorctl block, the executor does not."""
        time.sleep(2.0)     # let the latched /sensors/active arrive
        if self.marker.exists():
            self.turned_off = set(read(self.marker).split())
            self.get_logger().info(f'was asleep before a restart ({", ".join(self.turned_off)}'
                                   f' off): waking')
            self.wake()
        self.set_state('awake')
        next_check = 0.0
        while rclpy.ok():
            time.sleep(0.5)
            now = time.monotonic()
            with self.lock:
                state, last, source = self.state, self.last_interaction, self.last_source
                active = self.sensors_active
                requested, self.sleep_requested = self.sleep_requested, False
            if active and not requested:
                self.touch('activity')
                last = time.monotonic()
            if state == 'awake' and (requested or should_sleep(now, last, self.sleep_after)):
                if requested:
                    self.get_logger().info('sleep requested (/power/sleep)')
                self.go_to_sleep()
                next_check = time.monotonic() + self.check_period
            elif state == 'asleep' and last > self.slept_at:
                self.get_logger().info(f'woken by {source}')
                self.wake()
                self.set_state('awake')
                self.send_pending_goal()
            elif state == 'asleep' and now >= next_check:
                next_check = now + self.check_period
                self.keep_asleep()

    def go_to_sleep(self):
        self.set_state('sleeping')
        # Only what is on now: what was off before (by hand) stays off on waking
        self.turned_off = set()
        if self.program(self.nav2_program, 'status') in ('RUNNING', 'STARTING'):
            self.turned_off.add('nav2')
        if self.hailo('status') == 'RUNNING':
            self.turned_off.add('hailo')
        try:
            self.marker.parent.mkdir(parents=True, exist_ok=True)
            self.marker.write_text(' '.join(sorted(self.turned_off)) + '\n')
        except OSError as e:
            self.get_logger().warning(f'cannot write {self.marker}: {e}')
        if 'nav2' in self.turned_off:
            self.program(self.nav2_program, 'stop')
        if 'hailo' in self.turned_off:
            self.hailo('stop')
        self.slept_at = time.monotonic()
        self.set_state('asleep')

    def wake(self):
        self.set_state('waking')
        # Both together: the Hailo's ~4 s overlap Nav2's activation
        hailo = None
        if 'hailo' in self.turned_off:
            hailo = threading.Thread(target=self.hailo, args=('start',), daemon=True)
            hailo.start()
        if 'nav2' in self.turned_off:
            if self.program(self.nav2_program, 'status') not in ('RUNNING', 'STARTING'):
                self.program(self.nav2_program, 'start')
            self.wait_nav2_active()
        if hailo is not None:
            hailo.join()
        self.turned_off = set()
        try:
            self.marker.unlink()
        except OSError:
            pass

    def keep_asleep(self):
        """Turn off again what a restart turned on."""
        if 'nav2' in self.turned_off and \
                self.program(self.nav2_program, 'status') in ('RUNNING', 'STARTING'):
            self.get_logger().info('Nav2 running while asleep (started by hand?): stopping it')
            self.program(self.nav2_program, 'stop')
        if 'hailo' in self.turned_off and self.hailo('status') == 'RUNNING':
            self.get_logger().info('Hailo program running while asleep: stopping it')
            self.hailo('stop')

    def send_pending_goal(self):
        with self.lock:
            goal, self.pending_goal = self.pending_goal, None
        if goal is not None:
            self.get_logger().info('sending the goal that came while asleep')
            self.goal_pub.publish(goal)

    # ---- Nav2 -----------------------------------------------------------------

    def wait(self, future, timeout):
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.05)
        if not future.done():
            future.cancel()
            return None
        return future.result()

    def nav2_state(self):
        """bt_navigator's lifecycle state id, or None."""
        if not self.probe_client.wait_for_service(timeout_sec=2.0):
            return None
        result = self.wait(self.probe_client.call_async(GetState.Request()), 5.0)
        return result.current_state.id if result is not None else None

    def wait_nav2_active(self):
        """Wait until Nav2's servers are active (it was just started), up to the timeout."""
        started = time.monotonic()
        while time.monotonic() - started < self.nav2_start_timeout:
            if self.nav2_state() == State.PRIMARY_STATE_ACTIVE:
                self.get_logger().info(f'Nav2 active in {time.monotonic() - started:.1f} s')
                return True
            time.sleep(1.0)
        self.get_logger().warning(f'Nav2 not active after {self.nav2_start_timeout:.0f} s')
        return False

    def program(self, name, what):
        """Run supervisorctl start/stop/status on one of this container's programs.

        status returns its state (RUNNING, STOPPED, ...), or None.
        """
        try:
            out = subprocess.run(['supervisorctl', what, name], capture_output=True,
                                 text=True, timeout=60).stdout.strip()
        except (OSError, subprocess.SubprocessError) as e:
            self.get_logger().warning(f'{name} {what}: {e}')
            return None
        if what == 'status':
            parts = out.split()
            return parts[1] if len(parts) > 1 else None
        self.get_logger().info(out)
        return out

    # ---- Hailo ----------------------------------------------------------------

    def hailo(self, what):
        """Run supervisorctl start/stop/status on the Hailo program; status returns its state."""
        sock = hailo_supervisor_socket()
        if sock is None:
            self.get_logger().warning(f'Hailo {what}: its supervisor is not running',
                                      throttle_duration_sec=300.0)
            return None
        try:
            out = subprocess.run(['supervisorctl', '-s', f'unix://{sock}', what,
                                  self.hailo_program],
                                 capture_output=True, text=True, timeout=30).stdout.strip()
        except (OSError, subprocess.SubprocessError) as e:
            self.get_logger().warning(f'Hailo {what}: {e}')
            return None
        if what == 'status':
            parts = out.split()
            return parts[1] if len(parts) > 1 else None
        self.get_logger().info(f'Hailo: {out}')
        return out


def main():
    rclpy.init()
    node = PowerManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
