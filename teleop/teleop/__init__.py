from typing import Callable
from rclpy.node import Node
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode, WaypointClear
from mavros_msgs.msg import State, Waypoint, AttitudeTarget
import rclpy
import curses
import math
from rclpy.task import Future
from datetime import datetime
from geometry_msgs.msg import PoseStamped, Twist
from mavros_msgs.srv import WaypointPush
from sensor_msgs.msg import NavSatFix
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

sensor_qos = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=5
)

curses.set_escdelay(10)

MAX_DISPLAY_LOG = 21
TAKEOFF_HEIGHT = 5.0
SQUARE_SIDE = 20.0
DEG_PER_METER = 8.99e-6

logs: list[tuple[str, str]] = []

def emit_log(msg, severity = 'INFO'):
    global logs
    logs.append([f'{severity:<7} | {datetime.now()} | {msg}', severity])
    logs = logs[-MAX_DISPLAY_LOG:]

def quaternion_to_euler(w, x, y, z):
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x**2 + y**2))
    pitch = math.asin(2 * (w * y - z * x))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y**2 + z**2))
    return roll, pitch, yaw

class Teleop(Node):
    def __init__(self):
        super().__init__('Teleop')
        self.fcu_connected = False
        self.mode = 'STABILIZE'
        self.guided_status = False
        self.armed_status = False
        self.setting_guided = False
        self.arming = False
        self.taking_off = False
        self.landing = False
        self.flying = False
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.lat = 0.0
        self.long = 0.0
        self.alt = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.state_subscriber = self.create_subscription(State, '/mavros/state', self.state_callback, 20)
        self.set_mode_client = self.create_client(SetMode, '/mavros/set_mode')
        self.arming_client = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.takeoff_client = self.create_client(CommandTOL, '/mavros/cmd/takeoff')
        self.land_client = self.create_client(CommandTOL, '/mavros/cmd/land')
        self.velocity_publisher = self.create_publisher(Twist, '/mavros/setpoint_velocity/cmd_vel_unstamped', 20)
        self.attitude_publisher = self.create_publisher(AttitudeTarget, '/mavros/setpoint_raw/attitude', 20)
        self.local_position_subscriber = self.create_subscription(PoseStamped, '/mavros/local_position/pose', self.local_position_callback, sensor_qos)
        self.global_position_subscriber = self.create_subscription(NavSatFix, '/mavros/global_position/global', self.global_position_callback, sensor_qos)
        self.mission_push_client = self.create_client(WaypointPush, '/mavros/mission/push')
        self.mission_clear_client = self.create_client(WaypointClear, '/mavros/mission/clear')
        self.mission_delay = self.create_timer(1.0, None)
        self.mission_delay.cancel()

    def _init_mission(self, next: Callable):
        req = WaypointClear.Request()
        clear_future = self.mission_clear_client.call_async(req)
        clear_future.add_done_callback(lambda f: self._push_mission(f, next))
    
    def _push_mission(self, clear_future: Future, next: Callable):
        result: WaypointClear.Response | None = clear_future.result()
        if not result:
            emit_log("Service '/mavros/mission/clear' unavailable", 'ERROR')
            return
        elif not result.success:
            emit_log("Failed to clear waypoints", 'ERROR')
            return
        req = WaypointPush.Request()
        req.start_index = 0
        square_coords = [ (0.0, 0.0), (SQUARE_SIDE, 0.0), (SQUARE_SIDE, SQUARE_SIDE), (0.0, SQUARE_SIDE), (0.0, 0.0) ]
        wps: list[Waypoint] = []
        for coord in square_coords:
            wp = Waypoint()
            wp.frame = 3 # Local NED
            wp.autocontinue = True
            wp.command = 16 # NAV_WAYPOINT
            wp.param1 = 1.0 # Hold duration
            wp.param2 = 2.0 # Acceptance radius
            wp.param3 = 0.0
            wp.x_lat = self.lat + coord[0] * DEG_PER_METER
            wp.y_long = self.long + coord[1] * DEG_PER_METER
            wp.z_alt = TAKEOFF_HEIGHT
            wp.is_current = False
            emit_log(f'{self.lat} {self.long}', 'INFO')
            emit_log(f'Pushing WP {wp.x_lat} {wp.y_long}', 'INFO')
            wps.append(wp)
        wps[0].is_current = True

        req.waypoints = wps
        push_future = self.mission_push_client.call_async(req)
        push_future.add_done_callback(self._init_mission_callback)
        self.mission_delay = self.create_timer(1.0, next)

    def _init_mission_callback(self, push_future: Future):
        result: WaypointPush.Response | None = push_future.result()
        if not result:
            emit_log("Service '/mavros/mission/push' unavailable", 'ERROR')
            return
        elif not result.success:
            emit_log("Failed to push waypoints", 'ERROR')
            return
        emit_log("Mission ready", 'INFO')

    def global_position_callback(self, msg: NavSatFix):
        self.lat = msg.latitude
        self.long = msg.longitude
        self.alt = msg.altitude

    def local_position_callback(self, msg: PoseStamped):
        self.x = msg.pose.position.x
        self.y = msg.pose.position.y
        self.z = msg.pose.position.z
        self.roll, self.pitch, self.yaw =  quaternion_to_euler(msg.pose.orientation.w, msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z)

    def state_callback(self, msg: State):
        self.mode = msg.mode
        self.fcu_connected = msg.connected
        self.guided_status = msg.guided
        self.armed_status = msg.armed

    def change_attitude(self, roll_rate: float, pitch_rate: float, yaw_rate: float, thrust: float):
        msg = AttitudeTarget()
        msg.type_mask = AttitudeTarget.IGNORE_ATTITUDE
        msg.body_rate.x = roll_rate
        msg.body_rate.y = pitch_rate
        msg.body_rate.z = yaw_rate
        msg.thrust = thrust
        self.attitude_publisher.publish(msg)

    def _on_guided_response_arrived(self, future: Future, next: Callable | None):
        result: SetMode.Response | None = future.result()
        self.setting_guided = False
        if not result:
            emit_log("Service '/mavros/set_mode' unavailable", 'ERROR')
            return
        elif not result.mode_sent:
            emit_log("Mode not set", 'ERROR')
            return
        self.guided_status = True
        emit_log("Mode set to GUIDED", 'INFO')
        if next is not None:
            next()

    def set_guided(self, next = None):
        if (self.guided_status or self.setting_guided) and self.mode == 'GUIDED':
            emit_log('ERR', 'ERROR')
            return
        if not self.set_mode_client.wait_for_service(timeout_sec=0):
            emit_log("Service '/mavros/cmd/set_mode' unavailable", 'WARNING')
            return

        self.setting_guided = True
        emit_log('Setting mode to GUIDED', 'INFO')
        req = SetMode.Request()
        req.custom_mode = 'GUIDED'
        future = self.set_mode_client.call_async(req)

        future.add_done_callback(lambda f: self._on_guided_response_arrived(
            f,
            next,
        ))

    def _on_arm_response_arrived(self, future: Future, next: Callable | None):
        result: CommandTOL.Response | None = future.result()
        self.arming = False
        if not result:
            emit_log("Service '/mavros/cmd/arming' unavailable", 'ERROR')
            return
        elif not result.success:
            emit_log("Arming failed", 'ERROR')
            return
        self.armed_status = True
        emit_log("Drone armed", 'INFO')
        if next is not None:
            next()

    def arm_and_takeoff(self):
        if not self.guided_status or self.mode != 'GUIDED':
            self.set_guided(self.arm_and_takeoff)
            return
        if not self.armed_status:
            if not self.arming_client.wait_for_service(timeout_sec=0):
                emit_log("Service '/mavros/cmd/arming' unavailable", 'WARNING')
                return
            self.arming = True
            emit_log('Drone arming...', 'INFO')
            req = CommandBool.Request()
            req.value = True
            future = self.arming_client.call_async(req)
            future.add_done_callback(lambda f: self._on_arm_response_arrived(
                f,
                self._takeoff
            ))
        elif not self.arming:
            self._takeoff()

    def _on_takeoff_response_arrived(self, future: Future, next: Callable | None):
        result: CommandTOL.Response | None = future.result()
        self.taking_off = False
        if not result:
            emit_log("Service '/mavros/cmd/takeoff' unavailable", 'ERROR')
            return
        elif not result.success:
            emit_log("Takeoff failed", 'ERROR')
            return
        emit_log("Takeoff successful", 'INFO')
        if next is not None:
            next()

    def _takeoff(self):
        if self.taking_off:
            return
        if not self.takeoff_client.wait_for_service(timeout_sec=0):
            emit_log("Service '/mavors/cmd/takeoff' unavailable", 'WARNING')
            return

        self.taking_off = True
        emit_log('Drone taking off...', 'INFO')
        req = CommandTOL.Request()
        req.altitude = TAKEOFF_HEIGHT 
        future = self.takeoff_client.call_async(req)
        future.add_done_callback(lambda f: self._on_takeoff_response_arrived(
            f,
            None,
        ))

    def _on_land_response_arrived(self, future: Future, next: Callable | None):
        result: CommandTOL.Response | None = future.result()
        self.landing = False
        if not result:
            emit_log("Service '/mavros/cmd/land' unavailable", 'ERROR')
            return
        elif not result.success:
            emit_log("Landing failed", 'ERROR')
            return
        emit_log("Landing successful", 'INFO')
        if next is not None:
            next()


    def land(self):
        if not self.land_client.wait_for_service(timeout_sec=0):
            emit_log("Service '/mavors/cmd/land' unavailable", 'WARNING')
            return
        
        self.landing = True
        emit_log('Drone landing...', 'INFO')
        req = CommandTOL.Request()
        future = self.land_client.call_async(req)
        future.add_done_callback(lambda f: self._on_land_response_arrived(
            f,
            None,
        ))
    
    def set_velocity(self, x: float, y: float, z: float, _roll: float, _pitch: float, yaw: float):
        if self.z > 2 and not self.taking_off and self.mode == 'GUIDED':
            msg = Twist()
            msg.linear.x = x
            msg.linear.y = y
            msg.linear.z = z
            msg.angular.z = yaw
            self.velocity_publisher.publish(msg)

    def _on_disarm_response_arrived(self, future: Future, next: Callable | None):
        result: CommandTOL.Response | None = future.result()
        self.arming = False
        if not result:
            emit_log("Service '/mavros/cmd/arming' unavailable", 'ERROR')
            return
        elif not result.success:
            emit_log("Disarming failed", 'ERROR')
            return
        self.armed_status = False
        emit_log("Drone disarmed", 'INFO')
        if next is not None:
            next()

    def disarm(self):
        if self.mode != 'LAND' and self.z > 1.0:
            emit_log('Cannot disarm safely', 'WARNING')
            return
        if not self.armed_status:
            return
        if not self.arming_client.wait_for_service(timeout_sec=0):
            emit_log("Service '/mavros/cmd/arming' unavailable", 'WARNING')
            return
        self.arming = True
        emit_log('Drone disarming...', 'INFO')
        req = CommandBool.Request()
        req.value = False
        future = self.arming_client.call_async(req)
        future.add_done_callback(lambda f: self._on_arm_response_arrived(
            f,
            self._takeoff
        ))

    def mission_square(self):
        if self.mode != 'GUIDED' or self.z < 4.0:
            return
        self._init_mission(self._run_mission)
    
    def _run_mission(self):
        self.mission_delay.cancel()
        emit_log('Setting mode to AUTO ...', 'INFO')
        req = SetMode.Request()
        req.custom_mode = 'AUTO'
        future = self.set_mode_client.call_async(req)
        future.add_done_callback(self._mission_square_callback)

    def _mission_square_callback(self, future: Future):
        result: SetMode.Response | None = future.result()
        if not result:
            emit_log("Service '/mavros/set_mode' unavailable", 'ERROR')
            return
        elif not result.mode_sent:
            emit_log("Failed to set mode to AUTO", 'ERROR')
            return
        self.guided_status = False
        emit_log("Mode set to AUTO", 'INFO')


ansi_bg_white = '\033[47m'
ansi_bg_blue = '\u001b[44m'
ansi_bg_red = '\u001b[30m'
ansi_bg_reset = '\u001b[0m'
ansi_bg_gray = '\u001b[0;100m'
ansi_black = '\u001b[30m'
ansi_blue = '\u001b[34m'
ansi_white = '\u001b[0;37m'
ansi_gray = '\u001b[0;90m'
powerline = ''



def tui(window: curses.window, key_chr: str, node: Teleop, term_colors: dict[str, int], key_mode: str):
    window.addstr(f'''




                                       ██████╗ ██████╗  ██████╗ ███╗   ██╗███████╗    ████████╗███████╗██╗     ███████╗ ██████╗ ██████╗
                                       ██╔══██╗██╔══██╗██╔═══██╗████╗  ██║██╔════╝    ╚══██╔══╝██╔════╝██║     ██╔════╝██╔═══██╗██╔══██╗
                                       ██║  ██║██████╔╝██║   ██║██╔██╗ ██║█████╗         ██║   █████╗  ██║     █████╗  ██║   ██║██████╔╝
                                       ██║  ██║██╔══██╗██║   ██║██║╚██╗██║██╔══╝         ██║   ██╔══╝  ██║     ██╔══╝  ██║   ██║██╔═══╝
                                       ██████╔╝██║  ██║╚██████╔╝██║ ╚████║███████╗       ██║   ███████╗███████╗███████╗╚██████╔╝██║
                                       ╚═════╝ ╚═╝  ╚═╝ ╚═════╝ ╚═╝  ╚═══╝╚══════╝       ╚═╝   ╚══════╝╚══════╝╚══════╝ ╚═════╝ ╚═╝




     
┌──────────────────────────   COMMANDS   ─────────────────────────────┬───────────────────────────────────────────  LOG  ─────────────────────────────────────────────┐
│                                                                     │                                                                                               │
│    [W] Gerak Maju                        [T] Arm & Takeoff          │                                                                                               │
│    [A] Gerak Kiri                        [G] Mode Guided            │                                                                                               │
│    [S] Gerak Mundur                      [M] Mission Square         │                                                                                               │
│    [D] Gerak Kanan                       [L] Land                   │                                                                                               │
│    [Q] Yaw Kiri                          [X] Disarm                 │                                                                                               │
│    [E] Yaw Kanan                         [B] HOLD Key Mode          │                                                                                               │
│    [H] Naik                                                         │                                                                                               │
│    [J] Turun                                                        │                                                                                               │
│                                                                     │                                                                                               │
├───────────────────────────   STATUS   ──────────────────────────────┤                                                                                               │
│                                                                     │                                                                                               │
│    X         ??????????                  Mode         ??????        │                                                                                               │
│    Y         ??????????                  Armed        ??????        │                                                                                               │
│    Z         ??????????                  Guided       ??????        │                                                                                               │
│    Roll      ??????????                  Connected    ??????        │                                                                                               │
│    Pitch     ??????????                  Key          ??????        │                                                                                               │
│    Yaw       ??????????                                             │                                                                                               │
│    Lat       ??????????                                             │                                                                                               │
│    Long      ??????????                                             │                                                                                               │
│    Alt       ??????????                                             │                                                                                               │
│                                                                     │                                                                                               │
├─────────────────────────────────────────────────────────────────────┤                                                                                               │
│ Command  {key_chr:<20}                                       │                                                                                               │
└─────────────────────────────────────────────────────────────────────┴───────────────────────────────────────────────────────────────────────────────────────────────┘
'''
)
    window.addstr(40, 1, ' Command ', term_colors['black_on_white'])
    window.addnstr(29, 15, f'{node.x:.10f}', 10)
    window.addnstr(30, 15, f'{node.y:.10f}', 10)
    window.addnstr(31, 15, f'{node.z:.10f}', 10)
    window.addnstr(32, 15, f'{node.roll:.10f}', 10)
    window.addnstr(33, 15, f'{node.pitch:.10f}', 10)
    window.addnstr(34, 15, f'{node.yaw:.10f}', 10)
    window.addnstr(35, 15, f'{node.lat:.10f}', 10)
    window.addnstr(36, 15, f'{node.long:.10f}', 10)
    window.addnstr(37, 15, f'{node.alt:.10f}', 10)
    window.addnstr(29, 56, f'{node.mode.ljust(9)}', 10)
    window.addnstr(30, 56, f'{str(node.armed_status).ljust(9)}', 10, term_colors['success'] if node.armed_status else term_colors['error'])
    window.addnstr(31, 56, f'{str(node.guided_status).ljust(9)}', 10, term_colors['success'] if node.guided_status else term_colors['error'])
    window.addnstr(32, 56, f'{str(node.fcu_connected).ljust(9)}', 10, term_colors['success'] if node.fcu_connected else term_colors['error'])
    window.addnstr(33, 56, f'{key_mode.ljust(9)}', 10)
    window.addstr(23, 47, f'{"HOLD" if key_mode == "TAP" else "TAP"} Key Mode ', 10)

    for i, [log, severity] in enumerate(reversed(logs)):
        if severity == 'ERROR':
            window.addstr(17 + i, 72, log, term_colors['error'])
        elif severity == 'WARNING':
            window.addstr(17 + i, 72, log, term_colors['warning'])
        else:
            window.addstr(17 + i, 72, log)

def teleop_main(window: curses.window, node: Teleop):
    curses.noecho()
    curses.cbreak()
    window.keypad(True)
    window.nodelay(True)
    curses.curs_set(0)
    curses.start_color()
    curses.init_pair(1, curses.COLOR_RED, curses.COLOR_BLACK)
    curses.init_pair(2, curses.COLOR_YELLOW, curses.COLOR_BLACK)
    curses.init_pair(3, curses.COLOR_BLACK, curses.COLOR_WHITE)
    curses.init_pair(4, curses.COLOR_GREEN, curses.COLOR_BLACK)

    term_colors = {
        "error": curses.color_pair(1),
        "warning": curses.color_pair(2),
        "black_on_white": curses.color_pair(3),
        "success": curses.color_pair(4),
    }

    global key_mode
    key_mode = 'HOLD'

    global target_vel
    target_vel = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.15)
            key = -1
            while True:
                k = window.getch()
                if k == -1:
                    break
                key = k

            if key_mode == 'HOLD':
                target_vel = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
            if key == ord('w'):
                target_vel[0] += 1.0
            elif key == ord('a'):
                target_vel[1] -= 1.0
            elif key == ord('s'):
                target_vel[0] -= 1.0
            elif key == ord('d'):
                target_vel[1] += 1.0
            elif key == ord('e'):
                target_vel[5] += 1.0
            elif key == ord('q'):
                target_vel[5] -= 1.0
            elif key == ord('j'):
                target_vel[2] -= 1.0
            elif key == ord('k'):
                target_vel[2] += 1.0
            elif key == ord('m'):
                node.mission_square()
            elif key == ord('x'):
                node.disarm()
            elif key == ord('l'):
                node.land()
            elif key == ord('t'):
                node.arm_and_takeoff()
            elif key == ord('g'):
                node.set_guided(None)
            elif key == ord('b'):
                key_mode = 'HOLD' if key_mode == 'TAP' else 'TAP'
            elif key == 27: # Escape Key
                break # Panic exit

            if node.mode == 'GUIDED':
                node.set_velocity(target_vel[0], target_vel[1], target_vel[2], target_vel[3], target_vel[4], target_vel[5], )

            key_chr = '?'
            if key == ord(' '):
                key_chr = 'Space'
            elif 0 <= key < 128:
                key_chr = chr(key)
            elif key == -1:
                key_chr = 'None'

            window.erase()

            tui(window, key_chr, node, term_colors, key_mode)
            window.refresh()

    finally:
        curses.echo()
        curses.nocbreak()
        curses.endwin()
        curses.curs_set(1)
        window.keypad(True)

        node.destroy_node()
        rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    teleop = Teleop()

    curses.wrapper(teleop_main, teleop)








