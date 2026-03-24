"""
px4_interface.py
────────────────
Handles all communication with PX4 over uXRCE-DDS (ROS2 topics).

Responsibilities
----------------
* Arm the vehicle and switch to OFFBOARD mode.
* Publish OffboardControlMode at ≥ 2 Hz (required for offboard to stay active).
* Publish TrajectorySetpoint with NED velocity vector derived from the Pure
  Pursuit target point, so PX4's AckermannOffboardMode controller receives the
  speed+heading it expects.
* Gracefully stop and disarm on command.

Control API
-----------
  tick(target_x, target_y, speed_ms, should_stop)
    target_x/y  — Pure Pursuit look-ahead target in base_link frame (m)
                  +x = forward, +y = left
    speed_ms    — desired forward speed (m/s)
    should_stop — True when path planner signals course end

How velocity is computed
------------------------
PX4's AckermannOffboardMode (velocity flag) reads TrajectorySetpoint.velocity[]
in NED frame and derives:
  speed     = norm(v_ned)
  yaw_target = atan2(v_east, v_north)

We convert the Pure Pursuit target from base_link to NED:
  alpha           = atan2(target_y, target_x)      — angle to target in body
  yaw_target_NED  = vehicle_heading_NED − alpha
  v_north         = speed * cos(yaw_target_NED)
  v_east          = speed * sin(yaw_target_NED)

The vehicle_heading_NED comes from VehicleLocalPosition.heading (rad from North).

State machine
-------------
  INIT      → waiting for first VehicleStatus heartbeat
  PREFLIGHT → streaming setpoints for 0.5 s before arming (PX4 requirement)
  ARMING    → ARM + switch to OFFBOARD mode, retry every 1 s
  FOLLOWING → normal operation; caller sets target/speed each cycle
  STOPPING  → ramp speed to 0 over stop_ramp_sec seconds
  STOPPED   → speed = 0, send DISARM command

PX4 topic QoS
-------------
PX4 uXRCE-DDS bridge uses NON-default QoS.
  Reliability : BEST_EFFORT
  Durability  : TRANSIENT_LOCAL
All publishers AND subscribers must use these settings.
"""

import math
import time
from enum import Enum, auto

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                        HistoryPolicy)

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus,
)


def px4_qos(depth: int = 10) -> QoSProfile:
    """Return the QoS profile required by PX4 uXRCE-DDS topics."""
    return QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
    )


class PX4State(Enum):
    INIT = auto()
    PREFLIGHT = auto()
    ARMING = auto()
    FOLLOWING = auto()
    STOPPING = auto()
    STOPPED = auto()


# PX4 custom main mode index for OFFBOARD (MAVLink enumeration)
PX4_CUSTOM_MAIN_MODE_OFFBOARD = 6


class PX4Interface:
    """Manages PX4 arm/offboard lifecycle and speed/heading commands.

    Usage (inside a ROS2 node):
        iface = PX4Interface(node, params)
        # in a 20 Hz timer:
        iface.tick(target_x, target_y, speed_ms, should_stop)
    """

    def __init__(self, node: Node, params: dict):
        self._node = node
        self._p = params
        self._state = PX4State.INIT
        self._preflight_start: float = 0.0
        self._stop_start: float = 0.0
        self._stop_entry_speed: float = 0.0
        self._current_speed: float = 0.0
        self._armed: bool = False
        self._in_offboard: bool = False
        self._vehicle_status_received: bool = False
        self._arming_cmd_sent: float = 0.0
        self._vehicle_heading: float = 0.0  # NED yaw, radians from North

        qos = px4_qos()

        # Publishers
        self._ocm_pub = node.create_publisher(
            OffboardControlMode,
            '/fmu/in/offboard_control_mode',
            qos,
        )
        self._traj_pub = node.create_publisher(
            TrajectorySetpoint,
            '/fmu/in/trajectory_setpoint',
            qos,
        )
        self._cmd_pub = node.create_publisher(
            VehicleCommand,
            '/fmu/in/vehicle_command',
            qos,
        )

        # Subscribers
        self._status_sub = node.create_subscription(
            VehicleStatus,
            '/fmu/out/vehicle_status_v3',
            self._status_cb,
            qos,
        )
        self._local_pos_sub = node.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position_v1',
            self._local_pos_cb,
            qos,
        )

        node.get_logger().info('PX4Interface created — waiting for heartbeat')

    # ── public API ───────────────────────────────────────────────────────────

    def tick(self, target_x: float, target_y: float,
             speed_ms: float, should_stop: bool):
        """Call once per control loop iteration (20 Hz recommended).

        Parameters
        ----------
        target_x   : float  Pure Pursuit target X in base_link (m, forward)
        target_y   : float  Pure Pursuit target Y in base_link (m, left)
        speed_ms   : float  desired forward speed (m/s)
        should_stop: bool   True when path planner signals course end
        """
        ts = self._now_us()

        if self._state == PX4State.INIT:
            if self._vehicle_status_received:
                self._state = PX4State.PREFLIGHT
                self._preflight_start = time.monotonic()
                self._node.get_logger().info(
                    'PX4 heartbeat received — starting preflight stream')

        elif self._state == PX4State.PREFLIGHT:
            self._publish_ocm(ts)
            self._publish_trajectory(1.0, 0.0, 0.0, ts)
            if time.monotonic() - self._preflight_start >= 0.5:
                self._state = PX4State.ARMING
                self._send_arm()
                self._send_offboard_mode()
                self._arming_cmd_sent = time.monotonic()
                self._node.get_logger().info('Arming and switching to OFFBOARD')

        elif self._state == PX4State.ARMING:
            self._publish_ocm(ts)
            self._publish_trajectory(1.0, 0.0, 0.0, ts)
            # Retry ARM + OFFBOARD every 1 s until both confirmed
            if time.monotonic() - self._arming_cmd_sent >= 1.0:
                self._send_arm()
                self._send_offboard_mode()
                self._arming_cmd_sent = time.monotonic()
            if self._armed and self._in_offboard:
                self._state = PX4State.FOLLOWING
                self._node.get_logger().info(
                    'Armed + OFFBOARD confirmed — starting cone following')

        elif self._state == PX4State.FOLLOWING:
            if should_stop:
                self._state = PX4State.STOPPING
                self._stop_start = time.monotonic()
                self._stop_entry_speed = self._current_speed
                self._node.get_logger().info('No cones — stopping')
                return
            self._publish_ocm(ts)
            self._publish_trajectory(target_x, target_y, speed_ms, ts)
            self._current_speed = speed_ms

        elif self._state == PX4State.STOPPING:
            elapsed = time.monotonic() - self._stop_start
            ramp = self._p['stop_ramp_sec']
            fraction = max(0.0, 1.0 - elapsed / ramp)
            ramped_speed = self._stop_entry_speed * fraction
            self._publish_ocm(ts)
            self._publish_trajectory(1.0, 0.0, ramped_speed, ts)
            self._current_speed = ramped_speed
            if elapsed >= ramp:
                self._state = PX4State.STOPPED
                self._send_disarm()
                self._node.get_logger().info('Stopped and disarmed')

        elif self._state == PX4State.STOPPED:
            self._publish_ocm(ts)
            self._publish_trajectory(1.0, 0.0, 0.0, ts)

    @property
    def state(self) -> PX4State:
        return self._state

    # ── private ──────────────────────────────────────────────────────────────

    def _status_cb(self, msg: VehicleStatus):
        self._vehicle_status_received = True
        self._armed = (msg.arming_state == VehicleStatus.ARMING_STATE_ARMED)
        self._in_offboard = (
            msg.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD)

    def _local_pos_cb(self, msg: VehicleLocalPosition):
        if math.isfinite(msg.heading):
            self._vehicle_heading = msg.heading  # NED yaw, radians from North

    def _now_us(self) -> int:
        """Current ROS2 time in microseconds (PX4 timestamp format)."""
        return self._node.get_clock().now().nanoseconds // 1000

    def _publish_ocm(self, ts: int):
        """Offboard control mode: velocity=True for TrajectorySetpoint speed."""
        msg = OffboardControlMode()
        msg.timestamp = ts
        msg.velocity = True
        self._ocm_pub.publish(msg)

    def _publish_trajectory(self, target_x: float, target_y: float,
                             speed_ms: float, ts: int):
        """Publish NED velocity setpoint toward the Pure Pursuit target.

        Converts base_link target (x=forward, y=left) to NED velocity using the
        current vehicle heading so PX4 steers toward the target at the desired
        speed.
        """
        # Angle to target in body frame (+y = left = CCW in ENU)
        alpha = math.atan2(target_y, target_x)
        # Target heading in NED (clockwise from North)
        # Turning left (positive alpha) decreases NED yaw (CCW = more North)
        yaw_target = self._vehicle_heading - alpha

        msg = TrajectorySetpoint()
        msg.timestamp = ts
        msg.position = [float('nan'), float('nan'), float('nan')]
        msg.velocity = [
            float(speed_ms * math.cos(yaw_target)),   # North
            float(speed_ms * math.sin(yaw_target)),   # East
            float('nan'),                              # Down (not used)
        ]
        msg.acceleration = [float('nan'), float('nan'), float('nan')]
        msg.jerk = [float('nan'), float('nan'), float('nan')]
        msg.yaw = float('nan')
        msg.yawspeed = float('nan')
        self._traj_pub.publish(msg)

    def _send_arm(self):
        self._send_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            param1=1.0,
        )

    def _send_disarm(self):
        self._send_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            param1=0.0,
        )

    def _send_offboard_mode(self):
        self._send_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
            param1=1.0,
            param2=float(PX4_CUSTOM_MAIN_MODE_OFFBOARD),
        )

    def _send_vehicle_command(self, command: int,
                               param1: float = 0.0,
                               param2: float = 0.0):
        msg = VehicleCommand()
        msg.timestamp = self._now_us()
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self._cmd_pub.publish(msg)
