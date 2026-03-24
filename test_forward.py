#!/usr/bin/env python3
"""
test_forward.py
---------------
Minimal PX4 OFFBOARD test: arm the rover, drive forward at 1 m/s for 3 s, stop.
Run after starting PX4 SITL + MicroXRCEAgent:

  source ~/oAvoid_ws/install/setup.bash
  python3 ~/oAvoid_ws/test_forward.py
"""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from px4_msgs.msg import (
    OffboardControlMode, TrajectorySetpoint,
    VehicleCommand, VehicleLocalPosition, VehicleStatus,
)


def px4_qos():
    return QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
    )


class ForwardTest(Node):
    PREFLIGHT_SEC = 0.5
    DRIVE_SEC = 4.0
    SPEED = 1.0  # m/s forward

    def __init__(self):
        super().__init__('forward_test')
        qos = px4_qos()

        self._ocm_pub = self.create_publisher(OffboardControlMode,
            '/fmu/in/offboard_control_mode', qos)
        self._traj_pub = self.create_publisher(TrajectorySetpoint,
            '/fmu/in/trajectory_setpoint', qos)
        self._cmd_pub = self.create_publisher(VehicleCommand,
            '/fmu/in/vehicle_command', qos)

        self.create_subscription(VehicleStatus,
            '/fmu/out/vehicle_status_v3', self._status_cb, qos)
        self.create_subscription(VehicleLocalPosition,
            '/fmu/out/vehicle_local_position_v1', self._pos_cb, qos)

        self._armed = False
        self._in_offboard = False
        self._heading = 0.0          # NED yaw, radians from North
        self._status_received = False

        self._phase = 'WAIT'         # WAIT → PREFLIGHT → ARMING → DRIVING → DONE
        self._phase_start = 0.0
        self._arm_sent = 0.0

        self.create_timer(0.05, self._tick)  # 20 Hz
        self.get_logger().info('ForwardTest started — waiting for PX4 heartbeat')

    # ── subscribers ──────────────────────────────────────────────────────────

    def _status_cb(self, msg: VehicleStatus):
        self._status_received = True
        self._armed = (msg.arming_state == VehicleStatus.ARMING_STATE_ARMED)
        self._in_offboard = (msg.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD)

    def _pos_cb(self, msg: VehicleLocalPosition):
        if math.isfinite(msg.heading):
            self._heading = msg.heading

    # ── main loop ────────────────────────────────────────────────────────────

    def _tick(self):
        ts = self.get_clock().now().nanoseconds // 1000
        now = time.monotonic()

        if self._phase == 'WAIT':
            if self._status_received:
                self._phase = 'PREFLIGHT'
                self._phase_start = now
                self.get_logger().info('Heartbeat received — streaming preflight setpoints')

        elif self._phase == 'PREFLIGHT':
            self._pub_ocm(ts)
            self._pub_traj(0.0, ts)   # zero speed during preflight
            if now - self._phase_start >= self.PREFLIGHT_SEC:
                self._phase = 'ARMING'
                self._send_arm()
                self._send_offboard()
                self._arm_sent = now
                self.get_logger().info('Sending ARM + OFFBOARD')

        elif self._phase == 'ARMING':
            self._pub_ocm(ts)
            self._pub_traj(0.0, ts)
            if now - self._arm_sent >= 1.0:   # retry every 1 s
                self._send_arm()
                self._send_offboard()
                self._arm_sent = now
            if self._armed and self._in_offboard:
                self._phase = 'DRIVING'
                self._phase_start = now
                self.get_logger().info(
                    f'Armed + OFFBOARD — driving forward {self.DRIVE_SEC} s '
                    f'at {self.SPEED} m/s (heading={math.degrees(self._heading):.1f}°)')

        elif self._phase == 'DRIVING':
            self._pub_ocm(ts)
            self._pub_traj(self.SPEED, ts)
            elapsed = now - self._phase_start
            if elapsed >= self.DRIVE_SEC:
                self._phase = 'DONE'
                self._pub_traj(0.0, ts)
                self._send_disarm()
                self.get_logger().info('Done — disarmed')

        elif self._phase == 'DONE':
            self._pub_ocm(ts)
            self._pub_traj(0.0, ts)

    # ── helpers ──────────────────────────────────────────────────────────────

    def _pub_ocm(self, ts: int):
        msg = OffboardControlMode()
        msg.timestamp = ts
        msg.velocity = True
        self._ocm_pub.publish(msg)

    def _pub_traj(self, speed: float, ts: int):
        """Command velocity straight ahead (body +x) using current heading."""
        msg = TrajectorySetpoint()
        msg.timestamp = ts
        msg.position = [float('nan')] * 3
        msg.velocity = [
            float(speed * math.cos(self._heading)),   # North
            float(speed * math.sin(self._heading)),   # East
            float('nan'),
        ]
        msg.acceleration = [float('nan')] * 3
        msg.jerk = [float('nan')] * 3
        msg.yaw = float('nan')
        msg.yawspeed = float('nan')
        self._traj_pub.publish(msg)

    def _send_arm(self):
        self._vehicle_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

    def _send_disarm(self):
        self._vehicle_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)

    def _send_offboard(self):
        self._vehicle_cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)

    def _vehicle_cmd(self, cmd: int, p1: float = 0.0, p2: float = 0.0):
        msg = VehicleCommand()
        msg.timestamp = self.get_clock().now().nanoseconds // 1000
        msg.command = cmd
        msg.param1 = p1
        msg.param2 = p2
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self._cmd_pub.publish(msg)


def main():
    rclpy.init()
    node = ForwardTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
