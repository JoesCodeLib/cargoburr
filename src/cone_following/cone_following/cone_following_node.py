"""
cone_following_node.py
──────────────────────
Main ROS2 node that wires together cone detection, path planning, and PX4
speed/steering control.

Control loop (20 Hz)
────────────────────
  1. Latest PointCloud2 → ConeDetector  → centroids
  2. centroids          → PathPlanner   → steer_norm, curvature, should_stop
  3. curvature          → speed limiter → speed_ms  (exponential slow-down)
  4. speed_ms/target    → PX4Interface  → TrajectorySetpoint → PX4 OFFBOARD
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from sensor_msgs.msg import PointCloud2
from geometry_msgs.msg import PoseArray, Pose
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Header

from cone_following.cone_detector import ConeDetector, make_cone_markers
from cone_following.path_planner import PathPlanner
from cone_following.px4_interface import PX4Interface, PX4State


def _lidar_qos() -> QoSProfile:
    """Livox driver publishes with BEST_EFFORT/VOLATILE."""
    return QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )


class ConeFollowingNode(Node):

    def __init__(self):
        super().__init__('cone_following_node')

        # ── Declare & load parameters ────────────────────────────────────────
        self._declare_params()
        p = self._load_params()

        # ── Create sub-modules ───────────────────────────────────────────────
        self._detector = ConeDetector(p)
        self._planner = PathPlanner(p)
        self._px4 = PX4Interface(self, p)
        self._p = p
        self._current_speed: float = 0.0

        # ── Subscriptions ────────────────────────────────────────────────────
        self._lidar_sub = self.create_subscription(
            PointCloud2,
            '/livox/lidar',
            self._lidar_cb,
            _lidar_qos(),
        )
        self._latest_cloud: PointCloud2 | None = None
        self._was_following: bool = False

        # ── Publications (visualisation only) ───────────────────────────────
        self._cone_pub = self.create_publisher(PoseArray, '/cone_detections', 10)
        self._marker_pub = self.create_publisher(MarkerArray, '/cone_markers', 10)
        self._target_pub = self.create_publisher(Marker, '/cone_target_marker', 10)

        # ── 20 Hz control loop ───────────────────────────────────────────────
        self._timer = self.create_timer(0.05, self._control_loop)
        self._diag_tick = 0

        self.get_logger().info('ConeFollowingNode started — waiting for LiDAR data')

    # ── callbacks ────────────────────────────────────────────────────────────

    def _lidar_cb(self, msg: PointCloud2):
        self._latest_cloud = msg

    def _control_loop(self):
        """20 Hz main loop."""
        now_following = (self._px4.state == PX4State.FOLLOWING)
        if now_following and not self._was_following:
            self._planner.reset()
        self._was_following = now_following

        cloud = self._latest_cloud
        if cloud is None:
            self._px4.tick(target_x=1.0, target_y=0.0,
                           speed_ms=0.0, should_stop=False)
            return

        # 1. Detect cones
        centroids = self._detector.process(cloud)

        # 2. Feed current speed to planner for adaptive look-ahead
        self._planner.set_speed(self._current_speed)

        # 3. Plan path
        result = self._planner.update(centroids)

        # 4. Compute speed from curvature (exponential slow-down on turns)
        speed_ms = self._speed_from_curvature(result.curvature)
        self._current_speed = speed_ms

        # 5. Command PX4
        self._px4.tick(
            target_x=result.target_x,
            target_y=result.target_y,
            speed_ms=speed_ms,
            should_stop=result.should_stop,
        )

        # Diagnostic log every second
        self._diag_tick += 1
        if self._diag_tick % 20 == 0:
            self.get_logger().info(
                f'[diag] state={self._px4.state.name} '
                f'cones={len(centroids)} '
                f'speed={speed_ms:.2f} curv={result.curvature:.3f} '
                f'steer={result.steer_norm:.2f} stop={result.should_stop} '
                f'tx={result.target_x:.2f} ty={result.target_y:.2f}'
            )

        # 6. Publish visualisation
        self._publish_visuals(centroids, result, cloud.header)

    # ── helpers ──────────────────────────────────────────────────────────────

    def _speed_from_curvature(self, curvature: float) -> float:
        """Exponential speed reduction proportional to path curvature.

        speed = max_speed * max(min_frac, exp(-k * curvature))

        At curvature=0 (straight): speed = max_speed
        At high curvature (sharp turn): speed drops toward min_frac * max_speed
        """
        p = self._p
        k = p['curvature_speed_k']
        frac = max(p['min_speed_fraction'], math.exp(-k * curvature))
        return p['max_speed'] * frac

    def _publish_visuals(self, centroids, result, header):
        pa = PoseArray()
        pa.header = header
        pa.header.frame_id = 'base_link'
        for (cx, cy) in centroids:
            pose = Pose()
            pose.position.x = cx
            pose.position.y = cy
            pose.orientation.w = 1.0
            pa.poses.append(pose)
        self._cone_pub.publish(pa)

        hdr = Header()
        hdr.stamp = self.get_clock().now().to_msg()
        hdr.frame_id = 'base_link'
        self._marker_pub.publish(make_cone_markers(centroids, hdr, None))

        if not result.should_stop:
            self._target_pub.publish(
                self._make_target_marker(result.target_x, result.target_y, hdr)
            )

    def _make_target_marker(self, tx: float, ty: float, header: Header) -> Marker:
        m = Marker()
        m.header = header
        m.ns = 'target'
        m.id = 0
        m.type = Marker.ARROW
        m.action = Marker.ADD
        m.pose.position.x = tx
        m.pose.position.y = ty
        m.pose.position.z = 0.5
        m.pose.orientation.x = 0.0
        m.pose.orientation.y = 0.707
        m.pose.orientation.z = 0.0
        m.pose.orientation.w = 0.707
        m.scale.x = 0.5
        m.scale.y = 0.08
        m.scale.z = 0.08
        m.color.r = 0.0
        m.color.g = 1.0
        m.color.b = 0.0
        m.color.a = 1.0
        m.lifetime.sec = 1
        return m

    # ── parameter handling ────────────────────────────────────────────────────

    def _declare_params(self):
        self.declare_parameter('lidar_yaw_offset_deg', -90.0)
        self.declare_parameter('lidar_height', 0.5)
        self.declare_parameter('cone_detect_range', 15.0)
        self.declare_parameter('cluster_tolerance', 0.15)
        self.declare_parameter('cluster_min_pts', 5)
        self.declare_parameter('cluster_max_pts', 300)
        self.declare_parameter('cone_width_min', 0.05)
        self.declare_parameter('cone_width_max', 0.45)
        self.declare_parameter('cone_height_min', 0.08)
        self.declare_parameter('cone_height_max', 0.65)
        self.declare_parameter('look_ahead_dist', 3.0)
        self.declare_parameter('look_ahead_speed_gain', 0.5)
        self.declare_parameter('lane_half_width', 0.75)
        self.declare_parameter('no_cone_stop_sec', 2.0)
        self.declare_parameter('single_wall_margin', 0.5)
        self.declare_parameter('wheel_base', 0.35)
        self.declare_parameter('max_steer_deg', 25.0)
        self.declare_parameter('max_speed', 2.0)
        self.declare_parameter('min_speed_fraction', 0.15)
        self.declare_parameter('curvature_speed_k', 4.0)
        self.declare_parameter('steer_filter_alpha', 0.4)
        self.declare_parameter('stop_ramp_sec', 2.0)

    def _load_params(self) -> dict:
        gp = self.get_parameter
        return {
            'lidar_yaw_offset_deg':  gp('lidar_yaw_offset_deg').value,
            'lidar_height':          gp('lidar_height').value,
            'cone_detect_range':     gp('cone_detect_range').value,
            'cluster_tolerance':     gp('cluster_tolerance').value,
            'cluster_min_pts':       gp('cluster_min_pts').value,
            'cluster_max_pts':       gp('cluster_max_pts').value,
            'cone_width_min':        gp('cone_width_min').value,
            'cone_width_max':        gp('cone_width_max').value,
            'cone_height_min':       gp('cone_height_min').value,
            'cone_height_max':       gp('cone_height_max').value,
            'look_ahead_dist':       gp('look_ahead_dist').value,
            'look_ahead_speed_gain': gp('look_ahead_speed_gain').value,
            'lane_half_width':       gp('lane_half_width').value,
            'no_cone_stop_sec':      gp('no_cone_stop_sec').value,
            'single_wall_margin':    gp('single_wall_margin').value,
            'wheel_base':            gp('wheel_base').value,
            'max_steer_deg':         gp('max_steer_deg').value,
            'max_speed':             gp('max_speed').value,
            'min_speed_fraction':    gp('min_speed_fraction').value,
            'curvature_speed_k':     gp('curvature_speed_k').value,
            'steer_filter_alpha':    gp('steer_filter_alpha').value,
            'stop_ramp_sec':         gp('stop_ramp_sec').value,
        }


def main(args=None):
    rclpy.init(args=args)
    node = ConeFollowingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
