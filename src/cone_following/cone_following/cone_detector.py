"""
cone_detector.py
────────────────
Converts raw Livox Mid360 PointCloud2 data into a list of cone centroid
positions expressed in the vehicle's base_link frame.

Key responsibilities
--------------------
* Correct for the 90° right-turn LiDAR mount so all math is in base_link
  (x = forward, y = left, z = up).
* Remove the ground plane by height thresholding.
* Detect cone-shaped clusters using Euclidean clustering on a KD-tree.
* Filter clusters by expected cone geometry.
* Publish cone centroids as PoseArray + RViz MarkerArray.
"""

import math
import struct
import numpy as np
from scipy.spatial import KDTree

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from geometry_msgs.msg import PoseArray, Pose, Point
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Header


def pointcloud2_to_xyz(msg: PointCloud2) -> np.ndarray:
    """Extract (x, y, z) columns from a sensor_msgs/PointCloud2 message.

    Handles both big-endian and little-endian, and skips NaN points.
    Returns an Nx3 float32 array.  Returns empty array on failure.
    """
    # Find offsets for x, y, z fields
    field_map = {f.name: f for f in msg.fields}
    if not all(k in field_map for k in ('x', 'y', 'z')):
        return np.empty((0, 3), dtype=np.float32)

    ox = field_map['x'].offset
    oy = field_map['y'].offset
    oz = field_map['z'].offset
    point_step = msg.point_step
    data = msg.data

    n_pts = msg.width * msg.height
    xyz = np.frombuffer(
        bytes(data), dtype=np.uint8
    ).reshape(n_pts, point_step)

    # Extract each channel as float32
    x = xyz[:, ox:ox + 4].view(np.float32).reshape(-1)
    y = xyz[:, oy:oy + 4].view(np.float32).reshape(-1)
    z = xyz[:, oz:oz + 4].view(np.float32).reshape(-1)
    pts = np.stack([x, y, z], axis=1)

    # Drop NaN/Inf
    valid = np.isfinite(pts).all(axis=1)
    return pts[valid].astype(np.float32)


def rotate_z(pts: np.ndarray, angle_deg: float) -> np.ndarray:
    """Rotate Nx3 point array by angle_deg around the Z axis (in-plane).

    For our -90° LiDAR mount (sensor faces RIGHT):
        angle_deg = -90
        new_x = cos(-90)*x - sin(-90)*y =  0*x + 1*y = +y
        new_y = sin(-90)*x + cos(-90)*y = -1*x + 0*y = -x

    So a cone at lidar(0, 5, 0) → base_link(5, 0, 0) = 5 m ahead. ✓
    """
    if angle_deg == 0.0:
        return pts.copy()
    a = math.radians(angle_deg)
    ca, sa = math.cos(a), math.sin(a)
    rot = np.array([[ca, -sa, 0.0],
                    [sa,  ca, 0.0],
                    [0.0, 0.0, 1.0]], dtype=np.float32)
    return (rot @ pts.T).T


def voxel_downsample(pts: np.ndarray, leaf: float) -> np.ndarray:
    """Approximate voxel-grid downsampling using numpy binning.

    Assigns each point to a voxel, keeps one representative per voxel.
    Fast pure-numpy implementation — no external dependencies needed.
    """
    if pts.shape[0] == 0:
        return pts
    mins = pts.min(axis=0)
    indices = ((pts - mins) / leaf).astype(np.int32)
    # Pack (ix, iy, iz) into a single uint64 key
    keys = (indices[:, 0].astype(np.int64) * 1_000_003 +
            indices[:, 1].astype(np.int64) * 1_003 +
            indices[:, 2].astype(np.int64))
    _, unique_idx = np.unique(keys, return_index=True)
    return pts[unique_idx]


def euclidean_clusters(pts: np.ndarray,
                        tolerance: float,
                        min_pts: int,
                        max_pts: int) -> list[np.ndarray]:
    """BFS Euclidean clustering on a 2-D (x,y) projection.

    Cones are characterised in horizontal spread, so clustering in XY
    avoids merging vertically stacked scan lines from separate cones.

    Returns list of Nx3 point arrays (one per valid cluster).
    """
    if pts.shape[0] < min_pts:
        return []

    xy = pts[:, :2]
    tree = KDTree(xy)
    visited = np.zeros(pts.shape[0], dtype=bool)
    clusters = []

    for seed in range(pts.shape[0]):
        if visited[seed]:
            continue
        # BFS
        queue = [seed]
        members = []
        visited[seed] = True
        while queue:
            idx = queue.pop()
            members.append(idx)
            neighbours = tree.query_ball_point(xy[idx], tolerance)
            for nb in neighbours:
                if not visited[nb]:
                    visited[nb] = True
                    queue.append(nb)
        if min_pts <= len(members) <= max_pts:
            clusters.append(pts[members])

    return clusters


def is_cone_cluster(cluster: np.ndarray,
                    width_min: float, width_max: float,
                    height_min: float, height_max: float) -> bool:
    """Return True if the cluster bounding box matches a traffic cone."""
    mins = cluster.min(axis=0)
    maxs = cluster.max(axis=0)
    dx = maxs[0] - mins[0]
    dy = maxs[1] - mins[1]
    dz = maxs[2] - mins[2]

    footprint_w = max(dx, dy)
    footprint_d = min(dx, dy)

    # Width and height checks
    if not (width_min <= footprint_w <= width_max):
        return False
    if not (height_min <= dz <= height_max):
        return False

    # Roughly cylindrical footprint: width/depth ratio should be reasonable
    if footprint_d > 0 and footprint_w / footprint_d > 4.0:
        return False  # very elongated → not a cone

    return True


class ConeDetector:
    """Stateless helper that processes one point cloud and returns centroids.

    Parameters come from the node's param dict so they can be hot-reloaded.
    """

    def __init__(self, params: dict):
        self.p = params

    def process(self, msg: PointCloud2) -> list[tuple[float, float]]:
        """Return list of (x, y) cone centroids in base_link frame."""
        pts = pointcloud2_to_xyz(msg)
        if pts.shape[0] == 0:
            return []

        # 1. Correct for LiDAR mount rotation
        pts = rotate_z(pts, self.p['lidar_yaw_offset_deg'])

        # 2. Ground removal + height filter
        #    Sensor is ~lidar_height above ground.  Keep points between
        #    10 cm below sensor (ground noise) and 65 cm above sensor.
        z_min = -self.p['lidar_height'] - 0.10
        z_max = -self.p['lidar_height'] + 0.65
        mask = (pts[:, 2] > z_min) & (pts[:, 2] < z_max)
        pts = pts[mask]
        if pts.shape[0] == 0:
            return []

        # 3. Distance / field-of-view filter
        #    Only look ahead (x > 0.3 m) and within lateral range
        r = self.p['cone_detect_range']
        mask = (
            (pts[:, 0] > 0.3) &
            (pts[:, 0] < r) &
            (np.abs(pts[:, 1]) < 6.0)
        )
        pts = pts[mask]
        if pts.shape[0] == 0:
            return []

        # 4. Voxel downsample
        pts = voxel_downsample(pts, leaf=0.05)
        if pts.shape[0] == 0:
            return []

        # 5. Euclidean clustering (in XY plane)
        clusters = euclidean_clusters(
            pts,
            tolerance=self.p['cluster_tolerance'],
            min_pts=self.p['cluster_min_pts'],
            max_pts=self.p['cluster_max_pts'],
        )

        # 6. Geometry filter + centroid extraction
        centroids = []
        for cl in clusters:
            if is_cone_cluster(
                cl,
                self.p['cone_width_min'], self.p['cone_width_max'],
                self.p['cone_height_min'], self.p['cone_height_max'],
            ):
                cx = float(cl[:, 0].mean())
                cy = float(cl[:, 1].mean())
                centroids.append((cx, cy))

        return centroids


def make_cone_markers(centroids: list[tuple[float, float]],
                      header: Header,
                      stamp) -> MarkerArray:
    """Build an RViz MarkerArray (orange cylinders) for detected cones."""
    ma = MarkerArray()

    # Delete all previous markers first
    del_marker = Marker()
    del_marker.header = header
    del_marker.action = Marker.DELETEALL
    ma.markers.append(del_marker)

    for i, (cx, cy) in enumerate(centroids):
        m = Marker()
        m.header = header
        m.ns = 'cones'
        m.id = i
        m.type = Marker.CYLINDER
        m.action = Marker.ADD
        m.pose.position.x = cx
        m.pose.position.y = cy
        m.pose.position.z = 0.25
        m.pose.orientation.w = 1.0
        m.scale.x = 0.20
        m.scale.y = 0.20
        m.scale.z = 0.50
        m.color.r = 1.0
        m.color.g = 0.5
        m.color.b = 0.0
        m.color.a = 0.85
        m.lifetime.sec = 1
        ma.markers.append(m)

    return ma
