import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
import numpy as np
import struct


class MonteCarloWorkspace(Node):
    def __init__(self):
        super().__init__('monte_carlo_workspace')

        # Two publishers — one for outer boundary, one for inner
        self.pub_outer = self.create_publisher(PointCloud2, 'workspace_outer', 10)
        self.pub_inner = self.create_publisher(PointCloud2, 'workspace_inner', 10)
        self.pub_all   = self.create_publisher(PointCloud2, 'workspace_cloud', 10)

        self.timer = self.create_timer(4.0, self.publish_workspace)

        # Link lengths from xacro
        self.l1 = 0.15
        self.l2 = 0.4
        self.l3 = 0.5
        self.l4 = 0.3

        # ── Joint limits ──────────────────────────────────────────────
        # joint_1: base rotation. Change to (-3.14, 3.14) if arm
        #          rotates a full 360°; keep at (-1.57, 1.57) for 180°.
        # joint_2: shoulder. (0, 1.57) = arm can only go UP from
        #          horizontal. Change lower to -0.5 if it can dip below.
        # joint_3: elbow.  (0, 2.09) = 0–120°
        # joint_4: wrist.  (-1.57, 1.57) = ±90°
        self.j1_lim = (-3.14,  3.14)   # full rotation — adjust if needed
        self.j2_lim = ( 0.0,   1.57)
        self.j3_lim = ( 0.0,   2.09)
        self.j4_lim = (-1.57,  1.57)

        self.num_samples = 100000

        # Spherical grid resolution for boundary detection
        # Higher = more accurate inner/outer dome but slower
        self.az_bins  = 60   # azimuth  (horizontal, around Z axis)
        self.el_bins  = 30   # elevation (vertical angle)

        self.get_logger().info('Monte Carlo workspace node started!')

    # ── Forward kinematics ───────────────────────────────────────────
    def forward_kinematics(self, j1, j2, j3, j4):
        x2 = self.l2 * np.cos(j2)
        z2 = self.l1 + self.l2 * np.sin(j2)

        x3 = x2 + self.l3 * np.cos(j2 + j3)
        z3 = z2 + self.l3 * np.sin(j2 + j3)

        x4 = x3 + self.l4 * np.cos(j2 + j3 + j4)
        z4 = z3 + self.l4 * np.sin(j2 + j3 + j4)

        x = x4 * np.cos(j1)
        y = x4 * np.sin(j1)
        z = z4

        return x, y, z

    # ── Main sampling loop ───────────────────────────────────────────
    def publish_workspace(self):
        # Sample all joint combinations randomly
        j1 = np.random.uniform(*self.j1_lim, self.num_samples)
        j2 = np.random.uniform(*self.j2_lim, self.num_samples)
        j3 = np.random.uniform(*self.j3_lim, self.num_samples)
        j4 = np.random.uniform(*self.j4_lim, self.num_samples)

        # Vectorised FK — much faster than a Python loop
        x2 = self.l2 * np.cos(j2)
        z2 = self.l1 + self.l2 * np.sin(j2)
        x3 = x2 + self.l3 * np.cos(j2 + j3)
        z3 = z2 + self.l3 * np.sin(j2 + j3)
        x4 = x3 + self.l4 * np.cos(j2 + j3 + j4)
        z4 = z3 + self.l4 * np.sin(j2 + j3 + j4)
        xs = x4 * np.cos(j1)
        ys = x4 * np.sin(j1)
        zs = z4

        # Distance from base for every point
        dists = np.sqrt(xs**2 + ys**2 + zs**2)

        # Spherical coordinates for binning
        azimuth   = np.arctan2(ys, xs)                          # -π to π
        elevation = np.arctan2(zs, np.sqrt(xs**2 + ys**2))     # -π/2 to π/2

        # Map to bin indices
        az_idx = np.floor(
            (azimuth + np.pi) / (2 * np.pi) * self.az_bins
        ).astype(int).clip(0, self.az_bins - 1)

        el_idx = np.floor(
            (elevation + np.pi / 2) / np.pi * self.el_bins
        ).astype(int).clip(0, self.el_bins - 1)

        # Build min/max distance grids — these define inner and outer dome
        outer = np.zeros((self.az_bins, self.el_bins))   # max reach per direction
        inner = np.full((self.az_bins, self.el_bins), np.inf)  # min reach per direction

        for i in range(len(xs)):
            a, e, d = az_idx[i], el_idx[i], dists[i]
            if d > outer[a, e]:
                outer[a, e] = d
            if d < inner[a, e]:
                inner[a, e] = d

        # Convert grids back to 3D points for publishing
        outer_pts, inner_pts = [], []

        for a in range(self.az_bins):
            for e in range(self.el_bins):
                az  = (a + 0.5) / self.az_bins * 2 * np.pi - np.pi
                el  = (e + 0.5) / self.el_bins * np.pi - np.pi / 2

                cos_el = np.cos(el)
                dx = cos_el * np.cos(az)
                dy = cos_el * np.sin(az)
                dz = np.sin(el)

                if outer[a, e] > 0:
                    r = outer[a, e]
                    outer_pts.append((r*dx, r*dy, r*dz, r))

                if inner[a, e] < np.inf:
                    r = inner[a, e]
                    inner_pts.append((r*dx, r*dy, r*dz, r))

        # All sampled points (coloured by distance)
        all_pts = list(zip(xs, ys, zs, dists))

        self.pub_all.publish(self.make_cloud(all_pts))
        self.pub_outer.publish(self.make_cloud(outer_pts))
        self.pub_inner.publish(self.make_cloud(inner_pts))

        self.get_logger().info(
            f'Published {len(all_pts)} samples | '
            f'{len(outer_pts)} outer pts | {len(inner_pts)} inner pts'
        )

    # ── PointCloud2 builder ──────────────────────────────────────────
    def make_cloud(self, points):
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = 'world'

        fields = [
            PointField(name='x',         offset=0,  datatype=PointField.FLOAT32, count=1),
            PointField(name='y',         offset=4,  datatype=PointField.FLOAT32, count=1),
            PointField(name='z',         offset=8,  datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
        ]

        data = b''.join(struct.pack('ffff', *p) for p in points)

        cloud = PointCloud2()
        cloud.header    = header
        cloud.height    = 1
        cloud.width     = len(points)
        cloud.fields    = fields
        cloud.is_bigendian = False
        cloud.point_step   = 16
        cloud.row_step     = 16 * len(points)
        cloud.data         = data
        cloud.is_dense     = True
        return cloud


def main(args=None):
    rclpy.init(args=args)
    node = MonteCarloWorkspace()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
    