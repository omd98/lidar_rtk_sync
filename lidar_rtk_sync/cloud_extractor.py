# this script extracts PointCloud2 messages from a ROS2 bag and saves them as PCD
#run the rosbage play command in another terminal to play the bag while this node is running
# make sure ros2 bag play bage_name --clock 


import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
import open3d as o3d
import numpy as np
import os


class CloudExtractor(Node):
    def __init__(self):
        super().__init__('cloud_extractor')

        # TODO: Change this to your actual topic
        self.subscription = self.create_subscription(
            PointCloud2,
            '/ouster/points',
            self.pointcloud_callback,
            10
        )

        os.makedirs('raw_pcd', exist_ok=True)

    def pointcloud_callback(self, msg):
        timestamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        # Correct unpacking of structured ROS PointCloud2 data
        points = []
        for pt in pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True):
            if len(pt) >= 3:
                points.append([float(pt[0]), float(pt[1]), float(pt[2])])

        if not points:
            self.get_logger().warn("No valid points in cloud")
            return

        cloud = np.array(points, dtype=np.float64)

        # Create point cloud and save
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(cloud)

        filename = f'raw_pcd/scan_{timestamp:.3f}.pcd'
        o3d.io.write_point_cloud(filename, pcd)
        self.get_logger().info(f"Saved: {filename}")


def main(args=None):
    rclpy.init(args=args)
    node = CloudExtractor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Interrupted by user (Ctrl+C)')
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
