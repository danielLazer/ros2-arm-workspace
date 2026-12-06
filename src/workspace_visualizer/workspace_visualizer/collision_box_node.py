import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
import numpy as np


class CollisionBoxNode(Node):
    def __init__(self):
        super().__init__('collision_box_node')
        
        self.marker_pub = self.create_publisher(Marker, 'collision_markers', 10)
        self.timer = self.create_timer(0.5, self.publish_markers)
        
        # Box representing rover body under the arm
        # Position = center of the box
        # Size = full dimensions in metres
        self.box_x = 0.0
        self.box_y = 0.0
        self.box_z = -0.1
        self.box_size_x = 0.6
        self.box_size_y = 0.4
        self.box_size_z = 0.2
        
    def publish_markers(self):
        marker = Marker()
        marker.header.frame_id = 'world'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'collision_zones'
        marker.id = 0
        marker.type = Marker.CUBE
        marker.action = Marker.ADD

        # Position
        marker.pose.position.x = self.box_x
        marker.pose.position.y = self.box_y
        marker.pose.position.z = self.box_z
        marker.pose.orientation.w = 1.0

        # Size
        marker.scale.x = self.box_size_x
        marker.scale.y = self.box_size_y
        marker.scale.z = self.box_size_z

        # Colour — red, semi transparent
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 0.5

        self.marker_pub.publish(marker)
    def is_in_collision(self, x, y, z):
        # Check if a point is inside the box
        in_x = abs(x - self.box_x) < self.box_size_x / 2
        in_y = abs(y - self.box_y) < self.box_size_y / 2
        in_z = abs(z - self.box_z) < self.box_size_z / 2
        return in_x and in_y and in_z

def main(args=None):
    rclpy.init(args=args)
    node = CollisionBoxNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()