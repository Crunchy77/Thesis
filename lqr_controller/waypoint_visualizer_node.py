#!/usr/bin/env python3
import csv
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray

class WaypointVisualizer(Node):
    def __init__(self):
        super().__init__('waypoint_visualizer_node')
        self.declare_parameter('waypoints_path', '/sim_ws/src/lqr_controller/racelines/example.csv')
        self.vis_pub = self.create_publisher(MarkerArray, '/waypoints', 10)
        self.timer = self.create_timer(2.0, self.tick)
        self.X, self.Y = [], []
        self.load()

    def load(self):
        path = self.get_parameter('waypoints_path').value
        with open(path, 'r') as f:
            for row in csv.reader(f):
                if not row or row[0].startswith('#'): continue
                self.X.append(float(row[0])); self.Y.append(float(row[1]))
        self.get_logger().info(f'Loaded {len(self.X)} waypoints for visualization')

    def tick(self):
        arr = MarkerArray()
        for i,(x,y) in enumerate(zip(self.X,self.Y)):
            m = Marker()
            m.header.frame_id = "map"
            m.header.stamp = self.get_clock().now().to_msg()
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.scale.x = m.scale.y = m.scale.z = 0.15
            m.color.a = 1.0; m.color.g = 1.0
            m.pose.position.x = x; m.pose.position.y = y
            m.id = i
            arr.markers.append(m)
        self.vis_pub.publish(arr)

def main():
    rclpy.init()
    node = WaypointVisualizer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()