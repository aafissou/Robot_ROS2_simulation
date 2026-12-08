"""Nœud lidar_monitor (F2) : détecte l'obstacle le plus proche.

Abonnements :
    /scan (sensor_msgs/LaserScan)
Publications :
    /nearest_obstacle (geometry_msgs/PointStamped) : position de l'obstacle
        le plus proche dans le repère du lidar (affichable dans RViz).
    /obstacle_distance (std_msgs/Float32) : sa distance en mètres.
Paramètres :
    warn_distance (float, 0.5) : en dessous, un avertissement est journalisé.
"""
import math

from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32

from robot_sim.control import nearest_obstacle


class LidarMonitor(Node):

    def __init__(self):
        super().__init__('lidar_monitor')
        self.warn_distance = self.declare_parameter('warn_distance', 0.5).value
        self.point_pub = self.create_publisher(PointStamped, 'nearest_obstacle', 10)
        self.dist_pub = self.create_publisher(Float32, 'obstacle_distance', 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, 10)
        self.get_logger().info('lidar_monitor prêt, écoute /scan')

    def on_scan(self, scan):
        result = nearest_obstacle(scan.ranges, scan.angle_min, scan.angle_increment,
                                  scan.range_min, scan.range_max)
        if result is None:
            return
        distance, angle = result

        point = PointStamped()
        point.header = scan.header
        point.point.x = distance * math.cos(angle)
        point.point.y = distance * math.sin(angle)
        self.point_pub.publish(point)
        self.dist_pub.publish(Float32(data=float(distance)))

        msg = f'obstacle le plus proche : {distance:.2f} m à {math.degrees(angle):+.0f}°'
        if distance < self.warn_distance:
            self.get_logger().warn(msg, throttle_duration_sec=1.0)
        else:
            self.get_logger().info(msg, throttle_duration_sec=2.0)


def main(args=None):
    rclpy.init(args=args)
    node = LidarMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
