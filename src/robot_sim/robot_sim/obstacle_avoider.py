"""Nœud obstacle_avoider (F3) : avance, ralentit, tourne ou s'arrête.

Comportement réactif autonome (« errance ») : le robot avance tout droit et
contourne les obstacles du côté le plus dégagé.

Abonnements :
    /scan (sensor_msgs/LaserScan)
Publications :
    /cmd_vel (geometry_msgs/Twist)
    /robot_state (std_msgs/String) : AVANCE, CONTOURNE ou ARRET
Paramètres :
    safe_distance (0.7 m), stop_distance (0.35 m),
    linear_speed (0.25 m/s), angular_speed (0.8 rad/s),
    front_half_angle (0.8 rad) : demi-ouverture du secteur avant.
"""
from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from robot_sim.control import avoidance_command, sector_min


def read_sectors(scan, front_half_angle):
    """Distances minimales devant, à gauche et à droite du robot."""
    args = (scan.ranges, scan.angle_min, scan.angle_increment,
            scan.range_min, scan.range_max)
    front = sector_min(*args, -front_half_angle, front_half_angle)
    left = sector_min(*args, front_half_angle, 1.6)
    right = sector_min(*args, -1.6, -front_half_angle)
    return front, left, right


class ObstacleAvoider(Node):

    def __init__(self):
        super().__init__('obstacle_avoider')
        self.safe = self.declare_parameter('safe_distance', 0.7).value
        self.stop = self.declare_parameter('stop_distance', 0.35).value
        self.lin = self.declare_parameter('linear_speed', 0.25).value
        self.ang = self.declare_parameter('angular_speed', 0.8).value
        self.half = self.declare_parameter('front_half_angle', 0.8).value
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.state_pub = self.create_publisher(String, 'robot_state', 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, 10)
        self.last_state = None
        self.get_logger().info('obstacle_avoider démarré')

    def on_scan(self, scan):
        front, left, right = read_sectors(scan, self.half)
        v, w, state = avoidance_command(front, left, right, self.safe, self.stop,
                                        self.lin, self.ang)
        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = w
        self.cmd_pub.publish(cmd)
        self.state_pub.publish(String(data=state))
        if state != self.last_state:
            self.get_logger().info(f'{state} (avant {front:.2f} m)')
            self.last_state = state

    def stop_robot(self):
        self.cmd_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoider()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop_robot()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
