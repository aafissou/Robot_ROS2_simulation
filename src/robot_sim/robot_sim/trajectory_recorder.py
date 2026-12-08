"""Nœud trajectory_recorder : trace le chemin parcouru par le robot.

Abonnements :
    /odom (nav_msgs/Odometry)
Publications :
    /trajectory (nav_msgs/Path) : affichable dans RViz.
Paramètres :
    min_step (0.05 m) : distance minimale entre deux points enregistrés.
    max_points (5000) : taille maximale du tracé.
"""
import math

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.node import Node


class TrajectoryRecorder(Node):

    def __init__(self):
        super().__init__('trajectory_recorder')
        self.min_step = self.declare_parameter('min_step', 0.05).value
        self.max_points = self.declare_parameter('max_points', 5000).value
        self.path = Path()
        self.pub = self.create_publisher(Path, 'trajectory', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)

    def on_odom(self, msg):
        p = msg.pose.pose.position
        if self.path.poses:
            last = self.path.poses[-1].pose.position
            if math.hypot(p.x - last.x, p.y - last.y) < self.min_step:
                return
        pose = PoseStamped(header=msg.header)
        pose.pose = msg.pose.pose
        self.path.header = msg.header
        self.path.poses.append(pose)
        if len(self.path.poses) > self.max_points:
            self.path.poses.pop(0)
        self.pub.publish(self.path)


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
