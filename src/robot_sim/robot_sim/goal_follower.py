"""Nœud goal_follower (F4) : rejoint un point cible en évitant les obstacles.

Machine à états (robot_sim.control.Navigator), exécutée à control_rate Hz :

    VERS_CIBLE --(obstacle devant < safe_distance)--> EVITEMENT
    EVITEMENT  --(voie libre)----------------------> DEGAGEMENT
    DEGAGEMENT --(escape_time écoulé)--------------> VERS_CIBLE
    *          --(distance < goal_tolerance)-------> ATTEINT

- VERS_CIBLE : contrôleur proportionnel sur la distance et l'erreur de cap.
- EVITEMENT  : on tourne (côté choisi une fois, le plus dégagé) en ralentissant.
- DEGAGEMENT : on avance tout droit un court instant pour dépasser le bord
  de l'obstacle, sinon le robot se remettrait face à lui.

Abonnements :
    /odom (nav_msgs/Odometry), /scan (sensor_msgs/LaserScan)
    /goal_pose (geometry_msgs/PoseStamped) : nouvelle cible, par exemple
        avec l'outil « 2D Goal Pose » de RViz.
Publications :
    /cmd_vel (geometry_msgs/Twist)
    /robot_state (std_msgs/String)
    /goal_distance (std_msgs/Float32)
    /goal_markers (visualization_msgs/MarkerArray) : cible + état dans RViz.
"""
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String
from visualization_msgs.msg import Marker, MarkerArray

from robot_sim.control import (AVOID, ESCAPE, GO, Navigator, REACHED,
                               yaw_from_quaternion)
from robot_sim.obstacle_avoider import read_sectors

STATE_COLORS = {
    GO: (0.2, 0.6, 1.0),
    AVOID: (1.0, 0.5, 0.0),
    ESCAPE: (1.0, 0.85, 0.0),
    REACHED: (0.1, 0.8, 0.2),
}


class GoalFollower(Node):

    def __init__(self):
        super().__init__('goal_follower')
        p = self.declare_parameter
        self.nav = Navigator(
            goal=(p('goal_x', 5.0).value, p('goal_y', 0.0).value),
            tolerance=p('goal_tolerance', 0.15).value,
            k_lin=p('k_linear', 0.5).value,
            k_ang=p('k_angular', 1.5).value,
            max_lin=p('max_linear_speed', 0.3).value,
            max_ang=p('max_angular_speed', 1.0).value,
            safe=p('safe_distance', 0.7).value,
            stop=p('stop_distance', 0.35).value,
            escape_time=p('escape_time', 1.5).value)
        self.half = p('front_half_angle', 0.8).value
        self.frame = p('odom_frame', 'odom').value
        rate = p('control_rate', 10.0).value

        self.pose = None      # (x, y, yaw)
        self.scan = None

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.state_pub = self.create_publisher(String, 'robot_state', 10)
        self.dist_pub = self.create_publisher(Float32, 'goal_distance', 10)
        self.marker_pub = self.create_publisher(MarkerArray, 'goal_markers', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, 10)
        self.create_subscription(PoseStamped, 'goal_pose', self.on_goal, 10)
        self.create_timer(1.0 / rate, self.step)
        self.get_logger().info(
            f'goal_follower : cible ({self.nav.goal[0]:.2f}, {self.nav.goal[1]:.2f})')

    # --- Callbacks -------------------------------------------------------
    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                     yaw_from_quaternion(q.x, q.y, q.z, q.w))

    def on_scan(self, msg):
        self.scan = msg

    def on_goal(self, msg):
        self.nav.set_goal((msg.pose.position.x, msg.pose.position.y))
        self.get_logger().info(
            f'nouvelle cible ({self.nav.goal[0]:.2f}, {self.nav.goal[1]:.2f})')

    # --- Boucle de contrôle ---------------------------------------------
    def step(self):
        if self.pose is None or self.scan is None:
            return
        x, y, yaw = self.pose
        front, left, right = read_sectors(self.scan, self.half)
        t = self.get_clock().now().nanoseconds * 1e-9
        previous = self.nav.state
        v, w, distance = self.nav.step(x, y, yaw, front, left, right, t)
        if self.nav.state != previous:
            self.get_logger().info(f'{previous} -> {self.nav.state}')

        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.cmd_pub.publish(cmd)
        self.state_pub.publish(String(data=self.nav.state))
        self.dist_pub.publish(Float32(data=float(distance)))
        self.publish_markers(distance)

    # --- Visualisation RViz ---------------------------------------------
    def publish_markers(self, distance):
        stamp = self.get_clock().now().to_msg()
        r, g, b = STATE_COLORS[self.nav.state]

        goal = Marker()
        goal.header.frame_id = self.frame
        goal.header.stamp = stamp
        goal.ns, goal.id = 'goal', 0
        goal.type = Marker.CYLINDER
        goal.pose.position.x, goal.pose.position.y = self.nav.goal
        goal.pose.position.z = 0.01
        goal.pose.orientation.w = 1.0
        goal.scale.x = goal.scale.y = 2 * self.nav.tolerance
        goal.scale.z = 0.02
        goal.color.r, goal.color.g, goal.color.b, goal.color.a = 0.1, 0.8, 0.2, 0.6

        text = Marker()
        text.header.frame_id = 'base_link'
        text.header.stamp = stamp
        text.ns, text.id = 'state', 1
        text.type = Marker.TEXT_VIEW_FACING
        text.pose.position.z = 0.5
        text.pose.orientation.w = 1.0
        text.scale.z = 0.18
        text.text = f'{self.nav.state}  ({distance:.2f} m)'
        text.color.r, text.color.g, text.color.b, text.color.a = r, g, b, 1.0

        self.marker_pub.publish(MarkerArray(markers=[goal, text]))

    def stop_robot(self):
        self.cmd_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = GoalFollower()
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
