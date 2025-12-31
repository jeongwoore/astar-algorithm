import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from math import pow, atan2, sqrt, sin, cos, pi
from rcl_interfaces.msg import SetParametersResult
import numpy as np


class PurePursuit(Node):
    def __init__(self):
        super().__init__('pure_pursuit_param_node')

        self.declare_parameter('goal_x', 0.0)
        self.declare_parameter('goal_y', 0.0)
        self.add_on_set_parameters_callback(self.parameter_callback)

        self.goal_x = self.get_parameter('goal_x').value
        self.goal_y = self.get_parameter('goal_y').value

        self.lookahead_distance = 0.5
        self.linear_velocity = 0.2
        self.goal_tolerance = 0.3

        self.path = [[self.goal_x, self.goal_y]]
        self.current_waypoint_index = 0

        self.obstacle_distance_threshold = 0.4
        self.obstacle_detected = False

        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)

        self.pose_subscriber = self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self.pose_callback,
            10
        )

        self.scan_subscriber = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.is_localized = False

        self.timer = self.create_timer(0.5, self.control_loop)
        self.get_logger().info("Pure Pursuit + Obstacle Avoidance Node Started!")

    def parameter_callback(self, params):
        for param in params:
            if param.name == 'goal_x':
                self.goal_x = param.value
                self.get_logger().info(f'goal_x updated: {self.goal_x}')
            elif param.name == 'goal_y':
                self.goal_y = param.value
                self.get_logger().info(f'goal_y updated: {self.goal_y}')

        self.path = [[self.goal_x, self.goal_y]]
        self.current_waypoint_index = 0
        return SetParametersResult(successful=True)
        
    def pose_callback(self, msg):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation
        self.current_yaw = atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )
        self.is_localized = True

    def scan_callback(self, msg):
        angle_range = 20 * pi / 180.0

        ranges = np.array(msg.ranges)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment

        front_indices = np.where(
            (angles > -angle_range) & (angles < angle_range)
        )

        front_ranges = ranges[front_indices]
        front_ranges = front_ranges[np.isfinite(front_ranges)]

        if len(front_ranges) > 0 and np.min(front_ranges) < self.obstacle_distance_threshold:
            self.obstacle_detected = True
        else:
            self.obstacle_detected = False

    def control_loop(self):
        if not self.is_localized:
            return

        if self.obstacle_detected:
            cmd = Twist()
            cmd.linear.x = 0.0
            cmd.angular.z = 0.6
            self.publisher_.publish(cmd)
            self.get_logger().info("Obstacle detected! Turning left.")
            return

        if self.current_waypoint_index >= len(self.path):
            self.stop_robot()
            return

        goal_x, goal_y = self.path[self.current_waypoint_index]

        dx = goal_x - self.current_x
        dy = goal_y - self.current_y
        distance = sqrt(dx * dx + dy * dy)

        if distance < self.goal_tolerance:
            self.get_logger().info(f"Waypoint {self.current_waypoint_index} reached!")
            self.current_waypoint_index += 1
            return

        target_angle = atan2(dy, dx)
        alpha = target_angle - self.current_yaw

        if alpha > pi:
            alpha -= 2.0 * pi
        elif alpha < -pi:
            alpha += 2.0 * pi

        angular_velocity = self.linear_velocity * (2.0 * sin(alpha)) / distance

        cmd = Twist()
        cmd.linear.x = self.linear_velocity
        cmd.angular.z = max(min(angular_velocity, 1.0), -1.0)

        self.publisher_.publish(cmd)

    def stop_robot(self):
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.angular.z = 0.0
        self.publisher_.publish(cmd)
        self.get_logger().info("Goal reached. Robot stopped.")

def main(args=None):
    rclpy.init(args=args)
    node = PurePursuit()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
