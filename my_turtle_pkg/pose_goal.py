import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from math import atan2

class PoseGoalListener(Node):
    def __init__(self):
        super().__init__('step2_pose_goal')
        
        self.current_pose = [0.0, 0.0]
        self.current_yaw = 0.0
        self.goal_pose = [0.0, 0.0]

        self.sub_pose = self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self.pose_callback,
            10
        )
        
        self.sub_goal = self.create_subscription(
            PoseStamped,
            '/goal_pose',
            self.goal_callback,
            10
        )

    def pose_callback(self, msg):
        self.current_pose = [msg.pose.pose.position.x, msg.pose.pose.position.y]
        
        q = msg.pose.pose.orientation
        
        self.current_yaw = atan2(2.0*(q.w*q.z + q.x*q.y), 1.0-2.0*(q.y*q.y + q.z*q.z))
        
        self.get_logger().info(f"Current: {self.current_pose}, Yaw: {self.current_yaw:.2f}")

    def goal_callback(self, msg):
        self.goal_pose = [msg.pose.position.x, msg.pose.position.y]
        self.get_logger().info(f"New Goal: {self.goal_pose}")

def main(args=None):
    rclpy.init(args=args)
    node = PoseGoalListener()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()