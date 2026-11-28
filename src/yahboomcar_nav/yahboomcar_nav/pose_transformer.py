import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped


class PoseRemapper(Node):
    def __init__(self):
        super().__init__('pose_remapper')
        
        self.subscription = self.create_subscription(
            PoseStamped,
            '/tracked_pose',
            self.listener_callback,
            10)
        self.subscription  # prevent unused variable warning
        
        self.publisher_ = self.create_publisher(PoseWithCovarianceStamped, '/amcl_pose', 10)

    def listener_callback(self, msg):
        new_msg = PoseWithCovarianceStamped()
        new_msg.header = msg.header
        
        new_msg.pose.pose = msg.pose
        
        zero_covariance = [0.0] * 36
        zero_covariance[0] = 0.18049801855499603  
        zero_covariance[7] = 0.21937088099228141  
        zero_covariance[35] = 0.07350346979400774  
        new_msg.pose.covariance = zero_covariance
        
        self.publisher_.publish(new_msg)


def main(args=None):
    rclpy.init(args=args)

    pose_remapper = PoseRemapper()

    rclpy.spin(pose_remapper)

    pose_remapper.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()