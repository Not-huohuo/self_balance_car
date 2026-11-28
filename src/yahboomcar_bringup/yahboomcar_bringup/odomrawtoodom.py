import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
class OdomRemapNode(Node):
    def __init__(self):
        super().__init__('odom_remap_node')
        self.subscription = self.create_subscription(
            Odometry,
            '/odom_raw',  # 原话题
            self.odom_callback,
            10
        )
        self.publisher = self.create_publisher(Odometry, '/odom', 10)

    def odom_callback(self, msg):
        self.publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = OdomRemapNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
