import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

class CmdVelScaler(Node):

    def __init__(self):
        super().__init__('cmd_vel_scaler')

        self.declare_parameter('mode', 'default')

        self.mode = self.get_parameter('mode').value

        if self.mode == 'appslam':
            self.scalel = 15.0
            self.scalea = 250.0
            self.get_logger().info("mode app slam...")
        elif self.mode == 'nav':
            self.scalel = 50.0
            self.scalea = 225.0
            self.get_logger().info("mode nav...")
        elif self.mode == 'slam':
            self.scalel = 25.0
            self.scalea = 100.0
            self.get_logger().info("mode slam...")
        else:
            self.scalel = 45.0
            self.scalea = 200.0
            self.get_logger().info("mode defalt...")

        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.listener_callback,
            10)
        self.subscription

        self.publisher_ = self.create_publisher(Twist, '/cmd_vel_bl', 10)

    def listener_callback(self, msg):
        new_msg = Twist()
        new_msg.linear.x = msg.linear.x * self.scalel
        new_msg.linear.y = msg.linear.y * self.scalel
        new_msg.linear.z = msg.linear.z * self.scalel
        new_msg.angular.x = msg.angular.x * self.scalea
        new_msg.angular.y = msg.angular.y * self.scalea
        new_msg.angular.z = msg.angular.z * self.scalea

        self.publisher_.publish(new_msg)

def main(args=None):
    rclpy.init(args=args)

    cmd_vel_scaler = CmdVelScaler()

    rclpy.spin(cmd_vel_scaler)

    cmd_vel_scaler.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()