import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from geometry_msgs.msg import Twist
from sensor_msgs.msg import CompressedImage, LaserScan, Image
from yahboomcar_msgs.msg import Position
from cv_bridge import CvBridge
import os
import threading
import math
from yahboom_esp32ai_car.astra_common import *
from yahboomcar_msgs.msg import Position
from rclpy.time import Time
import datetime
import cv2 as cv
import time

print("import finish")
cv_edition = cv.__version__
print("cv_edition: ", cv_edition)

class Color_Tracker_Node(Node):
    def __init__(self, name):
        super().__init__(name)
        # Create a pub
        self.pub_cmdVel = self.create_publisher(Twist, '/cmd_vel', 10)
        # Create a sub
        self.sub_img = self.create_subscription(
            CompressedImage, '/espRos/esp32camera', self.handleTopic, 1)
        self.bridge = CvBridge()
        self.index = 2
        self.Roi_init = ()
        self.hsv_range = ()
        self.end = 0
        self.circle = (0, 0, 0)
        self.point_pose = (0, 0, 0)
        self.dyn_update = True
        self.Start_state = True
        self.select_flags = False
        self.gTracker_state = False
        self.windows_name = 'frame'
        self.Track_state = 'identify'
        self.color = color_follow()
        self.cols, self.rows = 0, 0
        self.Mouse_XY = (0, 0)

        self.hsv_text = "/home/yahboom/yahboomcar_ws/src/yahboom_esp32ai_car/yahboom_esp32ai_car/colorHSV.text"
        self.minDist = 1500
        self.Center_x = 0
        self.Center_y = 0
        self.Center_r = 0
        self.Center_prevx = 0
        self.Center_prevr = 0
        self.prev_time = 0
        self.prev_dist = 0
        self.prev_angular = 0
        self.Joy_active = False
        self.Robot_Run = False
        self.img_flip = False
        self.dist = []
        self.encoding = ['8UC3']
        self.declare_param()
        print("init done")
        self.PID_init()
        self.frame_count = 0
        self.start_time = self.get_clock().now()


    def PID_init(self):
        self.lian_pid = simplePID(
            [0, 0],
            [self.linear_PID[0] / float(self.scale), self.angular_PID[0] / float(self.scale)],
            [self.linear_PID[1] / float(self.scale), self.angular_PID[1] / float(self.scale)],
            [self.linear_PID[2] / float(self.scale), self.angular_PID[2] / float(self.scale)])

    def process(self, rgb_img, action):
        rgb_img = cv.resize(rgb_img, (640, 480))
        binary = []
        if action == 32: self.Track_state = 'tracking'  # space
        elif action == ord('i') or action == ord('I'): self.Track_state = "identify"
        elif action == ord('r') or action == ord('R'): self.Reset()
        elif action == ord('q') or action == ord('Q'): self.cancel()
        if self.Track_state == 'init':
            cv.namedWindow(self.windows_name, cv.WINDOW_AUTOSIZE)
            cv.setMouseCallback(self.windows_name, self.onMouse, 0)
            if self.select_flags == True:
                cv.line(rgb_img, self.cols, self.rows, (255, 0, 0), 2)
                cv.rectangle(rgb_img, self.cols, self.rows, (0, 255, 0), 2)
                if self.Roi_init[0] != self.Roi_init[2] and self.Roi_init[1] != self.Roi_init[3]:
                    rgb_img, self.hsv_range = self.color.Roi_hsv(rgb_img, self.Roi_init)
                    self.gTracker_state = True
                    self.dyn_update = True
                else: self.Track_state = 'init'
        elif self.Track_state == "identify":
            if os.path.exists(self.hsv_text): self.hsv_range = read_HSV(self.hsv_text)
            else: self.Track_state = 'init'
        if self.Track_state != 'init':
            if len(self.hsv_range) != 0:
                rgb_img, binary, self.circle = self.color.object_follow(rgb_img, self.hsv_range)
                if self.dyn_update == True:
                    write_HSV(self.hsv_text, self.hsv_range)
                    self.Hmin = rclpy.parameter.Parameter('Hmin', rclpy.Parameter.Type.INTEGER, self.hsv_range[0][0])
                    self.Smin = rclpy.parameter.Parameter('Smin', rclpy.Parameter.Type.INTEGER, self.hsv_range[0][1])
                    self.Vmin = rclpy.parameter.Parameter('Vmin', rclpy.Parameter.Type.INTEGER, self.hsv_range[0][2])
                    self.Hmax = rclpy.parameter.Parameter('Hmax', rclpy.Parameter.Type.INTEGER, self.hsv_range[1][0])
                    self.Smax = rclpy.parameter.Parameter('Smax', rclpy.Parameter.Type.INTEGER, self.hsv_range[1][1])
                    self.Vmax = rclpy.parameter.Parameter('Vmax', rclpy.Parameter.Type.INTEGER, self.hsv_range[1][2])
                    all_new_parameters = [self.Hmin, self.Smin, self.Vmin, self.Hmax, self.Smax, self.Vmax]
                    self.set_parameters(all_new_parameters)

                    self.dyn_update = False
        if self.Track_state == 'tracking':
            self.Start_state = True
            if self.circle[2] != 0: threading.Thread(
                target=self.execute, args=(self.circle[0], self.circle[1], self.circle[2])).start()
            if self.point_pose[0] != 0 and self.point_pose[1] != 0: threading.Thread(
                target=self.execute, args=(self.point_pose[0], self.point_pose[1], self.point_pose[2])).start()
        else:
            if self.Start_state == True:
                self.pub_cmdVel.publish(Twist())
                self.Start_state = False
        return rgb_img, binary

    def execute(self, x, y, z):
        if self.Joy_active == True:
            if self.Start_state == True:
                self.PID_init()
                self.Start_state = False
            return
        self.Start_state = True
        if z == 0:
            print("Not Found")
            self.pub_cmdVel.publish(Twist())
        else:
            # Initialize twist object
            twist = Twist()

            # twist.linear.x = self.linear
            [x_Pid, z_Pid] = self.lian_pid.update([(z - 130) / 10,(x - 320) * 1.0 / 8])
            if self.img_flip == True:
                twist.angular.z = -z_Pid
            else:
                twist.angular.z = +z_Pid

            #print("z_Pid:{:.2f}, x_Pid:{:.2f},x:{:.2f},z:{:.2f}".format(z_Pid, x_Pid, x, z))
            print("z_Pid:{:.2f}, x:{:.2f}".format(z_Pid, x))

            if abs(x - 320) < 40 or z_Pid > 1.0 or z_Pid < -1.0:
                if 0<z_Pid <2.0:z_Pid=z_Pid/2
                elif -2.0<z_Pid <0:z_Pid=z_Pid/2
                else:
                    twist.angular.z = 0.0

            self.pub_cmdVel.publish(twist)

    def declare_param(self):
        self.declare_parameter("linear_Kp",20)
        self.linear_Kp = self.get_parameter('linear_Kp').get_parameter_value().integer_value
        self.declare_parameter("linear_Ki",0)
        self.linear_Ki = self.get_parameter('linear_Ki').get_parameter_value().integer_value
        self.declare_parameter("linear_Kd",10)
        self.linear_Kd = self.get_parameter('linear_Kd').get_parameter_value().integer_value
        self.linear_PID = (self.linear_Kp, self.linear_Ki, self.linear_Kd)
        self.declare_parameter("angular_Kp",55)
        self.angular_Kp = self.get_parameter('angular_Kp').get_parameter_value().integer_value
        self.declare_parameter("angular_Ki",0)
        self.angular_Ki = self.get_parameter('angular_Ki').get_parameter_value().integer_value
        self.declare_parameter("angular_Kd",20)
        self.angular_Kd = self.get_parameter('angular_Kd').get_parameter_value().integer_value
        self.angular_PID = (self.angular_Kp, self.angular_Ki, self.angular_Kd)
        self.declare_parameter("scale",1000)
        self.scale = self.get_parameter('scale').get_parameter_value().integer_value
        self.declare_parameter("minDistance",1.0)
        self.minDistance = self.get_parameter('minDistance').get_parameter_value().double_value
        
        self.declare_parameter('angular_speed_limit',5.0)
        self.angular_speed_limit = self.get_parameter('angular_speed_limit').get_parameter_value().double_value
        
        #hsv
        self.declare_parameter("Hmin",0)
        self.Hmin = self.get_parameter('Hmin').get_parameter_value().integer_value
        self.declare_parameter("Smin",85)
        self.Smin = self.get_parameter('Smin').get_parameter_value().integer_value
        self.declare_parameter("Vmin",126)
        self.Vmin = self.get_parameter('Vmin').get_parameter_value().integer_value
        self.declare_parameter("Hmax",9)
        self.Hmax = self.get_parameter('Hmax').get_parameter_value().integer_value
        self.declare_parameter("Smax",253)
        self.Smax = self.get_parameter('Smax').get_parameter_value().integer_value
        self.declare_parameter("Vmax",253)
        self.Vmax = self.get_parameter('Vmax').get_parameter_value().integer_value
        self.declare_parameter('refresh',False)
        self.refresh = self.get_parameter('refresh').get_parameter_value().bool_value
    def get_param(self):
        # hsv
        self.Hmin = self.get_parameter('Hmin').get_parameter_value().integer_value
        self.Smin = self.get_parameter('Smin').get_parameter_value().integer_value
        self.Vmin = self.get_parameter('Vmin').get_parameter_value().integer_value
        self.Hmax = self.get_parameter('Hmax').get_parameter_value().integer_value
        self.Smax = self.get_parameter('Smax').get_parameter_value().integer_value
        self.Vmax = self.get_parameter('Vmax').get_parameter_value().integer_value
        self.refresh = self.get_parameter('refresh').get_parameter_value().bool_value

        # pid
        self.linear_Kp = self.get_parameter('linear_Kp').get_parameter_value().integer_value
        self.linear_Ki = self.get_parameter('linear_Ki').get_parameter_value().integer_value
        self.linear_Kd = self.get_parameter('linear_Kd').get_parameter_value().integer_value
        self.angular_Kp = self.get_parameter('angular_Kp').get_parameter_value().integer_value
        self.angular_Ki = self.get_parameter('angular_Ki').get_parameter_value().integer_value
        self.angular_Kd = self.get_parameter('angular_Kd').get_parameter_value().integer_value
        self.scale = self.get_parameter('scale').get_parameter_value().integer_value
        self.minDistance = self.get_parameter('minDistance').get_parameter_value().double_value

        self.linear_PID = (self.linear_Kp, self.linear_Ki, self.linear_Kd)
        self.angular_PID = (self.angular_Kp, self.angular_Ki, self.angular_Kd)
        self.minDist = self.minDistance * 100

    def Reset(self):
        self.PID_init()
        self.hsv_range = ()
        self.circle = (0, 0, 0)
        self.Mouse_XY = (0, 0)
        self.Track_state = 'init'
        for i in range(3):
            self.pub_cmdVel.publish(Twist())
        print("Reset succes!!!")

    def cancel(self):
        print("Shutting down this node.")
        cv.destroyAllWindows()

    def onMouse(self, event, x, y, flags, param):
        if event == 1:
            self.Track_state = 'init'
            self.select_flags = True
            self.Mouse_XY = (x, y)
        if event == 4:
            self.select_flags = False
            self.Track_state = 'mouse'
        if self.select_flags == True:
            self.cols = min(self.Mouse_XY[0], x), min(self.Mouse_XY[1], y)
            self.rows = max(self.Mouse_XY[0], x), max(self.Mouse_XY[1], y)
            self.Roi_init = (self.cols[0], self.cols[1], self.rows[0], self.rows[1])

    def handleTopic(self, msg):
        self.get_param()

        frame = self.bridge.compressed_imgmsg_to_cv2(msg)
        frame = cv.resize(frame, (640, 480))

        action = cv.waitKey(10) & 0xFF
        frame, binary = self.process(frame, action)
        if len(binary) != 0: cv.imshow('frame', ManyImgs(1, ([frame, binary])))
        else: cv.imshow('frame', frame)

        self.frame_count += 1

        current_time = self.get_clock().now()
        time_diff = (current_time - self.start_time).nanoseconds * 1e-9
        fps = self.frame_count / time_diff

        text = "FPS : " + str(int(fps))

        cv.putText(frame, text, (10, 20), cv.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
        if len(binary) != 0:
            cv.imshow('frame', ManyImgs(1, ([frame, binary])))
        else:
            cv.imshow('frame', frame)

        if action == ord('q') or action == 113:
            cv.destroyAllWindows()

def main():
    rclpy.init()
    color_tracker_node = Color_Tracker_Node("Color_Tracker_Node")
    print("start it")
    try:
        rclpy.spin(color_tracker_node)
    except KeyboardInterrupt:
        pass
    finally:
        color_tracker_node.destroy_node()
        rclpy.shutdown()