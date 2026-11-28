# ros lib
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from geometry_msgs.msg import Twist
from sensor_msgs.msg import CompressedImage, LaserScan, Image
from cv_bridge import CvBridge
# common lib
import os
import threading
import math
from yahboom_esp32ai_car.follow_common import *
from std_msgs.msg import Int32, Bool, UInt16

from rclpy.time import Time
import datetime


RAD2DEG = 180 / math.pi
print("import finish")
cv_edition = cv.__version__
print("cv_edition: ", cv_edition)


class LineDetect(Node):
    def __init__(self, name):
        super().__init__(name)
        # create a publisher
        self.pub_cmdVel = self.create_publisher(Twist, "/cmd_vel", 1)
        self.pub_Buzzer = self.create_publisher(UInt16, "/beep", 1)
        # create a subscriber
        self.sub_JoyState = self.create_subscription(
            Bool, "/JoyState", self.JoyStateCallback, 1)
        self.sub_scan = self.create_subscription(
            LaserScan, "/scan", self.registerScan, 1)
        self.Joy_active = False
        self.img = None
        self.circle = ()
        self.hsv_range = ()
        self.Roi_init = ()
        self.warning = 1
        self.end = 0
        self.Start_state = True
        self.dyn_update = False
        self.Buzzer_state = False
        self.select_flags = False
        self.Track_state = 'identify'
        self.windows_name = 'frame'
        self.cols, self.rows = 0, 0
        self.Mouse_XY = (0, 0)
        self.hsv_text = "/home/yahboom/yahboomcar_ws/src/yahboom_esp32ai_car/yahboom_esp32ai_car/colorHSV.text"
        self.color = color_follow()
        self.declare_param()
        self.PID_init()
        self.img_flip = False
        self.refresh = False
        self.last_stamp = None
        self.new_seconds = 0
        self.fps_seconds = 1

        # usb
        # self.capture = cv.VideoCapture(0)
        # self.timer = self.create_timer(0.001, self.on_timer)

        # esp32_wifi
        self.bridge = CvBridge()
        self.sub_img = self.create_subscription(
            CompressedImage, '/espRos/esp32camera', self.handleTopic, 1)


    def declare_param(self):
        # HSV
        self.declare_parameter("Hmin", 0)
        self.Hmin = self.get_parameter(
            'Hmin').get_parameter_value().integer_value
        self.declare_parameter("Smin", 85)
        self.Smin = self.get_parameter(
            'Smin').get_parameter_value().integer_value
        self.declare_parameter("Vmin", 126)
        self.Vmin = self.get_parameter(
            'Vmin').get_parameter_value().integer_value
        self.declare_parameter("Hmax", 9)
        self.Hmax = self.get_parameter(
            'Hmax').get_parameter_value().integer_value
        self.declare_parameter("Smax", 253)
        self.Smax = self.get_parameter(
            'Smax').get_parameter_value().integer_value
        self.declare_parameter("Vmax", 253)
        self.Vmax = self.get_parameter(
            'Vmax').get_parameter_value().integer_value
        # PID
        self.declare_parameter("Kp", 55)
        self.Kp = self.get_parameter('Kp').get_parameter_value().integer_value
        self.declare_parameter("Ki", 0)
        self.Ki = self.get_parameter('Ki').get_parameter_value().integer_value
        self.declare_parameter("Kd", 18)
        self.Kd = self.get_parameter('Kd').get_parameter_value().integer_value
        self.FollowLinePID = (self.Kp, self.Ki, self.Kd)
        # other
        self.declare_parameter("scale", 1000)
        self.scale = self.get_parameter(
            'scale').get_parameter_value().integer_value
        self.declare_parameter("LaserAngle", 30)
        self.LaserAngle = self.get_parameter(
            'LaserAngle').get_parameter_value().integer_value
        self.declare_parameter("linear", 0.2)
        self.linear = self.get_parameter(
            'linear').get_parameter_value().double_value
        self.declare_parameter("ResponseDist", 0.45)
        self.ResponseDist = self.get_parameter(
            'ResponseDist').get_parameter_value().double_value
        self.declare_parameter('refresh', False)
        self.refresh = self.get_parameter(
            'refresh').get_parameter_value().bool_value

    def PID_init(self):
        self.PID_controller = simplePID(
            [0, 0],
            [self.FollowLinePID[0] / 1.0 / (self.scale), 0],
            [self.FollowLinePID[1] / 1.0 / (self.scale), 0],
            [self.FollowLinePID[2] / 1.0 / (self.scale), 0])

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
            self.Roi_init = (self.cols[0], self.cols[1],
                             self.rows[0], self.rows[1])

    def execute(self, point_x, color_radius):
        if self.Joy_active == True:
            if self.Start_state == True:
                self.PID_init()
                self.Start_state = False
            return
        self.Start_state = True
        if color_radius == 0:
            print("Not Found")
            self.pub_cmdVel.publish(Twist())
        else:
            twist = Twist()
            b = UInt16()
            [z_Pid, _] = self.PID_controller.update(
                [(point_x - 320)*1.0/16, 0])
            if self.img_flip == True:
                twist.angular.z = -z_Pid
            else:
                twist.angular.z = +z_Pid

            twist.linear.x = self.linear
            if self.warning > 10:
                print("Obstacles ahead !!!")
                self.pub_cmdVel.publish(Twist())
                self.Buzzer_state = True
                b.data = 1
                self.pub_Buzzer.publish(b)
            else:
                if self.Buzzer_state == True:
                    b.data = 0
                    for i in range(3):
                        self.pub_Buzzer.publish(b)
                    self.Buzzer_state = False

                if abs(point_x-320) < 40:
                    # if abs(point_x-30)>40:
                    twist.angular.z = 0.0
                if self.Joy_active == False:
                    self.pub_cmdVel.publish(twist)
                else:
                    twist.angular.z = 0.0

    def process(self, rgb_img, action):

        binary = []
        rgb_img = cv.resize(rgb_img, (640, 480))

        if self.img_flip == True:
            rgb_img = cv.flip(rgb_img, 1)
        if action == 32:
            self.Track_state = 'tracking'
            print("tracking")
        elif action == ord('i') or action == 105:
            self.Track_state = "identify"
        elif action == ord('r') or action == 114:
            self.Reset()
        elif action == ord('q') or action == 113:
            self.cancel()
        if self.Track_state == 'init':
            cv.namedWindow(self.windows_name, cv.WINDOW_AUTOSIZE)
            cv.setMouseCallback(self.windows_name, self.onMouse, 0)
            if self.select_flags == True:
                cv.line(rgb_img, self.cols, self.rows, (255, 0, 0), 2)
                cv.rectangle(rgb_img, self.cols, self.rows, (0, 255, 0), 2)
                if self.Roi_init[0] != self.Roi_init[2] and self.Roi_init[1] != self.Roi_init[3]:
                    rgb_img, self.hsv_range = self.color.Roi_hsv(
                        rgb_img, self.Roi_init)
                    self.dyn_update = True

            else:
                self.Track_state = 'init'
        elif self.Track_state == "identify":
            # print(self.circle[0])
            if os.path.exists(self.hsv_text):
                self.hsv_range = read_HSV(self.hsv_text)
            else:
                self.Track_state = 'init'
        if self.Track_state != 'init' and len(self.hsv_range) != 0:
            rgb_img, binary, self.circle = self.color.line_follow(
                rgb_img, self.hsv_range)
            if self.dyn_update == True:
                write_HSV(self.hsv_text, self.hsv_range)
                self.Hmin = rclpy.parameter.Parameter(
                    'Hmin', rclpy.Parameter.Type.INTEGER, self.hsv_range[0][0])
                self.Smin = rclpy.parameter.Parameter(
                    'Smin', rclpy.Parameter.Type.INTEGER, self.hsv_range[0][1])
                self.Vmin = rclpy.parameter.Parameter(
                    'Vmin', rclpy.Parameter.Type.INTEGER, self.hsv_range[0][2])
                self.Hmax = rclpy.parameter.Parameter(
                    'Hmax', rclpy.Parameter.Type.INTEGER, self.hsv_range[1][0])
                self.Smax = rclpy.parameter.Parameter(
                    'Smax', rclpy.Parameter.Type.INTEGER, self.hsv_range[1][1])
                self.Vmax = rclpy.parameter.Parameter(
                    'Vmax', rclpy.Parameter.Type.INTEGER, self.hsv_range[1][2])

                all_new_parameters = [self.Hmin, self.Smin,
                                      self.Vmin, self.Hmax, self.Smax, self.Vmax]
                self.set_parameters(all_new_parameters)
                self.dyn_update = False
        if self.Track_state == 'tracking':
            if len(self.circle) != 0:
                threading.Thread(target=self.execute, args=(
                    self.circle[0], self.circle[2])).start()
        else:
            if self.Start_state == True:
                # self.pub_cmdVel.publish(Twist())
                self.Start_state = False
        return rgb_img, binary

	#esp_wifi
    def handleTopic(self, msg):
        self.last_stamp = msg.header.stamp  
        if self.last_stamp:
            total_secs = Time(nanoseconds=self.last_stamp.nanosec, seconds=self.last_stamp.sec).nanoseconds
            delta = datetime.timedelta(seconds=total_secs * 1e-9)
            seconds = delta.total_seconds()*100

            if self.new_seconds != 0:
                if seconds - self.new_seconds <90:
                    self.fps_seconds = seconds - self.new_seconds

            self.new_seconds = seconds

        self.get_param()
        start = time.time()
        frame = self.bridge.compressed_imgmsg_to_cv2(msg)
        frame = cv.resize(frame, (640, 480))

        action = cv.waitKey(10) & 0xFF
        frame, binary = self.process(frame, action)
        

        end = time.time()
        fps = 1 / ((end - start)+self.fps_seconds)

        text = "FPS : " + str(int(fps))
        cv.putText(frame, text, (10, 20),
                   cv.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
        if len(binary) != 0:
            cv.imshow('frame', ManyImgs(1, ([frame, binary])))
        else:
            cv.imshow('frame', frame)

        if action == ord('q') or action == 113:
            cv.destroyAllWindows()

	#usb
    '''def on_timer(self):
        self.get_param()
        ret, frame = self.capture.read()
        action = cv.waitKey(10) & 0xFF
        frame, binary = self.process(frame, action)
        start = time.time()
        fps = 1 / (start - self.end)
        text = "FPS : " + str(int(fps))
        self.end = start
        cv.putText(frame, text, (30, 30), cv.FONT_HERSHEY_SIMPLEX,
                   0.6, (100, 200, 200), 1)
        if len(binary) != 0:
            cv.imshow('frame', ManyImgs(1, ([frame, binary])))
        else:
            cv.imshow('frame', frame)
        if action == ord('q') or action == 113:
            self.capture.release()
            cv.destroyAllWindows()
    '''

    def JoyStateCallback(self, msg):
        if not isinstance(msg, Bool):
            return
        self.Joy_active = msg.data
        # self.pub_cmdVel.publish(Twist())

    def registerScan(self, scan_data):

        self.warning = 1
        if not isinstance(scan_data, LaserScan):
            return
    # 记录激光扫描并发布最近物体的位置（或指向某点）
    # Record laser scans and publish the position of the nearest object (or point)
        ranges = np.array(scan_data.ranges)
    # 按距离排序以检查从较近的点到较远的点是否是真实的东西
    # if we already have a last scan to compare to
        for i in range(len(ranges)):
            angle = (scan_data.angle_min +
                     scan_data.angle_increment * i) * RAD2DEG
    # 通过清除不需要的扇区的数据来保留有效的数据
    # Preserve valid data by clearing data from unnecessary sectors
            if abs(angle) < self.LaserAngle:
                if ranges[i] > 0.2:
                    if ranges[i] < self.ResponseDist:
                        self.warning += 1

    def Reset(self):
        self.PID_init()
        self.Track_state = 'init'
        self.hsv_range = ()
        self.Joy_active = False
        self.Mouse_XY = (0, 0)
        self.pub_cmdVel.publish(Twist())
        self.pub_Buzzer.publish(UInt16())
        print("Reset succes!!!")

    def get_param(self):
        # hsv
        self.Hmin = self.get_parameter(
            'Hmin').get_parameter_value().integer_value
        self.Smin = self.get_parameter(
            'Smin').get_parameter_value().integer_value
        self.Vmin = self.get_parameter(
            'Vmin').get_parameter_value().integer_value
        self.Hmax = self.get_parameter(
            'Hmax').get_parameter_value().integer_value
        self.Smax = self.get_parameter(
            'Smax').get_parameter_value().integer_value
        self.Vmax = self.get_parameter(
            'Vmax').get_parameter_value().integer_value
        # kpi
        self.Kd = self.get_parameter('Kd').get_parameter_value().integer_value
        self.Ki = self.get_parameter('Ki').get_parameter_value().integer_value
        self.Kp = self.get_parameter('Kp').get_parameter_value().integer_value
        self.FollowLinePID = (self.Kp, self.Ki, self.Kd)
        #
        self.scale = self.get_parameter(
            'scale').get_parameter_value().integer_value
        self.LaserAngle = self.get_parameter(
            'LaserAngle').get_parameter_value().integer_value
        self.linear = self.get_parameter(
            'linear').get_parameter_value().double_value
        self.ResponseDist = self.get_parameter(
            'ResponseDist').get_parameter_value().double_value
        self.refresh = self.get_parameter(
            'refresh').get_parameter_value().bool_value


def main():
    rclpy.init()
    linedetect = LineDetect("follow_line")
    print("start it")
	
    try:
        rclpy.spin(linedetect)
    except KeyboardInterrupt:
        pass
    finally:
        linedetect.destroy_node()
        rclpy.shutdown()
