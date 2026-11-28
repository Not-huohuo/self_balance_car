#!/usr/bin/env python3
# encoding: utf-8
import threading
from yahboom_esp32ai_car.astra_common import *
from sensor_msgs.msg import CompressedImage, Image
from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
from rclpy.time import Time
import datetime
import queue
import cv2 as cv
import numpy as np
import time

class mono_Tracker(Node):
    def __init__(self, name):
        super().__init__(name)
        # create a publisher
        self.pub_cmdVel = self.create_publisher(Twist, "/cmd_vel", 1)
        
        self.declare_param()
        self.point_pose = (0, 0, 0)
        self.circle = (0, 0, 0)
        self.hsv_range = ()
        self.dyn_update = True
        self.select_flags = False
        self.gTracker_state = False
        self.windows_name = 'frame'
        self.cols, self.rows = 0, 0
        self.Mouse_XY = (0, 0)
        self.index = 2
        self.end = 0
        self.twist = Twist()
        self.color = color_follow()
        self.tracker_types = ['MOSSE', 'MIL', 'KCF']
        self.tracker_type = ['CSRT'] 
        self.VideoSwitch = True
        self.img_flip = False

        self.hsv_text = "/home/yahboom/yahboomcar_ws/src/yahboom_esp32ai_car/yahboom_esp32ai_car/colorHSV.text"
        self.scale = 1000
        self.PID_init()

        self.frame_count = 0
        self.start_time = self.get_clock().now()

        print("OpenCV Version: ", cv.__version__)
        self.gTracker = Tracker(tracker_type=self.tracker_type)
        self.tracker_type = self.tracker_types[self.index]
        self.Track_state = 'init'

        self.bridge = CvBridge()
        self.sub_img = self.create_subscription(
            CompressedImage, '/espRos/esp32camera', self.handleTopic, 1) 

        self.frame_queue = queue.Queue(maxsize=1)
        self.process_thread = threading.Thread(target=self.process_frames)
        self.process_thread.daemon = True
        self.process_thread.start()

    def declare_param(self):
        #PID
        self.declare_parameter("Kp", 55.0)
        self.Kp = self.get_parameter('Kp').get_parameter_value().double_value
        self.declare_parameter("Ki", 0.0)
        self.Ki = self.get_parameter('Ki').get_parameter_value().double_value
        self.declare_parameter("Kd", 20.0)
        self.Kd = self.get_parameter('Kd').get_parameter_value().double_value
        self.mono_PID = (self.Kp, self.Ki, self.Kd)
    
    def get_param(self):
        self.Kd = self.get_parameter('Kd').get_parameter_value().double_value
        self.Ki = self.get_parameter('Ki').get_parameter_value().double_value
        self.Kp = self.get_parameter('Kp').get_parameter_value().double_value
        self.mono_PID = (self.Kp, self.Ki, self.Kd)
        

    def cancel(self):     
        self.Reset()
        if self.VideoSwitch == False: self.__sub_img.unregister()
        cv.destroyAllWindows()

    def handleTopic(self, msg):
        self.get_param()
        self.end = time.time()
        frame = self.bridge.compressed_imgmsg_to_cv2(msg)
        frame = cv.resize(frame, (640, 480))
        self.frame_queue.put(frame)

    def process_frames(self):
        while True:
            if not self.frame_queue.empty():
                frame = self.frame_queue.get()
                action = cv.waitKey(10) & 0xFF
                frame, binary = self.process(frame, action)
                self.frame_count += 1
                current_time = self.get_clock().now()
                time_diff = (current_time - self.start_time).nanoseconds * 1e-9
                fps = self.frame_count / time_diff
                text = "FPS : " + str(int(fps))
                cv.putText(frame, text, (10, 20), cv.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
                cv.imshow('frame', frame)

                if action == ord('q') or action == 113:
                    cv.destroyAllWindows()
                    break

    def Reset(self):
        self.PID_init()
        self.hsv_range = ()
        self.circle = (0, 0, 0)
        self.Mouse_XY = (0, 0)
        self.Track_state = 'init'
        self.pub_cmdVel.publish(Twist())
    

    def execute(self, point_x, area):
        [z_Pid, x_Pid] = self.PID_controller.update([(point_x - 320) / 10, (area - 40) / 8])
        if self.img_flip == True:
            if area > 40 and x_Pid > 0:
                self.twist.linear.x = +x_Pid
            else:
                self.twist.linear.x = -x_Pid
            if point_x > 320 and z_Pid > 0:
                self.twist.angular.z = +z_Pid
            else:
                self.twist.angular.z = -z_Pid
        else:
            if area > 40 and x_Pid > 0:
                self.twist.linear.x = -x_Pid
            else:
                self.twist.linear.x = +x_Pid
            if point_x > 320 and z_Pid > 0:
                self.twist.angular.z = -z_Pid
            else:
                self.twist.angular.z = +z_Pid
        if z_Pid > 1.0:z_Pid=1.0
        if z_Pid < -1.0:z_Pid=-1.0
        if abs(point_x - 320) < 40:
            self.twist.angular.z = 0.0
        if 40 - 20 < area < 40 or abs(x_Pid) > 0.8:
            self.twist.linear.x = 0.0
        self.twist.linear.x = 0.0
        #print("z_Pid:{:.2f}, x_Pid:{:.2f},point_x:{:.2f},area:{:.2f}".format(z_Pid, x_Pid, point_x, area))
        print("z_Pid:{:.2f}, point_x:{:.2f}".format(z_Pid, point_x))
        self.pub_cmdVel.publish(self.twist)

    def PID_init(self):
        self.PID_controller = simplePID(
            [0, 0],
            [self.mono_PID[0] / float(self.scale), self.mono_PID[0] / float(self.scale)],
            [self.mono_PID[1] / float(self.scale), self.mono_PID[1] / float(self.scale)],
            [self.mono_PID[2] / float(self.scale), self.mono_PID[2] / float(self.scale)])

    def onMouse(self, event, x, y, flags, param):
        if event == 1:
            self.PID_init()
            self.Track_state = 'init'
            self.select_flags = True
            self.Mouse_XY = (x, y)
        if event == 4:
            self.select_flags = False
            self.Track_state = 'identify'
        if self.select_flags == True:
            self.cols = min(self.Mouse_XY[0], x), min(self.Mouse_XY[1], y)
            self.rows = max(self.Mouse_XY[0], x), max(self.Mouse_XY[1], y)
            self.Roi_init = (self.cols[0], self.cols[1], self.rows[0], self.rows[1])

    def process(self, rgb_img, action):
        if self.img_flip == True: rgb_img = cv.flip(rgb_img, 1)
        if action == 32: self.Track_state = 'tracking'
        elif action == ord('i') or action == 105: self.Track_state = "identify"
        elif action == ord('r') or action == 114: self.Reset()
        elif action == ord('q') or action == 113: self.cancel()
        if self.Track_state == 'init':
            cv.namedWindow(self.windows_name, cv.WINDOW_AUTOSIZE)
            cv.setMouseCallback(self.windows_name, self.onMouse, 0)
            if self.select_flags == True:
                cv.line(rgb_img, self.cols, self.rows, (255, 0, 0), 2)
                cv.rectangle(rgb_img, self.cols, self.rows, (0, 255, 0), 2)
                if self.Roi_init[0] != self.Roi_init[2] and self.Roi_init[1] != self.Roi_init[3]:
                    if self.tracker_type == "color": rgb_img, self.hsv_range = self.color.Roi_hsv(rgb_img, self.Roi_init)
                    self.gTracker_state = True
                    self.dyn_update = True
                else: self.Track_state = 'init'
        if self.Track_state != 'init':
            if self.tracker_type == "color" and len(self.hsv_range) != 0:
                rgb_img, binary, self.circle = self.color.object_follow(rgb_img, self.hsv_range)
                if self.dyn_update == True:
                    params = {'Hmin': self.hsv_range[0][0], 'Hmax': self.hsv_range[1][0],
                              'Smin': self.hsv_range[0][1], 'Smax': self.hsv_range[1][1],
                              'Vmin': self.hsv_range[0][2], 'Vmax': self.hsv_range[1][2]}
                    self.dyn_client.update_configuration(params)
                    self.dyn_update = False
            if self.tracker_type != "color":
                if self.gTracker_state == True:
                    Roi = (self.Roi_init[0], self.Roi_init[1], self.Roi_init[2] - self.Roi_init[0], self.Roi_init[3] - self.Roi_init[1])
                    self.gTracker = Tracker(tracker_type=self.tracker_type)
                    self.gTracker.initWorking(rgb_img, Roi)
                    self.gTracker_state = False
                rgb_img, (targBegin_x, targBegin_y), (targEnd_x, targEnd_y) = self.gTracker.track(rgb_img)
                center_x = targEnd_x / 2 + targBegin_x / 2
                center_y = targEnd_y / 2 + targBegin_y / 2
                width = targEnd_x - targBegin_x
                high = targEnd_y - targBegin_y
                area = width * high
                self.point_pose = (center_x, center_y, min(width, high))
        if self.Track_state == 'tracking':
            if self.circle[2] != 0: threading.Thread(target=self.execute, args=(self.circle[0], self.circle[1])).start()
            else:
                self.pub_cmdVel.publish(Twist())
            if self.point_pose[0] != 0 and self.point_pose[1] != 0: threading.Thread(target=self.execute, args=(self.point_pose[0], area / 100)).start()
            else:
                self.pub_cmdVel.publish(Twist())
        if self.tracker_type != "color": cv.putText(rgb_img, " Tracker", (260, 20), cv.FONT_HERSHEY_SIMPLEX, 0.75, (50, 170, 50), 2)
        return rgb_img, []

class simplePID:
    '''very simple discrete PID controller'''

    def __init__(self, target, P, I, D):
        '''Create a discrete PID controller
        each of the parameters may be a vector if they have the same length
        Args:
        target (double) -- the target value(s)
        P, I, D (double)-- the PID parameter
        '''
        # check if parameter shapes are compatabile.
        if (not (np.size(P) == np.size(I) == np.size(D)) or ((np.size(target) == 1) and np.size(P) != 1) or (
                np.size(target) != 1 and (np.size(P) != np.size(target) and (np.size(P) != 1)))):
            raise TypeError('input parameters shape is not compatable')
        self.Kp = np.array(P)
        self.Ki = np.array(I)
        self.Kd = np.array(D)
        self.last_error = 0
        self.integrator = 0
        self.timeOfLastCall = None
        self.setPoint = np.array(target)
        self.integrator_max = float('inf')

    def update(self, current_value):
        '''Updates the PID controller.
        Args:
            current_value (double): vector/number of same legth as the target given in the constructor
        Returns:
            controll signal (double): vector of same length as the target
        '''
        current_value = np.array(current_value)
        if (np.size(current_value) != np.size(self.setPoint)):
            raise TypeError('current_value and target do not have the same shape')
        if (self.timeOfLastCall is None):
            # the PID was called for the first time. we don't know the deltaT yet
            # no controll signal is applied
            self.timeOfLastCall = time.perf_counter()
            return np.zeros(np.size(current_value))
        error = self.setPoint - current_value
        P = error
        currentTime = time.perf_counter()
        deltaT = (currentTime - self.timeOfLastCall)
        # integral of the error is current error * time since last update
        self.integrator = self.integrator + (error * deltaT)
        I = self.integrator
        # derivative is difference in error / time since last update
        D = (error - self.last_error) / deltaT
        self.last_error = error
        self.timeOfLastCall = currentTime
        # return controll signal
        return self.Kp * P + self.Ki * I + self.Kd * D


def main():
    rclpy.init()
    mono_tracker = mono_Tracker("monoIdentify")
    try:
        rclpy.spin(mono_tracker)
    except KeyboardInterrupt:
        pass
    finally:
        mono_tracker.destroy_node()
        rclpy.shutdown()