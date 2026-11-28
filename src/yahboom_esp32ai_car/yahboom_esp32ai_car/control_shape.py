#!/usr/bin/env python3
# encoding: utf-8
import threading
import cv2 as cv
import numpy as np
from yahboom_esp32ai_car.media_library import *
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, Bool,UInt16
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CompressedImage

from rclpy.time import Time
import datetime

class ShapeCtrlArm(Node):
    def __init__(self,name):
        super().__init__(name)
        #create the subscriber
        self.sub_JoyState = self.create_subscription(Bool,'/JoyState',  self.JoyStateCallback,1)
        self.linearx = self.angularz = 0
        self.car_status = True
        self.stop_status = 0
        self.locking = False
        self.pose_detector = Holistic()
        self.hand_detector = HandDetector()
        self.pTime = self.index = 0
        self.media_ros = Media_ROS()
        self.event = threading.Event()
        self.event.set()
        self.Joy_active = True
        self.declare_param()
        self.PID_init()
        print("init done")

    def declare_param(self):
        #linear PID
        self.declare_parameter("linear_Kp",20.0)
        self.linear_Kp = self.get_parameter('linear_Kp').get_parameter_value().double_value
        self.declare_parameter("linear_Ki",0.0)
        self.linear_Ki = self.get_parameter('linear_Ki').get_parameter_value().double_value
        self.declare_parameter("linear_Kd",35.0)
        self.linear_Kd = self.get_parameter('linear_Kd').get_parameter_value().double_value
        self.linear_PID = (self.linear_Kp, self.linear_Ki, self.linear_Kd)

        #angular PID
        self.declare_parameter("angular_Kp",55.0)
        self.angular_Kp = self.get_parameter('angular_Kp').get_parameter_value().double_value
        self.declare_parameter("angular_Ki",0.0)
        self.angular_Ki = self.get_parameter('angular_Ki').get_parameter_value().double_value
        self.declare_parameter("angular_Kd",20.0)
        self.angular_Kd = self.get_parameter('angular_Kd').get_parameter_value().double_value
        self.angular_PID = (self.angular_Kp, self.angular_Ki, self.angular_Kd)

        self.declare_parameter("scale",1000)
        self.scale = self.get_parameter('scale').get_parameter_value().integer_value

        self.declare_parameter("area",55)
        self.area = self.get_parameter('area').get_parameter_value().integer_value

    def get_param(self):
        self.linear_Kp = self.get_parameter('linear_Kp').get_parameter_value().integer_value
        self.linear_Ki = self.get_parameter('linear_Ki').get_parameter_value().integer_value
        self.linear_Kd = self.get_parameter('linear_Kd').get_parameter_value().integer_value
        self.angular_Kp = self.get_parameter('angular_Kp').get_parameter_value().integer_value
        self.angular_Ki = self.get_parameter('angular_Ki').get_parameter_value().integer_value
        self.angular_Kd = self.get_parameter('angular_Kd').get_parameter_value().integer_value
        self.scale = self.get_parameter('scale').get_parameter_value().integer_value
        self.area = self.get_parameter('area').get_parameter_value().integer_value
        self.linear_PID = (self.linear_Kp, self.linear_Ki, self.linear_Kd)
        self.angular_PID = (self.angular_Kp, self.angular_Ki, self.angular_Kd)
    def PID_init(self):
        self.PID_controller = simplePID(
            [0, 0],
            [self.angular_PID[0] / float(self.scale), self.linear_PID[0] / float(self.scale)],
            [self.angular_PID[1] / float(self.scale), self.linear_PID[1] / float(self.scale)],
            [self.angular_PID[2] / float(self.scale), self.linear_PID[2] / float(self.scale)])
            
    def JoyStateCallback(self, msg):
        if not isinstance(msg, Bool): return
        self.Joy_active = msg.data
        self.pub_cmdVel.publish(Twist())
    def process(self, frame):
        self.get_param()
        frame = cv.flip(frame, 1)
        if self.media_ros.Joy_active:

            frame, lmList, bbox = self.hand_detector.findHands(frame)
            area = (bbox[2]-bbox[0])*(bbox[3]-bbox[1])/1000
            if len(lmList) != 0:
                threading.Thread(target=self.hand_threading, args=(lmList[9][1],area)).start()
            else:self.media_ros.pub_vel(0.0, 0.0,0.0)

        self.media_ros.pub_imgMsg(frame)
        return frame

    def hand_threading(self, point_x,area):
        if self.event.is_set():
            
            self.event.clear()
            self.stop_status = 0
            self.index = 0
            
            self.hand_detector.draw = True
            self.arm_status = False

            [z_Pid, x_Pid] = self.PID_controller.update([(point_x - 320)/10, (area - self.area)/2])
            if area == 0:
                print("Not Found Hand")
                self.pub_cmdVel.publish(Twist())
            if area >self.area and x_Pid >0:
                self.linearx = -x_Pid
            else:
                self.linearx = +x_Pid
            if point_x > 320 and z_Pid > 0:
                self.angularz = +z_Pid
            else:
                self.angularz = -z_Pid
            if abs(point_x-320) < 40:
                self.angularz = 0.0
            if self.area-20 < area < self.area or abs(x_Pid)>0.8:
                self.linearx = 0.0
            self.linearx = 0.0
            print("z_Pid:{:.2f}, x_Pid:{:.2f},point_x:{:.2f},area:{:.2f}".format(z_Pid,x_Pid,point_x,area))
            self.media_ros.pub_vel(self.linearx, 0.0,self.angularz)
            self.event.set()


class MY_Picture(Node):
    def __init__(self, name):
        super().__init__(name)
        self.bridge = CvBridge()
        self.sub_img = self.create_subscription(
            CompressedImage, '/espRos/esp32camera', self.handleTopic, 1)
        
        self.frame_count = 0
        self.start_time = self.get_clock().now()

        self.shape_ctrl_arm = ShapeCtrlArm('shapectrlarm')


        

    def handleTopic(self, msg):
        frame = self.bridge.compressed_imgmsg_to_cv2(msg)
        frame = cv.resize(frame, (640, 480))
        cv.waitKey(10)
        frame = self.shape_ctrl_arm.process(frame)

        self.frame_count += 1
        current_time = self.get_clock().now()
        time_diff = (current_time - self.start_time).nanoseconds * 1e-9
        fps = self.frame_count / time_diff

        text = "FPS : " + str(int(fps))
        cv.putText(frame, text, (10,20), cv.FONT_HERSHEY_SIMPLEX, 0.8, (0,255,255), 2)
        cv.imshow('frame', frame)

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
       # rospy.loginfo('P:{}, I:{}, D:{}'.format(P, I, D))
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
    esp_img = MY_Picture("My_Picture")
    print("start it")
    try:
        rclpy.spin(esp_img)
    except KeyboardInterrupt:
        pass
    finally:
        esp_img.destroy_node()
        rclpy.shutdown()
