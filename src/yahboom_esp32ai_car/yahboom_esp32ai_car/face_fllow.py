#ros lib
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from geometry_msgs.msg import Twist
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Int32, Bool,UInt16
#common lib
import cv2
from yahboom_esp32ai_car.astra_common import *
from cv_bridge import CvBridge
from std_msgs.msg import Int32, Bool,UInt16

from rclpy.time import Time
import datetime
print("import done")


class faceTracker(Node):
    def __init__(self,name):
        super().__init__(name)
        #create the subscriber
        self.pub_cmdVel = self.create_publisher(Twist,'/cmd_vel',10)
        self.sub_JoyState = self.create_subscription(Bool,'/JoyState',  self.JoyStateCallback,1)
        self.bridge = CvBridge()
        self.minDist = 1500
        self.Center_x = 0
        self.Center_y = 0
        self.Center_r = 0
        self.Center_prevx = 0
        self.Center_prevr = 0
        self.prev_time = 0
        self.prev_dist = 0
        self.prev_angular = 0
        self.Start_state = True
        self.Joy_active = True
        self.Robot_Run = False
        self.img_flip = False
        self.dist = []
        self.encoding = ['8UC3']
        self.twist= Twist()
        self.scale = 1000
        self.end = 0
        self.declare_param()
        self.PID_init()
        self.frame_count = 0
        self.start_time = self.get_clock().now()


        #self.capture = cv.VideoCapture(0)
        #self.timer = self.create_timer(0.001, self.on_timer)

        #ESP32_wifi
        self.bridge = CvBridge()
        self.sub_img = self.create_subscription(
            CompressedImage, '/espRos/esp32camera', self.handleTopic, 1)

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
        self.declare_parameter("angular_Kp",60.0)
        self.angular_Kp = self.get_parameter('angular_Kp').get_parameter_value().double_value
        self.declare_parameter("angular_Ki",0.0)
        self.angular_Ki = self.get_parameter('angular_Ki').get_parameter_value().double_value
        self.declare_parameter("angular_Kd",10.0)
        self.angular_Kd = self.get_parameter('angular_Kd').get_parameter_value().double_value
        self.angular_PID = (self.angular_Kp, self.angular_Ki, self.angular_Kd)

        self.declare_parameter("scale",1000)
        self.scale = self.get_parameter('scale').get_parameter_value().integer_value

        self.declare_parameter("area",35)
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

    # def on_timer(self):
    #     self.get_param()
    #     global m 
    #     m=0
    #     global n
    #     n=0

    #     ret, frame = self.capture.read()
    #     action = cv.waitKey(10) & 0xFF
    #     start = time.time()
    #     fps = 1 / (start - self.end)
    #     text = "FPS : " + str(int(fps))
    #     self.end = start
    #     cv.putText(frame, text, (20, 30), cv.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 1)
    #     face_patterns = cv2.CascadeClassifier('/root/yahboomcar_ws/src/yahboomcar_astra/yahboomcar_astra/haarcascade_frontalface_default.xml')
    #     faces = face_patterns.detectMultiScale(frame , scaleFactor=1.1, minNeighbors=5, minSize=(100, 100))
    #     if len(faces)>0:
    #         for (x, y, w, h) in faces:
    #             m=x
    #             n=y
    #             cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
    #         self.execute(m,n)
    #     cv.imshow('frame', frame)
    #     if action == ord('q') or action == 113:
    #         self.capture.release()
    #         cv.destroyAllWindows()


    #ESP32_wifi
    def handleTopic(self, msg):
        self.get_param()
        global m 
        m=0
        global n
        n=0

        frame = self.bridge.compressed_imgmsg_to_cv2(msg)
        frame = cv2.resize(frame, (640, 480))

        action = cv2.waitKey(10) & 0xFF
        face_patterns = cv2.CascadeClassifier('/home/yahboom/yahboomcar_ws/src/yahboom_esp32ai_car/yahboom_esp32ai_car/haarcascade_frontalface_default.xml')
        faces = face_patterns.detectMultiScale(frame , scaleFactor=1.1, minNeighbors=5, minSize=(100, 100))
        if len(faces)>0:
            for (x, y, w, h) in faces:
                m=x
                n=y
                cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
            self.execute(m,w*h/1000)
        else:
            self.pub_cmdVel.publish(Twist())
        
        self.frame_count += 1
        current_time = self.get_clock().now()
        time_diff = (current_time - self.start_time).nanoseconds * 1e-9
        fps = self.frame_count / time_diff
        
        text = "FPS : " + str(int(fps))
        cv2.putText(frame, text, (10,20), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0,255,255), 2)
        cv2.imshow('frame', frame)

        if action == ord('q') or action == 113:
            cv2.destroyAllWindows()
        elif action == ord('r') or action == 114:
            print("Reset")
            self.update_pid_parameters()

        

    def update_pid_parameters(self):
        self.PID_controller.Kp = np.array([self.angular_Kp / float(self.scale), self.linear_Kp / float(self.scale)])
        self.PID_controller.Ki = np.array([self.angular_Ki / float(self.scale), self.linear_Ki / float(self.scale)])
        self.PID_controller.Kd = np.array([self.angular_Kd / float(self.scale), self.linear_Kd / float(self.scale)])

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

    def execute(self, point_x, area):
        [z_Pid, x_Pid] = self.PID_controller.update([(point_x - 320)/10, (area - self.area)/2])
        if area == 0:
            print("Not Found Face")
            self.pub_cmdVel.publish(Twist())
        
        if self.img_flip == True:
            if area >self.area and x_Pid >0:
                self.twist.linear.x = +x_Pid
            else:
                self.twist.linear.x = -x_Pid
            if point_x > 320 and z_Pid > 0:
                self.twist.angular.z = +z_Pid
            else:
                self.twist.angular.z = -z_Pid
        else:
            if area >self.area and x_Pid >0:
                self.twist.linear.x = -x_Pid
            else:
                self.twist.linear.x = +x_Pid
            if point_x > 320 and z_Pid > 0:
                self.twist.angular.z = -z_Pid
            else:
                self.twist.angular.z = +z_Pid
        if abs(point_x-320) < 40:
            self.twist.angular.z = 0.0
        if self.area-20 < area < self.area or abs(x_Pid)>0.8:
            self.twist.linear.x = 0.0
        self.twist.linear.x = 0.0
        print("z_Pid:{:.2f}, x_Pid:{:.2f},point_x:{:.2f},area:{:.2f}".format(z_Pid,x_Pid,point_x,area))
        self.pub_cmdVel.publish(self.twist)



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
        #rospy.loginfo('P:{}, I:{}, D:{}'.format(P, I, D))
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
    face_Tracker = faceTracker("FaceTracker")
    try:
        rclpy.spin(face_Tracker)
    except KeyboardInterrupt:
        pass
    finally:
        face_Tracker.destroy_node()
        rclpy.shutdown()








