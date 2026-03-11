import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import cv2
import numpy as np

class BallFollower(Node):

    def __init__(self):
        super().__init__('ball_follower')

        self.bridge = CvBridge()

        self.sub = self.create_subscription(
            Image,
            '/camera',
            self.image_callback,
            10)

        self.pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            10)

        self.get_logger().info("Ball follower started")

    def image_callback(self,msg):

        frame = self.bridge.imgmsg_to_cv2(msg,'bgr8')

        hsv = cv2.cvtColor(frame,cv2.COLOR_BGR2HSV)

        lower_red1 = np.array([0,120,70])
        upper_red1 = np.array([10,255,255])

        lower_red2 = np.array([170,120,70])
        upper_red2 = np.array([180,255,255])

        mask1 = cv2.inRange(hsv,lower_red1,upper_red1)
        mask2 = cv2.inRange(hsv,lower_red2,upper_red2)

        mask = mask1 + mask2

        contours,_ = cv2.findContours(mask,cv2.RETR_TREE,cv2.CHAIN_APPROX_SIMPLE)

        twist = Twist()

        if len(contours)>0:

            c = max(contours,key=cv2.contourArea)

            area = cv2.contourArea(c)

            if area>500:

                M=cv2.moments(c)

                if M["m00"]!=0:

                    cx=int(M["m10"]/M["m00"])

                    center=frame.shape[1]/2

                    error=cx-center

                    twist.linear.x=0.2
                    twist.angular.z=-error/500

        self.pub.publish(twist)

        cv2.imshow("camera",frame)
        cv2.imshow("mask",mask)
        cv2.waitKey(1)

def main():

    rclpy.init()

    node=BallFollower()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()

if __name__=="__main__":
    main()
