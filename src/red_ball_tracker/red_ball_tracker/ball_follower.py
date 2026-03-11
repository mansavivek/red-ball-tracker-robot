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
        self.image_sub = self.create_subscription(Image, '/camera', self.image_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.get_logger().info("Red Ball Follower Started")

    def image_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # Red color ranges
        lower_red1, upper_red1 = np.array([0, 120, 70]), np.array([10, 255, 255])
        lower_red2, upper_red2 = np.array([170, 120, 70]), np.array([180, 255, 255])
        mask = cv2.inRange(hsv, lower_red1, upper_red1) + cv2.inRange(hsv, lower_red2, upper_red2)
        mask = cv2.GaussianBlur(mask, (9, 9), 0)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        twist = Twist()

        if contours:
            c = max(contours, key=cv2.contourArea)
            area = cv2.contourArea(c)

            if area > 800:
                # Calculate center of the ball
                M = cv2.moments(c)
                cx = int(M['m10']/M['m00'])
                center = frame.shape[1] / 2
                
                # ERROR CALCULATION
                # If cx > center (ball is right), error is positive.
                # We multiply by -1 because a negative angular.z turns the robot RIGHT.
                error = cx - center
                
                twist.linear.x = 0.7  # Constant forward speed
                twist.angular.z = -(float(error) / 100.0) # Control gain
                
                # Stop if we are too close (ball takes up too much of the screen)
                if area > 100000:
                    twist.linear.x = 0.0

                cv2.circle(frame, (cx, int(M['m01']/M['m00'])), 10, (0, 255, 0), -1)
            else:
                self.search_mode(twist)
        else:
            self.search_mode(twist)

        self.cmd_pub.publish(twist)
        cv2.imshow("Robot View", frame)
        cv2.imshow("Mask", mask)
        cv2.waitKey(1)

    def search_mode(self, twist):
        # Rotate in place to find the ball
        twist.linear.x = 0.0
        twist.angular.z = 0.4 

def main():
    rclpy.init()
    node = BallFollower()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
