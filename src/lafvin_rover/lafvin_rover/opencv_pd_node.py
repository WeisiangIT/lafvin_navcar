import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
import cv2
import numpy as np

class OpenCVPDController(Node):
    def __init__(self):
        super().__init__('opencv_pd_controller')
        self.sub_img = self.create_subscription(
            CompressedImage, '/camera/image_raw/compressed', self.image_callback, 10)
        self.sub_stop = self.create_subscription(
            Bool, '/obstacle_stop', self.stop_callback, 10)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel_auto', 10)

        self.obstacle_stop = False
        self.prev_error = 0.0
        self.prev_time = self.get_clock().now()

        # PD tuning gains (adjust during field trials)
        self.kp = 0.004
        self.kd = 0.001
        self.base_speed = 0.25  # m/s

    def stop_callback(self, msg: Bool):
        self.obstacle_stop = msg.data

    def image_callback(self, msg: CompressedImage):
        cmd = Twist()
        if self.obstacle_stop:
            self.pub_cmd.publish(cmd)
            return

        # Decode MJPEG frame
        np_arr = np.frombuffer(msg.data, np.uint8)
        frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
        if frame is None:
            return

        h, w, _ = frame.shape
        # Crop bottom 40% of frame (ground ahead)
        roi = frame[int(h * 0.6):h, :]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

        # Concrete sidewalk mask (low saturation, medium-high brightness)
        lower_concrete = np.array([0, 0, 90])
        upper_concrete = np.array([180, 60, 230])
        mask = cv2.inRange(hsv, lower_concrete, upper_concrete)

        M = cv2.moments(mask)
        if M['m00'] > 5000:
            cx = int(M['m10'] / M['m00'])
            error = float(cx - (w // 2))

            now = self.get_clock().now()
            dt = max((now - self.prev_time).nanoseconds / 1e9, 1e-3)
            derivative = (error - self.prev_error) / dt

            cmd.linear.x = self.base_speed
            cmd.angular.z = -(self.kp * error + self.kd * derivative)
            cmd.angular.z = float(np.clip(cmd.angular.z, -1.0, 1.0))

            self.prev_error = error
            self.prev_time = now
        else:
            # Lost concrete path -> safe stop
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0

        self.pub_cmd.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = OpenCVPDController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()