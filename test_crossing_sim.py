import time
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String


class CrossingSimNode(Node):
    def __init__(self):
        super().__init__('crossing_sim_node')
        red_img = cv2.imread('/home/wei_siang/rover_ws/test_images/red_light.png')
        green_img = cv2.imread('/home/wei_siang/rover_ws/test_images/green_light.png')

        _, red_buf = cv2.imencode('.jpg', cv2.resize(red_img, (640, 480)))
        _, green_buf = cv2.imencode('.jpg', cv2.resize(green_img, (640, 480)))

        self.red_bytes = red_buf.tobytes()
        self.green_bytes = green_buf.tobytes()
        self.start_ts = time.monotonic()

        self.pub_cam = self.create_publisher(
            CompressedImage, '/camera/image_raw/compressed', qos_profile_sensor_data
        )
        self.sub_mode = self.create_subscription(
            String, '/nav_mode', self.mode_cb, 10
        )
        self.sub_vlm = self.create_subscription(
            String, '/vlm_status_json', self.vlm_cb, 10
        )
        self.timer = self.create_timer(0.1, self.publish_frame)  # 10 Hz

    def mode_cb(self, msg: String):
        elapsed = time.monotonic() - self.start_ts
        self.get_logger().info(f'[{elapsed:4.1f}s] /nav_mode => {msg.data}')

    def vlm_cb(self, msg: String):
        elapsed = time.monotonic() - self.start_ts
        self.get_logger().info(f'[{elapsed:4.1f}s] VLM JSON  => {msg.data}')

    def publish_frame(self):
        elapsed = time.monotonic() - self.start_ts
        msg = CompressedImage()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_link'
        msg.format = 'jpeg'

        # First 3.5s = Red light; After 3.5s = Green light
        if elapsed < 3.5:
            msg.data = self.red_bytes
        else:
            msg.data = self.green_bytes

        self.pub_cam.publish(msg)

        if elapsed > 8.5:
            self.get_logger().info('Test complete.')
            raise SystemExit


def main():
    rclpy.init()
    node = CrossingSimNode()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
