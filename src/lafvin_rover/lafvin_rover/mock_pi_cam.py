import os
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, CameraInfo
import cv2


class MockPiCam(Node):
    def __init__(self):
        super().__init__('mock_pi_cam')
        self.declare_parameter('video_source', '0')
        source_param = str(self.get_parameter('video_source').value)

        self.cap = None
        self.fallback_frames = []
        self.frame_idx = 0

        # Try opening video file or webcam index
        source = int(source_param) if source_param.isdigit() else source_param
        if isinstance(source, int) or os.path.exists(source):
            cap = cv2.VideoCapture(source)
            if cap.isOpened():
                self.cap = cap
                self.get_logger().info(f'MockPiCam streaming from source: {source}')

        # Fallback to saved test images (ideal inside WSL2 when no webcam/mp4 is attached)
        if self.cap is None:
            for img_path in [
                '/home/wei_siang/rover_ws/test_images/red_light.png',
                '/home/wei_siang/rover_ws/test_images/green_light.png',
            ]:
                img = cv2.imread(img_path)
                if img is not None:
                    self.fallback_frames.append(cv2.resize(img, (640, 480)))
            self.get_logger().info(
                f'No webcam/video found in WSL2; cycling {len(self.fallback_frames)} test images'
            )

        self.pub_img = self.create_publisher(
            CompressedImage, '/camera/image_raw/compressed', qos_profile_sensor_data
        )
        self.pub_info = self.create_publisher(
            CameraInfo, '/camera/camera_info', qos_profile_sensor_data
        )
        self.timer = self.create_timer(0.1, self.publish_frame)  # 10 Hz

    def publish_frame(self):
        frame = None
        if self.cap is not None:
            ret, frame = self.cap.read()
            if not ret:
                self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                return
            frame = cv2.resize(frame, (640, 480))
        elif self.fallback_frames:
            # Switch between red_light (first 4s) and green_light (next 5s) every 90 frames
            idx = 0 if (self.frame_idx % 90) < 40 else 1 % len(self.fallback_frames)
            frame = self.fallback_frames[idx]
            self.frame_idx += 1

        if frame is None:
            return

        now = self.get_clock().now().to_msg()
        msg = CompressedImage()
        msg.header.stamp = now
        msg.header.frame_id = 'camera_link'
        msg.format = 'jpeg'
        _, buf = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        msg.data = buf.tobytes()
        self.pub_img.publish(msg)

        info = CameraInfo()
        info.header = msg.header
        info.width = 640
        info.height = 480
        info.k = [500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0]
        info.p = [500.0, 0.0, 320.0, 0.0, 0.0, 500.0, 240.0, 0.0, 0.0, 0.0, 1.0, 0.0]
        self.pub_info.publish(info)


def main(args=None):
    rclpy.init(args=args)
    node = MockPiCam()
    rclpy.spin(node)
    if node.cap is not None:
        node.cap.release()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
