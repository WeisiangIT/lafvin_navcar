#!/usr/bin/env python3
import time
import socket
import threading
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, CompressedImage, CameraInfo
from geometry_msgs.msg import Twist, Vector3
from std_msgs.msg import Bool
from cv_bridge import CvBridge

PI_IP = "100.75.117.9"
VIDEO_PORT = 8085
MOTOR_PORT = 9000

class LaptopRosBridge(Node):
    def __init__(self):
        super().__init__('laptop_ros_bridge')
        self.bridge = CvBridge()
        self.motor_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.video_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.video_sock.bind(('0.0.0.0', 0))
        self.video_sock.settimeout(0.5)

        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.raw_pub = self.create_publisher(Image, '/camera/image_raw', qos_profile_sensor_data)
        self.comp_pub = self.create_publisher(CompressedImage, '/camera/image_raw/compressed', qos_profile_sensor_data)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/camera_info', qos_profile_sensor_data)
        self.estop_state_pub = self.create_publisher(Bool, '/estop_state', latched_qos)

        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.cam_sub = self.create_subscription(Vector3, '/camera/gimbal', self.gimbal_callback, 10)
        self.estop_sub = self.create_subscription(Bool, '/estop', self.estop_callback, latched_qos)

        self.estop_active = False
        self.publish_estop_state()

        self.latest_jpg = None
        self.lock = threading.Lock()
        self.running = True

        threading.Thread(target=self.udp_keepalive, daemon=True).start()
        threading.Thread(target=self.udp_video_receiver, daemon=True).start()
        self.get_logger().info(f"Dual-Lane Tailscale UDP Bridge (22ms buffer) | Pi: {PI_IP}:{VIDEO_PORT}")
        self.timer = self.create_timer(0.022, self.publish_frame)

    def publish_estop_state(self):
        msg = Bool()
        msg.data = self.estop_active
        self.estop_state_pub.publish(msg)

    def udp_keepalive(self):
        while self.running:
            try:
                self.video_sock.sendto(b'HELLO', (PI_IP, VIDEO_PORT))
            except Exception as e:
                self.get_logger().error(f"Keepalive error: {e}")
            time.sleep(1.0)

    def udp_video_receiver(self):
        while self.running:
            try:
                data, _ = self.video_sock.recvfrom(65535)
                if data.startswith(b'\xff\xd8'):
                    with self.lock:
                        self.latest_jpg = data
            except socket.timeout:
                pass
            except Exception as e:
                if self.running:
                    self.get_logger().error(f"UDP rx error: {e}")

    def publish_frame(self):
        with self.lock:
            jpg = self.latest_jpg
            self.latest_jpg = None

        if jpg is None:
            return

        now = self.get_clock().now().to_msg()

        comp_msg = CompressedImage()
        comp_msg.header.stamp = now
        comp_msg.header.frame_id = 'camera_link'
        comp_msg.format = 'jpeg'
        comp_msg.data = jpg
        self.comp_pub.publish(comp_msg)

        if self.raw_pub.get_subscription_count() > 0 or self.info_pub.get_subscription_count() > 0:
            frame = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
            if frame is not None:
                raw_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
                raw_msg.header.stamp = now
                raw_msg.header.frame_id = 'camera_link'
                self.raw_pub.publish(raw_msg)

                info_msg = CameraInfo()
                info_msg.header.stamp = now
                info_msg.header.frame_id = 'camera_link'
                info_msg.height, info_msg.width = frame.shape[:2]
                info_msg.distortion_model = 'plumb_bob'
                info_msg.d = [0.0, 0.0, 0.0, 0.0, 0.0]
                info_msg.k = [500.0, 0.0, 320.0,
                              0.0, 500.0, 240.0,
                              0.0, 0.0, 1.0]
                info_msg.r = [1.0, 0.0, 0.0,
                              0.0, 1.0, 0.0,
                              0.0, 0.0, 1.0]
                info_msg.p = [500.0, 0.0, 320.0, 0.0,
                              0.0, 500.0, 240.0, 0.0,
                              0.0, 0.0, 1.0, 0.0]
                self.info_pub.publish(info_msg)

    def estop_callback(self, msg: Bool):
        self.estop_active = bool(msg.data)
        self.publish_estop_state()
        if self.estop_active:
            self.motor_sock.sendto(b"0.000,0.000", (PI_IP, MOTOR_PORT))
            self.get_logger().warning("BRAKE ENGAGED: Blocking /cmd_vel")
        else:
            self.get_logger().info("BRAKE RELEASED: Resuming /cmd_vel")

    def cmd_vel_callback(self, msg: Twist):
        if self.estop_active:
            self.motor_sock.sendto(b"0.000,0.000", (PI_IP, MOTOR_PORT))
            return
        lin_x = max(-1.0, min(1.0, msg.linear.x))
        ang_z = max(-1.0, min(1.0, msg.angular.z))
        payload = f"{lin_x:.3f},{ang_z:.3f}".encode('utf-8')
        self.motor_sock.sendto(payload, (PI_IP, MOTOR_PORT))

    def gimbal_callback(self, msg: Vector3):
        pan = max(0, min(180, int(round(msg.x))))
        tilt = max(0, min(180, int(round(msg.y))))
        payload = f"CAM:{pan},{tilt}".encode('utf-8')
        self.motor_sock.sendto(payload, (PI_IP, MOTOR_PORT))

def main():
    rclpy.init()
    node = LaptopRosBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.running = False
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
