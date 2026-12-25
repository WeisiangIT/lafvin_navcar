import time
import json
import base64
import urllib.request
import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

JSON_SCHEMA = {
    "type": "object",
    "properties": {
        "scene": {"type": "string", "enum": ["concrete_walkway", "crosswalk_approach", "park_entrance", "other"]},
        "signal": {"type": "string", "enum": ["red", "green", "none"]},
        "countdown_sec": {"type": ["integer", "null"]},
        "crosswalk_clear": {"type": "boolean"}
    },
    "required": ["scene", "signal", "countdown_sec", "crosswalk_clear"]
}


class VlmSupervisorNode(Node):
    def __init__(self):
        super().__init__('vlm_supervisor_node')
        self.declare_parameter('ollama_url', 'http://127.0.0.1:11434/api/chat')
        self.declare_parameter('model_name', 'qwen3.5:2b')
        self.declare_parameter('query_interval_sec', 0.5)
        self.declare_parameter('green_buffer_sec', 1.0)

        self.ollama_url = self.get_parameter('ollama_url').value
        self.model_name = self.get_parameter('model_name').value
        self.query_interval = self.get_parameter('query_interval_sec').value
        self.green_buffer = self.get_parameter('green_buffer_sec').value

        self.latest_raw_bytes = None
        self.saw_red_before_green = False
        self.green_first_seen_ts = None
        self.current_mode = 'CONCRETE'

        self.sub_cam = self.create_subscription(
            CompressedImage,
            '/camera/image_raw/compressed',
            self.cam_callback,
            qos_profile_sensor_data
        )
        self.pub_mode = self.create_publisher(String, '/nav_mode', 10)
        self.pub_vlm_raw = self.create_publisher(String, '/vlm_status_json', 10)

        self.timer = self.create_timer(self.query_interval, self.evaluate_scene)
        self.get_logger().info(f'VLM Supervisor ready ({self.model_name})')

    def cam_callback(self, msg: CompressedImage):
        self.latest_raw_bytes = bytes(msg.data)

    def _encode_latest_frame(self):
        if self.latest_raw_bytes is None:
            return None
        np_arr = np.frombuffer(self.latest_raw_bytes, np.uint8)
        frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
        if frame is None:
            return None
        frame = cv2.resize(frame, (416, 312))
        _, buf = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
        return base64.b64encode(buf.tobytes()).decode('utf-8')

    def evaluate_scene(self):
        img_b64 = self._encode_latest_frame()
        if img_b64 is None:
            return

        prompt = (
            "Inspect this Singapore sidewalk camera frame. "
            "Set scene to the walkway type, signal to the pedestrian traffic light color, "
            "countdown_sec to the glowing numeric countdown seconds (null if no digits are visible), "
            "and crosswalk_clear to true if the path/crosswalk ahead is clear of people and vehicles."
        )

        payload = {
            "model": self.model_name,
            "think": False,
            "stream": False,
            "format": JSON_SCHEMA,
            "keep_alive": -1,
            "options": {"num_ctx": 512, "num_predict": 60, "temperature": 0.0},
            "messages": [{"role": "user", "content": prompt, "images": [img_b64]}]
        }

        try:
            req = urllib.request.Request(
                self.ollama_url,
                data=json.dumps(payload).encode('utf-8'),
                headers={'Content-Type': 'application/json'}
            )
            with urllib.request.urlopen(req, timeout=10) as resp:
                raw_reply = json.loads(resp.read().decode('utf-8'))['message']['content']
            obs = json.loads(raw_reply)
        except Exception as e:
            self.get_logger().warn(f'VLM query failed, holding safe STOP: {e}')
            self.publish_mode('STOP')
            return

        raw_msg = String()
        raw_msg.data = json.dumps(obs)
        self.pub_vlm_raw.publish(raw_msg)

        scene = obs.get('scene', 'other')
        signal = obs.get('signal', 'none')
        countdown = obs.get('countdown_sec', None)
        clear = bool(obs.get('crosswalk_clear', False))
        now = time.monotonic()

        if signal == 'red':
            self.saw_red_before_green = True
            self.green_first_seen_ts = None
            self.publish_mode('STOP')

        elif signal == 'green':
            if self.green_first_seen_ts is None:
                self.green_first_seen_ts = now
            steady_elapsed = now - self.green_first_seen_ts

            timer_ok = (isinstance(countdown, int) and countdown > 13) or (
                countdown is None and self.saw_red_before_green
            )

            if steady_elapsed >= self.green_buffer and timer_ok and clear:
                self.publish_mode('CROSSWALK')
            else:
                self.publish_mode('STOP')

        else:  # signal == 'none'
            self.green_first_seen_ts = None
            if scene == 'crosswalk_approach':
                self.publish_mode('STOP')
            else:
                self.saw_red_before_green = False
                self.publish_mode('CONCRETE')

    def publish_mode(self, mode: str):
        if mode != self.current_mode:
            self.get_logger().info(f'Navigation mode: {self.current_mode} -> {mode}')
            self.current_mode = mode
        msg = String()
        msg.data = mode
        self.pub_mode.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = VlmSupervisorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
