#!/usr/bin/env python3
import sys
import time
import select
import termios
import tty
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

HELP_MSG = """
LAFVIN 4WD Hold-to-Move WASD Teleop
-----------------------------------
   Hold W : Forward
   Hold S : Backward
   Hold A : Turn Left
   Hold D : Turn Right
   Release key (or Space) : Immediate Stop
   Q / E  : Increase / Decrease speed (+/- 10%)
   Ctrl+C : Quit
"""

HOLD_TIMEOUT = 0.35  # Bridges initial OS key-repeat delay before stopping on release

class WasdTeleop(Node):
    def __init__(self):
        super().__init__('wasd_teleop')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.linear_speed = 0.5
        self.angular_speed = 1.0
        self.last_lin = None
        self.last_ang = None

    def send_cmd(self, lin, ang, force=False):
        lin = float(lin)
        ang = float(ang)
        if force or lin != self.last_lin or ang != self.last_ang:
            msg = Twist()
            msg.linear.x = lin
            msg.angular.z = ang
            self.pub.publish(msg)
            self.last_lin = lin
            self.last_ang = ang

def get_key(settings, timeout=0.05):
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], timeout)
    key = sys.stdin.read(1) if rlist else ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key

def main():
    settings = termios.tcgetattr(sys.stdin)
    rclpy.init()
    node = WasdTeleop()
    print(HELP_MSG)
    print(f"Speed -> Linear: {node.linear_speed:.2f} | Angular: {node.angular_speed:.2f}")

    active_lin = 0.0
    active_ang = 0.0
    last_press_time = 0.0

    try:
        while rclpy.ok():
            key = get_key(settings, timeout=0.05).lower()
            now = time.monotonic()

            if key == 'w':
                active_lin, active_ang = node.linear_speed, 0.0
                last_press_time = now
            elif key == 's':
                active_lin, active_ang = -node.linear_speed, 0.0
                last_press_time = now
            elif key == 'a':
                active_lin, active_ang = 0.0, node.angular_speed
                last_press_time = now
            elif key == 'd':
                active_lin, active_ang = 0.0, -node.angular_speed
                last_press_time = now
            elif key == ' ':
                active_lin, active_ang = 0.0, 0.0
                last_press_time = 0.0
            elif key == 'q':
                node.linear_speed = round(min(node.linear_speed * 1.1, 2.0), 2)
                node.angular_speed = round(min(node.angular_speed * 1.1, 4.0), 2)
                print(f"\rSpeed -> Linear: {node.linear_speed:.2f} | Angular: {node.angular_speed:.2f}   ", end='', flush=True)
            elif key == 'e':
                node.linear_speed = round(max(node.linear_speed * 0.9, 0.05), 2)
                node.angular_speed = round(max(node.angular_speed * 0.9, 0.1), 2)
                print(f"\rSpeed -> Linear: {node.linear_speed:.2f} | Angular: {node.angular_speed:.2f}   ", end='', flush=True)
            elif key == '\x03':  # Ctrl+C
                break

            if active_lin != 0.0 or active_ang != 0.0:
                if (now - last_press_time) > HOLD_TIMEOUT:
                    active_lin, active_ang = 0.0, 0.0

            node.send_cmd(active_lin, active_ang)
    finally:
        node.send_cmd(0.0, 0.0, force=True)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()
        print("\nStopped and exited.")

if __name__ == '__main__':
    main()
