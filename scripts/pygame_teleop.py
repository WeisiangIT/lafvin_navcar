#!/usr/bin/env python3
import time
import pygame
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

HEARTBEAT_INTERVAL = 0.065  # ~15 Hz keepalive while holding a key (prevents Pi motor watchdog timeout)

class PygameTeleop(Node):
    def __init__(self):
        super().__init__('pygame_teleop')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.linear_speed = 0.5
        self.angular_speed = 1.0
        self.last_lin = 0.0
        self.last_ang = 0.0
        self.last_pub_time = 0.0

    def update_cmd(self, lin, ang):
        lin = float(lin)
        ang = float(ang)
        now = time.monotonic()
        state_changed = (lin != self.last_lin) or (ang != self.last_ang)
        is_moving = (lin != 0.0) or (ang != 0.0)

        # Publish immediately on any state change, and keep publishing at 15 Hz while moving
        if state_changed or (is_moving and (now - self.last_pub_time) >= HEARTBEAT_INTERVAL):
            msg = Twist()
            msg.linear.x = lin
            msg.angular.z = ang
            self.pub.publish(msg)
            self.last_lin = lin
            self.last_ang = ang
            self.last_pub_time = now

def main():
    rclpy.init()
    node = PygameTeleop()

    pygame.init()
    # Disable OS key-repeat events so holding a key never causes repeat jitter
    pygame.key.set_repeat(0)
    screen = pygame.display.set_mode((480, 270))
    pygame.display.set_caption("LAFVIN 4WD Manual Teleop (Hold WASD to Drive)")
    font = pygame.font.SysFont("monospace", 16)
    small_font = pygame.font.SysFont("monospace", 14)
    clock = pygame.time.Clock()

    held_keys = set()
    move_keys = {
        pygame.K_w, pygame.K_UP,
        pygame.K_s, pygame.K_DOWN,
        pygame.K_a, pygame.K_LEFT,
        pygame.K_d, pygame.K_RIGHT,
    }

    running = True
    try:
        while running and rclpy.ok():
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.ACTIVEEVENT:
                    # Clear held keys if window loses focus
                    if hasattr(event, 'gain') and event.gain == 0:
                        held_keys.clear()
                elif event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_ESCAPE:
                        running = False
                    elif event.key == pygame.K_SPACE:
                        held_keys.clear()
                    elif event.key == pygame.K_q:
                        node.linear_speed = round(min(node.linear_speed * 1.1, 2.0), 2)
                        node.angular_speed = round(min(node.angular_speed * 1.1, 4.0), 2)
                    elif event.key == pygame.K_e:
                        node.linear_speed = round(max(node.linear_speed * 0.9, 0.05), 2)
                        node.angular_speed = round(max(node.angular_speed * 0.9, 0.1), 2)
                    elif event.key in move_keys:
                        held_keys.add(event.key)
                elif event.type == pygame.KEYUP:
                    held_keys.discard(event.key)

            lin = 0.0
            ang = 0.0
            if pygame.K_w in held_keys or pygame.K_UP in held_keys:
                lin += node.linear_speed
            if pygame.K_s in held_keys or pygame.K_DOWN in held_keys:
                lin -= node.linear_speed
            if pygame.K_a in held_keys or pygame.K_LEFT in held_keys:
                ang += node.angular_speed
            if pygame.K_d in held_keys or pygame.K_RIGHT in held_keys:
                ang -= node.angular_speed

            node.update_cmd(lin, ang)

            # Draw live status HUD
            screen.fill((24, 26, 32))
            status = "DRIVING (Keepalive Active)" if (lin != 0.0 or ang != 0.0) else "STOPPED (Idle)"
            lines = [
                "LAFVIN 4WD - PYGAME MANUAL DRIVE",
                "--------------------------------",
                "Hold W/A/S/D or Arrows : Continuous Drive",
                "Release Key / Space    : Instant Stop",
                "Q / E                  : Speed +/- 10%",
                "ESC / Close Window     : Quit",
                "",
                f"Status       : {status}",
                f"Linear Speed : {node.linear_speed:.2f}  | Cmd: {lin:+.2f}",
                f"Angular Speed: {node.angular_speed:.2f}  | Cmd: {ang:+.2f}",
            ]
            for i, text in enumerate(lines):
                color = (100, 230, 140) if (lin != 0.0 or ang != 0.0) and i >= 7 else (225, 228, 235)
                f = font if i in (0, 8, 9) else small_font
                screen.blit(f.render(text, True, color), (18, 14 + i * 24))

            pygame.display.flip()
            clock.tick(60)
    finally:
        # Send redundant stop packets on exit so UDP never misses the final halt
        for _ in range(3):
            node.update_cmd(0.0, 0.0)
            time.sleep(0.01)
        pygame.quit()
        node.destroy_node()
        rclpy.shutdown()
        print("Motors stopped and Pygame Teleop closed.")

if __name__ == '__main__':
    main()
