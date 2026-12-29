#!/usr/bin/env python3
import os
import signal
import socket
import subprocess
import threading
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from geometry_msgs.msg import Twist, Vector3
from std_msgs.msg import Bool
from flask import Flask, render_template_string
from flask_sock import Sock

# Command to stop on BRAKE and re-run on RESUME in WSL:
AUTONOMOUS_CMD = ["python3", os.path.expanduser("~/rover_ws/scripts/laptop_ros_bridge.py")]
PI_IP = "100.75.117.9"
MOTOR_PORT = 9000

app = Flask(__name__)
sock = Sock(app)

latest_jpeg = None
frame_seq = 0
frame_cond = threading.Condition()
ros_node = None

HTML_PAGE = """
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no, viewport-fit=cover">
<meta name="mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-status-bar-style" content="black-translucent">
<title>LAFVIN 4WD Mobile HUD</title>
<style>
  * { box-sizing: border-box; user-select: none; -webkit-user-select: none; -webkit-touch-callout: none; touch-action: none; }
  html, body {
    margin: 0; padding: 0; width: 100%; height: 100dvh;
    background: #08090c; color: #e6e9ef; font-family: system-ui, -apple-system, sans-serif;
    overflow: hidden;
  }

  #cam {
    position: fixed; inset: 0; width: 100vw; height: 100dvh;
    object-fit: contain; background: #000; z-index: 1;
  }

  .fs-btn {
    position: fixed;
    top: max(12px, env(safe-area-inset-top));
    left: max(16px, env(safe-area-inset-left));
    z-index: 11;
    height: 38px; padding: 0 13px; border-radius: 19px;
    background: rgba(25, 30, 40, 0.75);
    border: 1px solid rgba(255, 255, 255, 0.18);
    color: #f0f3f8; font-size: 0.85rem; font-weight: 600;
    display: flex; align-items: center; gap: 6px;
    backdrop-filter: blur(4px); cursor: pointer;
    box-shadow: 0 4px 12px rgba(0, 0, 0, 0.45);
  }
  .fs-btn:active { background: rgba(66, 133, 244, 0.85); transform: scale(0.95); }

  .brake-btn {
    position: fixed;
    top: max(12px, env(safe-area-inset-top));
    left: 50%; transform: translateX(-50%);
    z-index: 12;
    height: 44px; padding: 0 22px; border-radius: 22px;
    background: rgba(220, 38, 38, 0.9);
    border: 2px solid #fca5a5;
    color: #ffffff; font-size: 0.95rem; font-weight: 800; letter-spacing: 0.8px;
    display: flex; align-items: center; gap: 8px;
    box-shadow: 0 0 20px rgba(220, 38, 38, 0.55);
    cursor: pointer;
  }
  .brake-btn:active { transform: translateX(-50%) scale(0.94); }
  .brake-btn.engaged {
    background: rgba(22, 163, 74, 0.94);
    border-color: #86efac;
    box-shadow: 0 0 24px rgba(34, 197, 94, 0.7);
  }

  .hud-top {
    position: fixed; top: max(12px, env(safe-area-inset-top)); right: max(16px, env(safe-area-inset-right));
    z-index: 10; font-size: 0.85rem; font-weight: 600; letter-spacing: 0.5px;
    color: rgba(255, 255, 255, 0.85); background: rgba(15, 18, 24, 0.55);
    padding: 8px 12px; border-radius: 20px; backdrop-filter: blur(4px);
    border: 1px solid rgba(255, 255, 255, 0.12);
  }

  .rotate-hint {
    display: none; position: fixed; top: 64px; left: 50%; transform: translateX(-50%);
    z-index: 12; font-size: 0.78rem; color: #8be9fd; background: rgba(15, 18, 24, 0.75);
    padding: 5px 12px; border-radius: 14px; white-space: nowrap;
  }
  @media (orientation: portrait) { .rotate-hint { display: block; } }

  .joy-zone {
    position: fixed;
    left: max(28px, env(safe-area-inset-left));
    bottom: max(26px, env(safe-area-inset-bottom));
    width: 156px; height: 156px; z-index: 10;
    border-radius: 50%;
    background: radial-gradient(circle, rgba(38, 43, 54, 0.72) 0%, rgba(22, 25, 32, 0.82) 70%);
    border: 2px solid rgba(255, 255, 255, 0.14);
    box-shadow: 0 0 28px rgba(0, 0, 0, 0.65);
    display: flex; align-items: center; justify-content: center;
  }
  .chev {
    position: absolute; color: #3a7bd5; font-size: 14px; font-weight: 900; opacity: 0.75; pointer-events: none;
  }
  .chev.up { top: 10px; }
  .chev.down { bottom: 10px; }
  .chev.left { left: 12px; }
  .chev.right { right: 12px; }

  .joy-knob {
    width: 62px; height: 62px; border-radius: 50%;
    background: radial-gradient(circle at 35% 35%, #5b9cf6, #2d5fa8);
    box-shadow: 0 0 20px rgba(74, 144, 226, 0.75), inset 0 2px 4px rgba(255, 255, 255, 0.35);
    transform: translate(0px, 0px);
    transition: transform 0.06s ease-out;
    pointer-events: none;
  }
  .joy-knob.dragging { transition: none; }

  .cam-pad {
    position: fixed;
    right: max(28px, env(safe-area-inset-right));
    bottom: max(26px, env(safe-area-inset-bottom));
    width: 164px; height: 164px; z-index: 10;
    display: grid;
    grid-template-columns: repeat(3, 50px);
    grid-template-rows: repeat(3, 50px);
    gap: 7px;
    align-items: center; justify-items: center;
  }
  .cam-btn {
    width: 50px; height: 50px; border-radius: 50%;
    background: rgba(42, 46, 56, 0.78);
    border: 1.5px solid rgba(255, 255, 255, 0.16);
    color: #f0f3f8; font-size: 1.25rem; font-weight: 600;
    display: flex; align-items: center; justify-content: center;
    backdrop-filter: blur(4px); cursor: pointer;
    box-shadow: 0 4px 12px rgba(0, 0, 0, 0.45);
  }
  .cam-btn:active, .cam-btn.active {
    background: rgba(66, 133, 244, 0.85);
    border-color: #8ab4f8;
    transform: scale(0.92);
  }
</style>
</head>
<body>
  <canvas id="cam" width="640" height="480"></canvas>

  <button class="fs-btn" id="fs-btn">⛶ Fullscreen</button>
  <button class="brake-btn" id="brake-btn">🛑 BRAKE</button>
  <div class="rotate-hint">Rotate phone to landscape for best control</div>
  <div class="hud-top" id="hud">FPS: 0 | Connecting...</div>

  <div class="joy-zone" id="joy-zone">
    <span class="chev up">▲</span>
    <span class="chev down">▼</span>
    <span class="chev left">◀</span>
    <span class="chev right">▶</span>
    <div class="joy-knob" id="joy-knob"></div>
  </div>

  <div class="cam-pad">
    <div></div>
    <button class="cam-btn" data-pan="0" data-tilt="1" id="cam-up">↑</button>
    <div></div>
    <button class="cam-btn" data-pan="1" data-tilt="0" id="cam-left">←</button>
    <button class="cam-btn" id="cam-reset">↻</button>
    <button class="cam-btn" data-pan="-1" data-tilt="0" id="cam-right">→</button>
    <div></div>
    <button class="cam-btn" data-pan="0" data-tilt="-1" id="cam-down">↓</button>
    <div></div>
  </div>

<script>
  const canvas = document.getElementById('cam');
  const ctx = canvas.getContext('2d');
  const hudEl = document.getElementById('hud');
  const fsBtn = document.getElementById('fs-btn');
  const brakeBtn = document.getElementById('brake-btn');

  async function toggleFullscreen() {
    const docEl = document.documentElement;
    const isFs = document.fullscreenElement || document.webkitFullscreenElement;
    try {
      if (!isFs) {
        if (docEl.requestFullscreen) await docEl.requestFullscreen({ navigationUI: 'hide' });
        else if (docEl.webkitRequestFullscreen) docEl.webkitRequestFullscreen();
        if (screen.orientation && screen.orientation.lock) {
          screen.orientation.lock('landscape').catch(() => {});
        }
      } else {
        if (document.exitFullscreen) await document.exitFullscreen();
        else if (document.webkitExitFullscreen) document.webkitExitFullscreen();
      }
    } catch (_) {
      window.scrollTo(0, 1);
    }
  }

  function updateFsLabel() {
    const isFs = document.fullscreenElement || document.webkitFullscreenElement;
    fsBtn.textContent = isFs ? '✕ Exit Full' : '⛶ Fullscreen';
  }
  fsBtn.addEventListener('click', toggleFullscreen);
  document.addEventListener('fullscreenchange', updateFsLabel);
  document.addEventListener('webkitfullscreenchange', updateFsLabel);

  const proto = location.protocol === 'https:' ? 'wss://' : 'ws://';
  let decoding = false, frames = 0, fps = 0, vidConnected = false, ctrlConnected = false;

  setInterval(() => {
    fps = frames;
    frames = 0;
    hudEl.textContent = (vidConnected && ctrlConnected) ? `FPS: ${fps}` : 'DISCONNECTED';
  }, 1000);

  const wsVid = new WebSocket(proto + location.host + '/ws/video');
  wsVid.binaryType = 'blob';
  wsVid.onopen = () => { vidConnected = true; };
  wsVid.onclose = () => { vidConnected = false; };
  wsVid.onmessage = async (event) => {
    if (decoding) return;
    decoding = true;
    try {
      const bmp = await createImageBitmap(event.data);
      if (canvas.width !== bmp.width || canvas.height !== bmp.height) {
        canvas.width = bmp.width;
        canvas.height = bmp.height;
      }
      ctx.drawImage(bmp, 0, 0);
      bmp.close();
      frames++;
    } catch (_) {}
    decoding = false;
  };

  const wsCtrl = new WebSocket(proto + location.host + '/ws/ctrl');
  wsCtrl.onopen = () => { ctrlConnected = true; };
  wsCtrl.onclose = () => { ctrlConnected = false; };

  function sendCtrl(msg, priority = false) {
    if (wsCtrl.readyState === WebSocket.OPEN) {
      if (priority || wsCtrl.bufferedAmount < 64) {
        wsCtrl.send(msg);
      }
    }
  }

  // --- BRAKE (Kill Script) / RESUME (Re-run Script) ---
  let estopEngaged = false;
  function setEstop(engaged) {
    estopEngaged = engaged;
    if (estopEngaged) {
      stopDriveLoop();
      brakeBtn.classList.add('engaged');
      brakeBtn.textContent = '▶ RESUME';
      sendCtrl('E:1', true);
    } else {
      brakeBtn.classList.remove('engaged');
      brakeBtn.textContent = '🛑 BRAKE';
      sendCtrl('E:0', true);
    }
  }

  brakeBtn.addEventListener('pointerdown', (e) => {
    e.preventDefault();
    e.stopPropagation();
    setEstop(!estopEngaged);
  });

  // --- Left Analog Touch Joystick ---
  const joyZone = document.getElementById('joy-zone');
  const joyKnob = document.getElementById('joy-knob');
  const maxRadius = 48;
  let activeTouchId = null;
  let curLin = 0, curAng = 0, isDriving = false, driveTimer = null;

  function startDriveLoop() {
    if (estopEngaged || isDriving) return;
    isDriving = true;
    sendCtrl(`D:${curLin},${curAng}`);
    driveTimer = setInterval(() => {
      if (isDriving && !estopEngaged) {
        sendCtrl(`D:${curLin},${curAng}`);
      }
    }, 50);
  }

  function stopDriveLoop() {
    isDriving = false;
    clearInterval(driveTimer);
    driveTimer = null;
    curLin = 0;
    curAng = 0;
    joyKnob.classList.remove('dragging');
    joyKnob.style.transform = 'translate(0px, 0px)';
    sendCtrl('D:0,0', true);
    setTimeout(() => { if (!isDriving) sendCtrl('D:0,0', true); }, 35);
  }

  function updateJoystickState(clientX, clientY) {
    const rect = joyZone.getBoundingClientRect();
    const cx = rect.left + rect.width / 2;
    const cy = rect.top + rect.height / 2;
    let dx = clientX - cx;
    let dy = clientY - cy;
    const dist = Math.hypot(dx, dy);
    if (dist > maxRadius) {
      dx = (dx / dist) * maxRadius;
      dy = (dy / dist) * maxRadius;
    }
    joyKnob.style.transform = `translate(${dx}px, ${dy}px)`;

    const normX = Math.abs(dx / maxRadius) < 0.12 ? 0 : (dx / maxRadius);
    const normY = Math.abs(dy / maxRadius) < 0.12 ? 0 : (-dy / maxRadius);

    curLin = parseFloat((normY * 0.7).toFixed(2));
    curAng = parseFloat((-normX * 1.2).toFixed(2));
  }

  joyZone.addEventListener('touchstart', (e) => {
    e.preventDefault();
    if (activeTouchId === null && e.changedTouches.length > 0) {
      const t = e.changedTouches[0];
      activeTouchId = t.identifier;
      joyKnob.classList.add('dragging');
      updateJoystickState(t.clientX, t.clientY);
      startDriveLoop();
    }
  }, { passive: false });

  window.addEventListener('touchmove', (e) => {
    if (activeTouchId === null) return;
    for (const t of e.changedTouches) {
      if (t.identifier === activeTouchId) {
        updateJoystickState(t.clientX, t.clientY);
        break;
      }
    }
  }, { passive: false });

  function handleTouchEnd(e) {
    if (activeTouchId === null) return;
    for (const t of e.changedTouches) {
      if (t.identifier === activeTouchId) {
        activeTouchId = null;
        stopDriveLoop();
        break;
      }
    }
  }
  window.addEventListener('touchend', handleTouchEnd);
  window.addEventListener('touchcancel', handleTouchEnd);

  let mouseDragging = false;
  joyZone.addEventListener('mousedown', (e) => {
    mouseDragging = true;
    joyKnob.classList.add('dragging');
    updateJoystickState(e.clientX, e.clientY);
    startDriveLoop();
  });
  window.addEventListener('mousemove', (e) => { if (mouseDragging) updateJoystickState(e.clientX, e.clientY); });
  window.addEventListener('mouseup', () => { if (mouseDragging) { mouseDragging = false; stopDriveLoop(); } });

  // --- Laptop WASD + Spacebar Brake ---
  const heldKeys = new Set();
  function recomputeKeyboardDrive() {
    let lin = 0, ang = 0;
    if (heldKeys.has('w') || heldKeys.has('arrowup')) lin += 0.5;
    if (heldKeys.has('s') || heldKeys.has('arrowdown')) lin -= 0.5;
    if (heldKeys.has('a') || heldKeys.has('arrowleft')) ang += 1.0;
    if (heldKeys.has('d') || heldKeys.has('arrowright')) ang -= 1.0;

    joyKnob.style.transform = `translate(${-ang * 32}px, ${-lin * 64}px)`;
    if (lin !== 0 || ang !== 0) {
      curLin = lin;
      curAng = ang;
      startDriveLoop();
    } else {
      stopDriveLoop();
    }
  }

  window.addEventListener('keydown', (e) => {
    const k = e.key.toLowerCase();
    if (k === ' ') { e.preventDefault(); heldKeys.clear(); setEstop(!estopEngaged); return; }
    if (['w', 'a', 's', 'd', 'arrowup', 'arrowdown', 'arrowleft', 'arrowright'].includes(k) && !heldKeys.has(k)) {
      heldKeys.add(k);
      recomputeKeyboardDrive();
    }
  });
  window.addEventListener('keyup', (e) => {
    const k = e.key.toLowerCase();
    if (heldKeys.has(k)) {
      heldKeys.delete(k);
      recomputeKeyboardDrive();
    }
  });
  window.addEventListener('blur', () => { heldKeys.clear(); stopDriveLoop(); });

  // --- Right Camera Pan/Tilt Controls ---
  let panAngle = 90, tiltAngle = 90, camTimer = null;
  function sendCameraAngle() {
    sendCtrl(`C:${panAngle},${tiltAngle}`, true);
  }

  document.querySelectorAll('.cam-btn[data-pan]').forEach(btn => {
    const dPan = parseInt(btn.dataset.pan, 10) * 5;
    const dTilt = parseInt(btn.dataset.tilt, 10) * 5;
    const step = () => {
      panAngle = Math.max(0, Math.min(180, panAngle + dPan));
      tiltAngle = Math.max(0, Math.min(180, tiltAngle + dTilt));
      sendCameraAngle();
    };
    const start = (e) => {
      e.preventDefault();
      btn.classList.add('active');
      step();
      clearInterval(camTimer);
      camTimer = setInterval(step, 80);
    };
    const end = (e) => {
      e.preventDefault();
      btn.classList.remove('active');
      clearInterval(camTimer);
      camTimer = null;
    };
    btn.addEventListener('touchstart', start, { passive: false });
    btn.addEventListener('touchend', end, { passive: false });
    btn.addEventListener('touchcancel', end, { passive: false });
    btn.addEventListener('mousedown', start);
    btn.addEventListener('mouseup', end);
    btn.addEventListener('mouseleave', end);
  });

  const resetBtn = document.getElementById('cam-reset');
  const doReset = (e) => {
    e.preventDefault();
    panAngle = 90;
    tiltAngle = 90;
    sendCameraAngle();
  };
  resetBtn.addEventListener('touchstart', doReset, { passive: false });
  resetBtn.addEventListener('click', doReset);
</script>
</body>
</html>
"""

class WebDashboardNode(Node):
    def __init__(self):
        super().__init__('ros_web_dashboard')
        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.cam_pub = self.create_publisher(Vector3, '/camera/gimbal', 10)
        self.estop_pub = self.create_publisher(Bool, '/estop', latched_qos)
        self.sub = self.create_subscription(
            CompressedImage,
            '/camera/image_raw/compressed',
            self.comp_cb,
            qos_profile_sensor_data
        )

        self.udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.proc_lock = threading.Lock()
        self.managed_proc = None
        self.start_managed_script()

    def start_managed_script(self):
        with self.proc_lock:
            if self.managed_proc is not None and self.managed_proc.poll() is None:
                return
            self.get_logger().info(f"Starting script in WSL: {' '.join(AUTONOMOUS_CMD)}")
            self.managed_proc = subprocess.Popen(
                AUTONOMOUS_CMD,
                start_new_session=True
            )

    def stop_managed_script(self):
        # 1. Immediately halt Pi motors directly via UDP
        try:
            self.udp_sock.sendto(b"0.000,0.000", (PI_IP, MOTOR_PORT))
        except Exception:
            pass

        # 2. Terminate the running script cleanly
        with self.proc_lock:
            if self.managed_proc is not None and self.managed_proc.poll() is None:
                self.get_logger().warning("BRAKE pressed: Terminating running script...")
                try:
                    os.killpg(os.getpgid(self.managed_proc.pid), signal.SIGTERM)
                    self.managed_proc.wait(timeout=2.0)
                except Exception:
                    try:
                        os.killpg(os.getpgid(self.managed_proc.pid), signal.SIGKILL)
                    except Exception:
                        pass
            self.managed_proc = None

    def comp_cb(self, msg):
        global latest_jpeg, frame_seq
        raw_bytes = bytes(msg.data)
        with frame_cond:
            latest_jpeg = raw_bytes
            frame_seq += 1
            frame_cond.notify_all()

    def publish_vel(self, lin, ang):
        msg = Twist()
        msg.linear.x = float(lin)
        msg.angular.z = float(ang)
        self.cmd_pub.publish(msg)

    def publish_cam(self, pan, tilt):
        msg = Vector3()
        msg.x = float(pan)
        msg.y = float(tilt)
        self.cam_pub.publish(msg)

    def handle_estop(self, engaged):
        msg = Bool()
        msg.data = bool(engaged)
        self.estop_pub.publish(msg)
        if engaged:
            self.publish_vel(0.0, 0.0)
            self.stop_managed_script()
        else:
            self.start_managed_script()

def enable_tcp_nodelay(ws):
    try:
        ws.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    except Exception:
        pass

@app.route('/')
def index():
    return render_template_string(HTML_PAGE)

@sock.route('/ws/video')
def ws_video(ws):
    enable_tcp_nodelay(ws)
    last_sent = -1
    try:
        while True:
            with frame_cond:
                frame_cond.wait_for(lambda: frame_seq != last_sent, timeout=0.5)
                data = latest_jpeg
                last_sent = frame_seq
            if data:
                ws.send(data)
    except Exception:
        pass

@sock.route('/ws/ctrl')
def ws_ctrl(ws):
    enable_tcp_nodelay(ws)
    try:
        while True:
            msg = ws.receive()
            if msg is None:
                break
            if ros_node is None:
                continue
            if msg.startswith('D:'):
                lin_s, ang_s = msg[2:].split(',', 1)
                ros_node.publish_vel(float(lin_s), float(ang_s))
            elif msg.startswith('C:'):
                pan_s, tilt_s = msg[2:].split(',', 1)
                ros_node.publish_cam(float(pan_s), float(tilt_s))
            elif msg.startswith('E:'):
                ros_node.handle_estop(msg[2:].strip() == '1')
    finally:
        if ros_node is not None:
            ros_node.publish_vel(0.0, 0.0)

def main():
    global ros_node
    rclpy.init()
    ros_node = WebDashboardNode()
    threading.Thread(target=rclpy.spin, args=(ros_node,), daemon=True).start()
    try:
        app.run(host='0.0.0.0', port=5000, threaded=True)
    finally:
        ros_node.stop_managed_script()
        ros_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
