#!/usr/bin/env python3
import json
import threading
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from geometry_msgs.msg import Twist, Vector3
from flask import Flask, render_template_string
from flask_sock import Sock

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

  /* Full-screen zero-reencode camera canvas */
  #cam {
    position: fixed; inset: 0; width: 100vw; height: 100dvh;
    object-fit: contain; background: #000; z-index: 1;
  }

  /* Top-left Fullscreen toggle button */
  .fs-btn {
    position: fixed;
    top: max(12px, env(safe-area-inset-top));
    left: max(16px, env(safe-area-inset-left));
    z-index: 11;
    height: 36px; padding: 0 13px; border-radius: 18px;
    background: rgba(25, 30, 40, 0.72);
    border: 1px solid rgba(255, 255, 255, 0.18);
    color: #f0f3f8; font-size: 0.85rem; font-weight: 600;
    display: flex; align-items: center; gap: 6px;
    backdrop-filter: blur(4px); cursor: pointer;
    box-shadow: 0 4px 12px rgba(0, 0, 0, 0.45);
  }
  .fs-btn:active { background: rgba(66, 133, 244, 0.85); transform: scale(0.95); }

  /* Minimal top-right telemetry badge */
  .hud-top {
    position: fixed; top: max(12px, env(safe-area-inset-top)); right: max(16px, env(safe-area-inset-right));
    z-index: 10; font-size: 0.85rem; font-weight: 600; letter-spacing: 0.5px;
    color: rgba(255, 255, 255, 0.85); background: rgba(15, 18, 24, 0.55);
    padding: 6px 12px; border-radius: 20px; backdrop-filter: blur(4px);
    border: 1px solid rgba(255, 255, 255, 0.12);
  }

  /* Portrait orientation prompt for phones */
  .rotate-hint {
    display: none; position: fixed; top: 56px; left: 50%; transform: translateX(-50%);
    z-index: 12; font-size: 0.78rem; color: #8be9fd; background: rgba(15, 18, 24, 0.75);
    padding: 5px 12px; border-radius: 14px; white-space: nowrap;
  }
  @media (orientation: portrait) { .rotate-hint { display: block; } }

  /* LEFT: Analog Virtual Joystick */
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

  /* RIGHT: Camera Pan/Tilt Pad */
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
  <div class="rotate-hint">Rotate phone to landscape for best control</div>
  <div class="hud-top" id="hud">FPS: 0 | Connecting...</div>

  <!-- Left Analog Joystick -->
  <div class="joy-zone" id="joy-zone">
    <span class="chev up">▲</span>
    <span class="chev down">▼</span>
    <span class="chev left">◀</span>
    <span class="chev right">▶</span>
    <div class="joy-knob" id="joy-knob"></div>
  </div>

  <!-- Right Camera Adjustment Pad -->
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

  // --- Fullscreen Toggle (Hides Android/Chrome top & bottom browser bars) ---
  async function toggleFullscreen() {
    const docEl = document.documentElement;
    const isFs = document.fullscreenElement || document.webkitFullscreenElement;
    try {
      if (!isFs) {
        if (docEl.requestFullscreen) {
          await docEl.requestFullscreen({ navigationUI: 'hide' });
        } else if (docEl.webkitRequestFullscreen) {
          docEl.webkitRequestFullscreen();
        }
        if (screen.orientation && screen.orientation.lock) {
          screen.orientation.lock('landscape').catch(() => {});
        }
      } else {
        if (document.exitFullscreen) {
          await document.exitFullscreen();
        } else if (document.webkitExitFullscreen) {
          document.webkitExitFullscreen();
        }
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

  // --- WebSocket Video + Control ---
  let decoding = false, frames = 0, fps = 0, wsConnected = false;
  setInterval(() => {
    fps = frames;
    frames = 0;
    hudEl.textContent = wsConnected ? `FPS: ${fps}` : 'DISCONNECTED';
  }, 1000);

  const proto = location.protocol === 'https:' ? 'wss://' : 'ws://';
  const ws = new WebSocket(proto + location.host + '/ws');
  ws.binaryType = 'blob';

  ws.onopen = () => { wsConnected = true; hudEl.textContent = 'FPS: 0'; };
  ws.onclose = () => { wsConnected = false; hudEl.textContent = 'DISCONNECTED'; };

  ws.onmessage = async (event) => {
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

  function sendPacket(payload) {
    if (ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify(payload));
    }
  }

  // --- Left Analog Touch Joystick ---
  const joyZone = document.getElementById('joy-zone');
  const joyKnob = document.getElementById('joy-knob');
  const maxRadius = 48;
  let activeTouchId = null;
  let curLin = 0, curAng = 0, driveTimer = null;

  function startDriveLoop() {
    sendPacket({ type: 'drive', linear: curLin, angular: curAng });
    if (!driveTimer) {
      driveTimer = setInterval(() => {
        sendPacket({ type: 'drive', linear: curLin, angular: curAng });
      }, 65);
    }
  }

  function stopDriveLoop() {
    clearInterval(driveTimer);
    driveTimer = null;
    curLin = 0;
    curAng = 0;
    joyKnob.classList.remove('dragging');
    joyKnob.style.transform = 'translate(0px, 0px)';
    sendPacket({ type: 'drive', linear: 0, angular: 0 });
  }

  function updateJoystickFromPoint(clientX, clientY) {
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

    curLin = parseFloat((normY * 0.7).toFixed(3));
    curAng = parseFloat((-normX * 1.2).toFixed(3));
    startDriveLoop();
  }

  joyZone.addEventListener('touchstart', (e) => {
    e.preventDefault();
    if (activeTouchId === null && e.changedTouches.length > 0) {
      const t = e.changedTouches[0];
      activeTouchId = t.identifier;
      joyKnob.classList.add('dragging');
      updateJoystickFromPoint(t.clientX, t.clientY);
    }
  }, { passive: false });

  window.addEventListener('touchmove', (e) => {
    if (activeTouchId === null) return;
    for (const t of e.changedTouches) {
      if (t.identifier === activeTouchId) {
        updateJoystickFromPoint(t.clientX, t.clientY);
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
    updateJoystickFromPoint(e.clientX, e.clientY);
  });
  window.addEventListener('mousemove', (e) => { if (mouseDragging) updateJoystickFromPoint(e.clientX, e.clientY); });
  window.addEventListener('mouseup', () => { if (mouseDragging) { mouseDragging = false; stopDriveLoop(); } });

  // --- Laptop WASD Keyboard Hold-to-Drive ---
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
    if (k === ' ') { e.preventDefault(); heldKeys.clear(); stopDriveLoop(); return; }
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
    sendPacket({ type: 'camera', pan: panAngle, tilt: tiltAngle });
  }

  document.querySelectorAll('.cam-btn[data-pan]').forEach(btn => {
    const dPan = parseInt(btn.dataset.pan, 10) * 4;
    const dTilt = parseInt(btn.dataset.tilt, 10) * 4;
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

  document.getElementById('cam-reset').addEventListener('click', () => {
    panAngle = 90;
    tiltAngle = 90;
    sendCameraAngle();
  });
</script>
</body>
</html>
"""

class WebDashboardNode(Node):
    def __init__(self):
        super().__init__('ros_web_dashboard')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.cam_pub = self.create_publisher(Vector3, '/camera/gimbal', 10)
        self.sub = self.create_subscription(
            CompressedImage,
            '/camera/image_raw/compressed',
            self.comp_cb,
            qos_profile_sensor_data
        )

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

@app.route('/')
def index():
    return render_template_string(HTML_PAGE)

@sock.route('/ws')
def ws_handler(ws):
    stop_evt = threading.Event()
    def sender():
        last_sent = -1
        while not stop_evt.is_set():
            with frame_cond:
                frame_cond.wait_for(lambda: frame_seq != last_sent or stop_evt.is_set(), timeout=0.5)
                if stop_evt.is_set():
                    break
                data = latest_jpeg
                last_sent = frame_seq
            if data:
                try:
                    ws.send(data)
                except Exception:
                    break
    threading.Thread(target=sender, daemon=True).start()

    try:
        while True:
            msg = ws.receive()
            if msg is None:
                break
            data = json.loads(msg)
            if ros_node is None:
                continue
            if data.get('type') == 'camera':
                ros_node.publish_cam(data.get('pan', 90), data.get('tilt', 90))
            else:
                ros_node.publish_vel(data.get('linear', 0.0), data.get('angular', 0.0))
    finally:
        stop_evt.set()
        with frame_cond:
            frame_cond.notify_all()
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
        ros_node.publish_vel(0.0, 0.0)
        ros_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
