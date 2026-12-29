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

  /* 8-Sector Fixed Steering Pad */
  .joy-zone {
    position: fixed;
    left: max(24px, env(safe-area-inset-left));
    bottom: max(22px, env(safe-area-inset-bottom));
    width: 174px; height: 174px; z-index: 10;
    border-radius: 26px;
    background: rgba(18, 22, 30, 0.78);
    border: 2px solid rgba(255, 255, 255, 0.16);
    box-shadow: 0 0 28px rgba(0, 0, 0, 0.7);
    backdrop-filter: blur(4px);
    display: grid;
    grid-template-columns: repeat(3, 1fr);
    grid-template-rows: repeat(3, 1fr);
    gap: 4px;
    padding: 6px;
  }

  .sector {
    border-radius: 12px;
    background: rgba(38, 45, 58, 0.62);
    border: 1px solid rgba(255, 255, 255, 0.08);
    color: rgba(215, 228, 248, 0.8);
    font-size: 13px; font-weight: 800;
    display: flex; flex-direction: column; align-items: center; justify-content: center;
    line-height: 1.05;
    pointer-events: none;
    transition: background 0.06s, border-color 0.06s, color 0.06s;
  }
  .sector small { font-size: 8.5px; font-weight: 700; opacity: 0.75; letter-spacing: 0.3px; }
  .sector.active {
    background: rgba(59, 130, 246, 0.85);
    border-color: #93c5fd;
    color: #ffffff;
    box-shadow: 0 0 12px rgba(59, 130, 246, 0.65);
  }
  .sector-center {
    border-radius: 50%;
    background: rgba(15, 18, 25, 0.55);
    border: 1px dashed rgba(255, 255, 255, 0.15);
    pointer-events: none;
  }

  .joy-knob {
    position: absolute;
    left: 50%; top: 50%;
    width: 52px; height: 52px; margin-left: -26px; margin-top: -26px;
    border-radius: 50%;
    background: radial-gradient(circle at 35% 35%, #60a5fa, #1d4ed8);
    box-shadow: 0 0 18px rgba(59, 130, 246, 0.8), inset 0 2px 4px rgba(255, 255, 255, 0.4);
    transform: translate(0px, 0px);
    transition: transform 0.07s ease-out;
    pointer-events: none;
    z-index: 3;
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
  <div class="hud-top" id="hud">FPS: 0 | STOP</div>

  <div class="joy-zone" id="joy-zone">
    <div class="sector" id="sec-FL">↖<small>FWD-L</small></div>
    <div class="sector" id="sec-F">▲<small>FWD</small></div>
    <div class="sector" id="sec-FR">↗<small>FWD-R</small></div>
    <div class="sector" id="sec-L">◀<small>LEFT</small></div>
    <div class="sector-center"></div>
    <div class="sector" id="sec-R">▶<small>RIGHT</small></div>
    <div class="sector" id="sec-RL">↙<small>REV-L</small></div>
    <div class="sector" id="sec-RVS">▼<small>REV</small></div>
    <div class="sector" id="sec-RR">↘<small>REV-R</small></div>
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
  let activeSectorName = 'STOP';

  setInterval(() => {
    fps = frames;
    frames = 0;
    hudEl.textContent = (vidConnected && ctrlConnected) ? `FPS: ${fps} | ${activeSectorName}` : 'DISCONNECTED';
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
      if (priority || wsCtrl.bufferedAmount === 0) {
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

  // --- 8 Fixed Directional Sectors (Exact 0.00 angular on F and RVS) ---
  const SECTORS = {
    STOP: { id: null,      lin:  0.00, ang:  0.00, kx:   0, ky:   0 },
    F:    { id: 'sec-F',   lin:  0.60, ang:  0.00, kx:   0, ky: -52 },
    FR:   { id: 'sec-FR',  lin:  0.55, ang: -0.85, kx:  52, ky: -52 },
    R:    { id: 'sec-R',   lin:  0.00, ang: -1.00, kx:  52, ky:   0 },
    RR:   { id: 'sec-RR',  lin: -0.55, ang:  0.85, kx:  52, ky:  52 },
    RVS:  { id: 'sec-RVS', lin: -0.60, ang:  0.00, kx:   0, ky:  52 },
    RL:   { id: 'sec-RL',  lin: -0.55, ang: -0.85, kx: -52, ky:  52 },
    L:    { id: 'sec-L',   lin:  0.00, ang:  1.00, kx: -52, ky:   0 },
    FL:   { id: 'sec-FL',  lin:  0.55, ang:  0.85, kx: -52, ky: -52 }
  };

  const joyZone = document.getElementById('joy-zone');
  const joyKnob = document.getElementById('joy-knob');
  const maxRadius = 56;
  const deadzoneRadius = 16;
  let activeTouchId = null;
  let curLin = 0, curAng = 0, isDriving = false, driveTimer = null;

  function applySector(key, snapKnob = false) {
    const s = SECTORS[key] || SECTORS.STOP;
    activeSectorName = key;
    curLin = s.lin;
    curAng = s.ang;

    document.querySelectorAll('.sector').forEach(el => el.classList.remove('active'));
    if (s.id) {
      const el = document.getElementById(s.id);
      if (el) el.classList.add('active');
    }
    if (snapKnob) {
      joyKnob.style.transform = `translate(${s.kx}px, ${s.ky}px)`;
    }
  }

  let lastSentCmd = '';
  function startDriveLoop() {
    if (estopEngaged) return;
    if (curLin === 0 && curAng === 0) {
      if (isDriving) stopDriveLoop(false);
      return;
    }
    const cmd = `D:${curLin.toFixed(2)},${curAng.toFixed(2)}`;
    if (cmd !== lastSentCmd) {
      lastSentCmd = cmd;
      sendCtrl(cmd, true);
    }
    if (!isDriving) {
      isDriving = true;
      driveTimer = setInterval(() => {
        if (isDriving && !estopEngaged) {
          sendCtrl(`D:${curLin.toFixed(2)},${curAng.toFixed(2)}`, false);
        }
      }, 150);
    }
  }

  function stopDriveLoop(resetKnob = true) {
    isDriving = false;
    clearInterval(driveTimer);
    driveTimer = null;
    lastSentCmd = 'D:0.00,0.00';
    applySector('STOP', resetKnob);
    if (resetKnob) {
      joyKnob.classList.remove('dragging');
      joyKnob.style.transform = 'translate(0px, 0px)';
    }
    sendCtrl('D:0.00,0.00', true);
    setTimeout(() => { if (!isDriving) sendCtrl('D:0.00,0.00', true); }, 35);
  }

  function updateJoystickState(clientX, clientY) {
    const rect = joyZone.getBoundingClientRect();
    const cx = rect.left + rect.width / 2;
    const cy = rect.top + rect.height / 2;
    let dx = clientX - cx;
    let dy = clientY - cy;
    const dist = Math.hypot(dx, dy);

    let clampedX = dx, clampedY = dy;
    if (dist > maxRadius) {
      clampedX = (dx / dist) * maxRadius;
      clampedY = (dy / dist) * maxRadius;
    }
    joyKnob.style.transform = `translate(${clampedX}px, ${clampedY}px)`;

    if (dist < deadzoneRadius) {
      applySector('STOP', false);
      stopDriveLoop(false);
      return;
    }

    // Angle in degrees: 0 = Up (Forward), 90 = Right, 180/-180 = Down (Reverse), -90 = Left
    const deg = Math.atan2(dx, -dy) * (180 / Math.PI);
    let sectorKey = 'STOP';
    if (deg >= -22.5 && deg < 22.5)        sectorKey = 'F';
    else if (deg >= 22.5 && deg < 67.5)    sectorKey = 'FR';
    else if (deg >= 67.5 && deg < 112.5)   sectorKey = 'R';
    else if (deg >= 112.5 && deg < 157.5)  sectorKey = 'RR';
    else if (deg >= 157.5 || deg < -157.5) sectorKey = 'RVS';
    else if (deg >= -157.5 && deg < -112.5) sectorKey = 'RL';
    else if (deg >= -112.5 && deg < -67.5)  sectorKey = 'L';
    else if (deg >= -67.5 && deg < -22.5)   sectorKey = 'FL';

    applySector(sectorKey, false);
    startDriveLoop();
  }

  joyZone.addEventListener('touchstart', (e) => {
    e.preventDefault();
    if (activeTouchId === null && e.changedTouches.length > 0) {
      const t = e.changedTouches[0];
      activeTouchId = t.identifier;
      joyKnob.classList.add('dragging');
      updateJoystickState(t.clientX, t.clientY);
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
        stopDriveLoop(true);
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
  });
  window.addEventListener('mousemove', (e) => { if (mouseDragging) updateJoystickState(e.clientX, e.clientY); });
  window.addEventListener('mouseup', () => { if (mouseDragging) { mouseDragging = false; stopDriveLoop(true); } });

  // --- Laptop WASD + Spacebar Brake (Mapped to the exact same 8 fixed sectors) ---
  const heldKeys = new Set();
  function recomputeKeyboardDrive() {
    const up = heldKeys.has('w') || heldKeys.has('arrowup');
    const down = heldKeys.has('s') || heldKeys.has('arrowdown');
    const left = heldKeys.has('a') || heldKeys.has('arrowleft');
    const right = heldKeys.has('d') || heldKeys.has('arrowright');

    let sectorKey = 'STOP';
    if (up && !down) {
      if (left && !right) sectorKey = 'FL';
      else if (right && !left) sectorKey = 'FR';
      else sectorKey = 'F';
    } else if (down && !up) {
      if (left && !right) sectorKey = 'RL';
      else if (right && !left) sectorKey = 'RR';
      else sectorKey = 'RVS';
    } else if (left && !right) {
      sectorKey = 'L';
    } else if (right && !left) {
      sectorKey = 'R';
    }

    if (sectorKey === 'STOP') {
      stopDriveLoop(true);
    } else {
      applySector(sectorKey, true);
      startDriveLoop();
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
  window.addEventListener('blur', () => { heldKeys.clear(); stopDriveLoop(true); });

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
        try:
            self.udp_sock.sendto(b"0.000,0.000", (PI_IP, MOTOR_PORT))
        except Exception:
            pass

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
