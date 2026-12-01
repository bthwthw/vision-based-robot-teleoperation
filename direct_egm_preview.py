"""Direct Cartesian teleoperation preview (NO robot commands, RX UDP only).
Run from project root: python direct_egm_preview.py --ip 127.0.0.1
Requires: src/egm_pb2.py, src/module_camera.py, src/module_tracker.py.
"""
import argparse
import math
import socket
import threading
import time
from dataclasses import dataclass

import cv2
import numpy as np
from scipy.spatial.transform import Rotation
from src import egm_pb2
from src.module_camera import RealSenseNode
from src.module_tracker import HandTrackerNode

UDP_PORT = 6510
STALE_FEEDBACK_S = 0.25
STALE_HAND_S = 0.20
MAX_HAND_STEP_M = 0.06          # discontinuity rejection, not a safety-rated limit
GAIN = 1.5                     # matches old cuRobo mapping
MAX_OFFSET_M = 0.080           # preview target displacement per clutch
V_PREVIEW_MPS = 0.020          # only applies to preview reference
A_PREVIEW_MPS2 = 0.050         # only applies to preview reference
# Same mapping as old worker_curobo: R(TCP at clutch start) @ P_map
P_MAP = np.array([[1., 0., 0.], [0., 0., -1.], [0., 1., 0.]])

@dataclass
class Feedback:
    xyz: np.ndarray
    q_wxyz: np.ndarray
    joints: np.ndarray
    timestamp: float

class EgmFeedbackReader:
    def __init__(self, ip):
        self.ip = ip
        self.running = True
        self.lock = threading.Lock()
        self.latest = None
        self.rx_packets = 0
        self.thread = threading.Thread(target=self.run, daemon=True)

    def start(self):
        self.thread.start()

    def get(self):
        with self.lock:
            if self.latest is None:
                return None
            f = self.latest
            return Feedback(f.xyz.copy(), f.q_wxyz.copy(), f.joints.copy(), f.timestamp)

    def run(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if hasattr(socket, 'SIO_UDP_CONNRESET'):
            sock.ioctl(socket.SIO_UDP_CONNRESET, False)
        sock.bind((self.ip, UDP_PORT))
        sock.settimeout(0.2)
        print(f'[EGM RX ONLY] {self.ip}:{UDP_PORT}')
        try:
            while self.running:
                try:
                    raw, peer = sock.recvfrom(4096)
                except socket.timeout:
                    continue
                except OSError:
                    break
                msg = egm_pb2.EgmRobot()
                try:
                    msg.ParseFromString(raw)
                    fb = msg.feedBack
                    if not (fb.HasField('cartesian') and
                            fb.cartesian.HasField('pos') and
                            fb.cartesian.HasField('orient') and
                            fb.HasField('joints') and
                            len(fb.joints.joints) >= 6):
                        continue
                    p, q = fb.cartesian.pos, fb.cartesian.orient
                    xyz = np.array([p.x, p.y, p.z], dtype=float) / 1000.0
                    quat = np.array([q.u0, q.u1, q.u2, q.u3], dtype=float)
                    joints = np.array(list(fb.joints.joints)[:6], dtype=float)
                    norm = np.linalg.norm(quat)
                    if (not np.all(np.isfinite(xyz)) or not np.all(np.isfinite(quat))
                            or not np.all(np.isfinite(joints)) or norm < 0.99 or norm > 1.01):
                        continue
                    with self.lock:
                        self.latest = Feedback(xyz, quat/norm, joints, time.monotonic())
                        self.rx_packets += 1
                except (ValueError, AttributeError, TypeError):
                    continue
        finally:
            sock.close()

    def stop(self):
        self.running = False
        self.thread.join(timeout=1)

class ClutchPreview:
    def __init__(self):
        self.active = False
        self.anchor_hand = None
        self.anchor_tcp = None
        self.anchor_q = None
        self.target = None
        self.reference = None
        self.velocity = np.zeros(3)
        self.last_hand = None
        self.last_hand_time = None
        self.reason = 'Clutch released'
        self.inhibit_until_release = False

    def release(self, reason='Clutch released'):
        self.active = False
        self.anchor_hand = None
        self.anchor_tcp = None
        self.anchor_q = None
        self.target = None
        self.reference = None
        self.velocity[:] = 0
        self.reason = reason

    def tick(self, pressed, hand, fb, now, dt):
        fresh_fb = fb is not None and now - fb.timestamp <= STALE_FEEDBACK_S
        valid_hand = hand is not None and np.all(np.isfinite(hand))
        if not pressed:
            self.inhibit_until_release = False
            self.release()
            self.last_hand = None
            self.last_hand_time = None
            return None
        if self.inhibit_until_release:
            self.reason = 'Release SPACE before re-clutch'
            return None
        if not fresh_fb or not valid_hand:
            self.release('EGM stale' if not fresh_fb else 'Tracking lost')
            self.inhibit_until_release = True
            return None
        hand = np.asarray(hand, dtype=float)
        if self.last_hand is not None and self.last_hand_time is not None:
            # If operator hand jumps/reappears, release. Releasing SPACE is required to re-clutch.
            if float(np.linalg.norm(hand - self.last_hand)) > MAX_HAND_STEP_M:
                self.release('Hand jump: release SPACE to retry')
                self.inhibit_until_release = True
                self.last_hand, self.last_hand_time = hand.copy(), now
                return None
        self.last_hand, self.last_hand_time = hand.copy(), now
        if not self.active:
            self.anchor_hand = hand.copy()
            self.anchor_tcp = fb.xyz.copy()  # actual EGM feedback, NOT old cuRobo target or Home
            self.anchor_q = fb.q_wxyz.copy()
            self.target = fb.xyz.copy()
            self.reference = fb.xyz.copy()
            self.velocity[:] = 0
            self.active = True
            self.reason = 'Clutch active: shadow mode'
        q = self.anchor_q
        rot = Rotation.from_quat([q[1], q[2], q[3], q[0]])
        offset = rot.as_matrix() @ (GAIN * P_MAP @ (hand - self.anchor_hand))
        norm = np.linalg.norm(offset)
        if norm > MAX_OFFSET_M:
            offset *= MAX_OFFSET_M / norm
        self.target = self.anchor_tcp + offset
        dt = max(0.001, min(dt, 0.05))
        displacement = self.target - self.reference
        distance = np.linalg.norm(displacement)
        desired_v = np.zeros(3) if distance < 1e-8 else displacement/distance * min(V_PREVIEW_MPS, math.sqrt(2*A_PREVIEW_MPS2*distance))
        delta_v = desired_v - self.velocity
        n = np.linalg.norm(delta_v)
        self.velocity += delta_v * min(1.0, A_PREVIEW_MPS2 * dt/max(n, 1e-12))
        step = self.velocity * dt
        if np.linalg.norm(step) >= distance:
            self.reference = self.target.copy()
            self.velocity[:] = 0
        else:
            self.reference += step
        return self.reference.copy()

def line(img, text, row, color=(240, 240, 240)):
    cv2.putText(img, text, (22, 35 + row*30), cv2.FONT_HERSHEY_SIMPLEX,
                0.67, color, 2, cv2.LINE_AA)

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--ip', default='127.0.0.1', help='Local UDP interface for EGM (VC on same PC = 127.0.0.1)')
    parser.add_argument('--model', default='model/gesture_recognizer.task')
    args = parser.parse_args()
    reader = EgmFeedbackReader(args.ip)
    reader.start()
    camera = tracker = None
    clutch = ClutchPreview()
    last = time.monotonic()
    last_print = last
    cv2.namedWindow('EGM DIRECT - SHADOW ONLY', cv2.WINDOW_NORMAL)
    print('NO UDP TX. No EGM motion possible from this script. Hold SPACE in preview window; ESC to exit.')
    try:
        camera = RealSenseNode()
        tracker = HandTrackerNode(model_path=args.model)
        while True:
            frame, depth_frame, depth_arr, stamp = camera.get_frames()
            if frame is None:
                clutch.release('No camera frame')
                continue
            tracker.recognize_async(frame, stamp)
            landmarks = tracker.get_all_landmarks_pixel(frame)
            hand = None
            if landmarks:
                u, v = landmarks[0]
                xyz = camera.extract_3d_coordinates(u, v, depth_frame, depth_arr)
                if xyz is not None:
                    hand = np.asarray(xyz, dtype=float)
                    if not (np.all(np.isfinite(hand)) and 0.15 < hand[2] < 1.5):
                        hand = None
            now = time.monotonic()
            dt = now - last
            last = now
            # waitKey responds to key presses, not sustained hold. Windows GetAsyncKeyState is used
            # only while the OpenCV window is in foreground.
            import ctypes
            user32 = ctypes.windll.user32
            hwnd = user32.FindWindowW(None, 'EGM DIRECT - SHADOW ONLY')
            pressed = bool(hwnd and user32.GetForegroundWindow() == hwnd
                           and user32.GetAsyncKeyState(0x20) & 0x8000)
            fb = reader.get()
            ref = clutch.tick(pressed, hand, fb, now, dt)
            line(frame, 'SHADOW MODE: ZERO ROBOT COMMANDS', 0, (30, 200, 255))
            line(frame, f'SPACE: {"HELD" if pressed else "RELEASED"} | {clutch.reason}', 1)
            if fb is not None:
                line(frame, 'Actual TCP (mm): ' + ', '.join(f'{v*1000:.1f}' for v in fb.xyz), 2)
                line(frame, f'EGM age: {(now-fb.timestamp)*1000:.0f} ms', 3)
            else:
                line(frame, 'No EGM feedback. Start StreamPointer in Home_tele.', 2, (40, 80, 255))
            if ref is not None:
                line(frame, 'Preview TCP (mm): ' + ', '.join(f'{v*1000:.1f}' for v in ref), 4, (70, 255, 70))
                if now - last_print > 0.5:
                    print('actual:', np.round(fb.xyz*1000, 2).tolist(),
                          'preview:', np.round(ref*1000, 2).tolist())
                    last_print = now
            line(frame, 'ESC: exit | Release SPACE to re-anchor', 5)
            cv2.imshow('EGM DIRECT - SHADOW ONLY', frame)
            if cv2.waitKey(1) & 0xff == 27:
                break
    finally:
        clutch.release('Shutdown')
        reader.stop()
        if tracker is not None:
            tracker.close()
        if camera is not None:
            camera.stop()
        cv2.destroyAllWindows()

if __name__ == '__main__':
    main()
