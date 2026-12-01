"""Direct EGM SHADOW mode using the project's existing PerceptionWorker and playback.
No cuRobo, PyBullet, RWS or UDP TX. Run from project root.
"""
import argparse
import ctypes
import threading
import time
import traceback
import cv2
import numpy as np

from src.shared_state import SharedPoseState, SharedFrameState
from src.worker_perception import PerceptionWorker
from src.worker_direct_shadow import EgmFeedbackReader, ClutchPreview, STALE_HAND_S

TITLE = 'Direct EGM - SHADOW ONLY'
user32 = ctypes.windll.user32

class NullVisionLog:
    def write_vision(self, row):
        pass

class PerceptionSystem:
    """Only fields needed by the original worker_perception.py."""
    def __init__(self, playback_file):
        self.backend = 'egm'
        self.playback_file = playback_file
        self.is_running = True
        self.teleop_active = False
        self.shared_pose = SharedPoseState()
        self.shared_frame = SharedFrameState()
        self.shared_log = NullVisionLog()
        self.error = None


def draw(frame, caption, row, color=(250, 250, 250)):
    cv2.putText(frame, caption, (18, 32 + 29*row), cv2.FONT_HERSHEY_SIMPLEX,
                0.65, color, 2, cv2.LINE_AA)


def main():
    ap = argparse.ArgumentParser(description='RX only, no robot commands')
    ap.add_argument('--playback', default=r'data\nnew_up down.db3',
                    help='Use same playback path as existing main.py')
    ap.add_argument('--ip', default='127.0.0.1', help='Local bind interface')
    args = ap.parse_args()
    system = PerceptionSystem(args.playback)
    reader = EgmFeedbackReader(args.ip)
    clutch = ClutchPreview()
    thread = None
    last_ts, last_update = None, -1e9
    prev = time.monotonic()
    last_print = prev

    def run_perception():
        try:
            PerceptionWorker(system).run()
        except Exception:
            system.error = traceback.format_exc()
            print('[PERCEPTION ERROR]', system.error)
            system.is_running = False

    reader.start()
    thread = threading.Thread(target=run_perception, name='PerceptionShadow', daemon=True)
    thread.start()
    cv2.namedWindow(TITLE, cv2.WINDOW_NORMAL)
    print('[SHADOW] EGM RX ONLY. Python NEVER sends motion commands.')
    print('[SHADOW] This reuses your current PerceptionWorker and playback file.')
    print('[SHADOW] Start RAPID StreamPointer on Home_tele, hold SPACE in this window, ESC to close.')
    try:
        while system.is_running:
            now = time.monotonic()
            dt = min(max(now - prev, 0.001), 0.05)
            prev = now
            hwnd = user32.FindWindowW(None, TITLE)
            held = bool(hwnd and user32.GetForegroundWindow() == hwnd and
                        user32.GetAsyncKeyState(0x20) & 0x8000)
            system.teleop_active = held
            pose, ts = system.shared_pose.read()
            if pose is not None and pose.get('position') is not None and ts != last_ts:
                last_ts, last_update = ts, now
            # Existing perception only writes when tracking/depth is valid.
            # Detect missing NEW data using local monotonic clock.
            age_hand = now - last_update
            hand = (np.asarray(pose['position'], dtype=float)
                    if pose is not None and pose.get('position') is not None
                    and age_hand <= STALE_HAND_S else None)
            fb = reader.get()
            ref = clutch.tick(held, hand, fb, now, dt)

            frame = system.shared_frame.read()
            if frame is None:
                frame = np.zeros((720, 1280, 3), dtype=np.uint8)
            else:
                frame = frame.copy()
            draw(frame, 'SHADOW MODE - NO ROBOT COMMANDS', 0, (50, 210, 255))
            draw(frame, 'SPACE: ' + ('HELD' if held else 'RELEASED') + ' | ' + clutch.reason, 1)
            draw(frame, f'Hand: {"fresh" if hand is not None else "missing/stale"}  age={age_hand*1000:.0f}ms', 2)
            if fb is None:
                draw(frame, 'EGM: no feedback (run StreamPointer on Home_tele)', 3, (50, 50, 255))
            else:
                age = (now - fb.timestamp) * 1000
                draw(frame, 'Actual TCP (mm): '+', '.join(f'{v*1000:.2f}' for v in fb.xyz), 3)
                draw(frame, f'EGM age: {age:.0f} ms | joints: '+', '.join(f'{v:.1f}' for v in fb.joints), 4)
            if ref is not None:
                draw(frame, 'Preview TCP (mm): '+', '.join(f'{v*1000:.2f}' for v in ref), 5, (60, 230, 60))
                if now - last_print >= .6:
                    print('[SHADOW]', 'actual:', np.round(fb.xyz*1000, 2).tolist(),
                          'preview:', np.round(ref*1000, 2).tolist())
                    last_print = now
            draw(frame, 'Release SPACE to reset anchor | ESC to exit', 6)
            cv2.imshow(TITLE, frame)
            if cv2.waitKey(10) & 0xff == 27:
                break
    finally:
        system.teleop_active = False
        system.is_running = False
        clutch.release('Shutdown')
        reader.stop()
        if thread is not None:
            thread.join(timeout=6)
        cv2.destroyAllWindows()
        if system.error:
            print('Perception exited with error (see above).')

if __name__ == '__main__':
    main()
