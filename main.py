import threading
from datetime import datetime
import cv2
import ctypes
import traceback
import sys

from src.shared_state import SharedPoseState, SharedFrameState, SharedEgmState
from src.worker_perception import PerceptionWorker
from src.worker_direct_egm import DirectEgmWorker
from src.direct_vision_logger import DirectVisionLogger
from src.worker_rws import RwsWorker
from tools.analyze_direct_egm_metrics import analyze_session


# call "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvarsall.bat" x64 

PB = r'data\nnew_back forth.db3'
BACKEND = "egm"  # Direct EGM only; interface remains unchanged

user32 = ctypes.windll.user32
VK_SPACE = 0x20
TOOL_AXIS_KEYS = {ord('4'): 'X', ord('5'): 'Y', ord('6'): 'Z'}

def _key_down(vk):
    return bool(user32.GetAsyncKeyState(vk) & 0x8000)

def _safe(fn, *args, **kwargs):
    try:
        fn(*args, **kwargs)
    except Exception:
        print(f"[System] {fn.__name__} failed:")
        traceback.print_exc()

class TeleopSystem:
    def __init__(self, playback_file, backend="pybullet"):
        self.backend = backend
        self.shared_pose = SharedPoseState()
        self.shared_frame = SharedFrameState()
        self.shared_egm = SharedEgmState()

        self.shared_log = None

        self.is_running = False
        self.threads = []

        self.playback_file = playback_file
        self.logger_vision_path = None
        self.logger_control_path = None
        self.logger_record_path = None

        self.system_ready = False
        self.teleop_active = False
        self.selected_tool_axis = 'Z'

    def set_teleop_state(self, active_target):
        # Keep the original window-focus + SPACE behavior.
        self.teleop_active = bool(self.system_ready and active_target)

    def start_all(self):
        self.is_running = True

        current_time_str = datetime.now().strftime("%Y%m%d_%H%M%S")
        mode_prefix = "PB" if self.playback_file else "RT"
        log_prefix = f"{mode_prefix}_{current_time_str}"
        self.log_prefix = log_prefix
        self.shared_log = DirectVisionLogger(log_prefix, out_dir="logs")
        self.logger_vision_path = self.shared_log.path
        # Keep the working perception pipeline (camera, gesture UI and 3D filter).
        self.perception_worker = PerceptionWorker(self)
        self.egm_worker = DirectEgmWorker(self)
        self.rws_worker = RwsWorker(self) if self.backend == 'egm' and '--no-rws' not in sys.argv else None
        self.threads = [
            threading.Thread(target=self.perception_worker.run, name="PerceptionTh", daemon=True),
            threading.Thread(target=self.egm_worker.run, name="EgmTh", daemon=True),
        ]
        if self.rws_worker is not None:
            self.threads.append(threading.Thread(target=self.rws_worker.run, name='RwsTh', daemon=True))
        for t in self.threads:
            t.start()


    def stop_all(self):
        print("[System] Closing ...")
        self.is_running = False
        for t in self.threads:
            t.join()
        print("[System] All threads stopped.")

        if self.shared_log is not None:
            self.shared_log.close()

        # Direct EGM diagnostics only; no old IK/PyBullet reports.
        path = getattr(self.egm_worker, "metrics_path", None)
        if path:
            _safe(analyze_session, path, self.logger_vision_path,
                  out_dir="figs/direct_egm", make_plots=True)
        else:
            print("[EGM METRICS] No metrics path found.")

def main():
    system = TeleopSystem(playback_file=PB, backend=BACKEND)
    system.start_all()

    win_name = "Teleoperation Pipeline"
    cv2.namedWindow(win_name, cv2.WINDOW_NORMAL)

    btn_w, btn_h = 300, 50
    prev_down = {vk: False for vk in TOOL_AXIS_KEYS}

    try:
        while True:
            display_frame = system.shared_frame.read()

            hwnd = user32.FindWindowW(None, win_name)
            focused = hwnd != 0 and user32.GetForegroundWindow() == hwnd
            system.set_teleop_state(active_target=focused and _key_down(VK_SPACE))
            for vk, axis in TOOL_AXIS_KEYS.items():
                down = focused and _key_down(vk)
                if down and not prev_down[vk]:
                    system.selected_tool_axis = axis
                prev_down[vk] = down

            if display_frame is not None:
                h, w, _ = display_frame.shape

                x2, y2 = w - 20, h - 20
                x1, y1 = x2 - btn_w, y2 - btn_h

                if not system.system_ready:
                    cv2.rectangle(display_frame, (x1, y1), (x2, y2), (100, 100, 100), cv2.FILLED)
                    cv2.putText(display_frame, "INITIALIZING...", (x1 + 15, y1 + 32),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)
                else:
                    if system.backend == 'egm' and not system.shared_egm.read_status().get('controller_ready', False):
                        cv2.rectangle(display_frame, (x1, y1), (x2, y2), (100, 100, 100), cv2.FILLED)
                        cv2.putText(display_frame, 'EGM NOT READY - CHECK ABB',
                                    (x1 + 8, y1 + 32), cv2.FONT_HERSHEY_SIMPLEX,
                                    0.60, (255, 255, 255), 2, cv2.LINE_AA)
                    elif not system.teleop_active:
                        cv2.rectangle(display_frame, (x1, y1), (x2, y2), (0, 200, 0), cv2.FILLED)
                        cv2.putText(display_frame, "HOLD 'SPACE' TO START", (x1 + 20, y1 + 32),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)
                    else:
                        cv2.rectangle(display_frame, (x1, y1), (x2, y2), (0, 0, 220), cv2.FILLED)
                        cv2.putText(display_frame, "RELEASE 'SPACE' TO STOP", (x1 + 30, y1 + 32),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)

                cv2.putText(display_frame, f"TOOL AXIS: {system.selected_tool_axis} (4=X 5=Y 6=Z)", (20, 210),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.5, (0, 255, 255), 2, cv2.LINE_AA)

                if system.backend == "egm":
                    egm = system.shared_egm.read_status()
                    if not egm.get("linked"):
                        if egm.get("was_linked"):
                            egm_txt, egm_col = "EGM: LINK LOST - check controller event log", (0, 0, 255)
                        else:
                            egm_txt, egm_col = "EGM: waiting for controller", (0, 165, 255)
                    elif not egm.get('controller_ready', False):
                        reason = str(egm.get('controller_reason', 'EGM NOT RUNNING'))[:55]
                        egm_txt, egm_col = 'EGM: NOT READY | ' + reason, (0, 0, 255)
                    elif egm.get('needs_release'):
                        egm_txt, egm_col = 'EGM: RELEASE SPACE AFTER CONTROLLER RESTART', (0, 165, 255)
                    elif not egm.get("armed"):
                        egm_txt, egm_col = "EGM: ready | hold SPACE to control", (0, 165, 255)
                    else:
                        egm_txt, egm_col = f"EGM: linked | robot lag {egm.get('lead_mm', 0.0):.0f} mm | ref lag {egm.get('tgt_gap_mm', 0.0):.0f} mm", (0, 255, 0)
                    cv2.putText(display_frame, egm_txt, (20, 260),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.8, egm_col, 2, cv2.LINE_AA)

                    rot_state = egm.get('rotation_status', 'WAITING')
                    cv2.putText(display_frame, 'ROTATION: ' + rot_state[:50], (20, 405),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2, cv2.LINE_AA)
                    warns = list(egm.get("warnings", []))
                    if "actual_xyz_mm" in egm:
                        a=egm["actual_xyz_mm"]; b=egm["ref_xyz_mm"]
                        cv2.putText(display_frame, "ACTUAL: " + ", ".join(f"{v:.1f}" for v in a), (20, 475), cv2.FONT_HERSHEY_SIMPLEX, .7, (255,255,0), 2)
                        cv2.putText(display_frame, "TARGET: " + ", ".join(f"{v:.1f}" for v in b), (20, 505), cv2.FONT_HERSHEY_SIMPLEX, .7, (0,255,0), 2)

                    if system.rws_worker is not None:
                        rws = system.shared_egm.read_rws()
                        if rws is None or rws.get("age_s", 99.0) > 3.0 or not rws.get("online"):
                            rws_txt, rws_col = "RWS: offline", (0, 165, 255)
                        else:
                            rws_txt = f"RWS: {rws.get('opmode', '?')} | {rws.get('ctrl', '?')} | gripper {rws.get('gripper_txt') or '?'}"
                            rws_col = (0, 255, 0)
                            warns += rws.get("warnings", [])
                            for ev in rws.get("events", []):
                                if ev["age_s"] < 15.0:
                                    warns.append(f"CTRL {ev['code']}: {ev['title']}"[:64])
                        cv2.putText(display_frame, rws_txt, (20, 292),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, rws_col, 2, cv2.LINE_AA)

                    for i, warn in enumerate(warns[:5]):
                        cv2.putText(display_frame, warn, (20, 328 + 32 * i),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2, cv2.LINE_AA)

                cv2.imshow(win_name, display_frame)

            key = cv2.waitKey(10) & 0xFF
            if key == 27:  # ESC
                break

    except KeyboardInterrupt:
        print("[SYSTEM] KeyboardInterrupt")
    finally:
        cv2.destroyAllWindows()
        cv2.waitKey(1)
        system.stop_all()


if __name__ == "__main__":
    winmm = ctypes.windll.winmm
    winmm.timeBeginPeriod(1)
    try:
        main()
    finally:
        winmm.timeEndPeriod(1)