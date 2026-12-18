"""Standalone ABB teleoperation with RobotStudio EGM and optional real DO3 RWS.

This *single main.py* contains TeleopSystem, GUI, main(), and process wiring.
No dependency on src.teleop_app or main_legacy. On Windows spawn, importing
main.py does not initialize OpenCV, RealSense or MediaPipe in the EGM child.
SPACE/ESC are application-level controls, NOT safety-rated stops.
"""
import threading
import time
from datetime import datetime
import traceback
import sys
import multiprocessing as mp
import json
from pathlib import Path


# call "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvarsall.bat" x64 

PB = None # r'data\nnew_ket hop.db3' # 
ROBOT_MODE = "RC"  # Confirm full-demo physical clearance before selecting RC
EGM_ENDPOINTS = {"VC": ("127.0.0.1", "127.0.0.1", 6510),
                 "RC_HOLD": ("192.168.125.5", "192.168.125.1", 6510),
                 "RC": ("192.168.125.5", "192.168.125.1", 6510)}
BACKEND = "egm"  # Direct EGM only; interface remains unchanged
ENABLE_RWS = True  # RC: physical DO3; RC_HOLD: read-only; VC: disabled.

user32 = None  # set in main() only; child import must be side-effect free
VK_SPACE = 0x20
TOOL_AXIS_KEYS = {ord('4'): 'X', ord('5'): 'Y', ord('6'): 'Z'}

def _create_ipc_bridge():
    """Create the same latest-only IPC channels as the known working v1 bridge.

    Compatible with the v1 bridge (only `configure_main` exported) and the
    later v2 bridge (which also exports `create_ipc_bridge`). This function
    does NOT monkeypatch the main application, so main.py stands alone.
    """
    import src.egm_process_bridge as bridge
    factory = getattr(bridge, 'create_ipc_bridge', None)
    if factory is not None:
        return factory()

    # The original v1 bridge has no public factory, but these are its
    # established private array-layout constants. Fail visibly if they
    # changed; guessing array layout would be unsafe for robot motion.
    pose_fields = getattr(bridge, '_POSE_FIELDS', None)
    control_size = getattr(bridge, '_CTRL_N', None)
    if not pose_fields or not isinstance(control_size, int) or control_size <= 0:
        raise RuntimeError(
            'egm_process_bridge.py is incompatible. Expected '
            '_POSE_FIELDS and _CTRL_N (v1), or create_ipc_bridge() (v2). '
            'Do not change your EGM worker or array layout blindly.'
        )
    ctx = mp.get_context('spawn')
    return {
        'ctx': ctx,
        'pose': ctx.Array('d', len(pose_fields), lock=True),
        'ctrl': ctx.Array('d', control_size, lock=True),
        'stop': ctx.Event(),
        'status': ctx.Queue(maxsize=8),
    }



def _key_down(vk):
    return bool(user32.GetAsyncKeyState(vk) & 0x8000)

def _safe(fn, *args, **kwargs):
    try:
        fn(*args, **kwargs)
    except Exception:
        print(f"[System] {fn.__name__} failed:")
        traceback.print_exc()


def _session_config(system):
    # Snapshot Python limits before starting the workers, not ABB safety settings.
    from src import worker_direct_egm as e, motion_profile as m, orientation_control as o, motion_guard as g
    rc = system.robot_mode != 'VC'
    return {
        'robot_mode': system.robot_mode, 'playback': str(system.playback_file) if system.playback_file else None,
        'endpoint': system.egm_endpoint, 'rws_enabled': system.shared_do3_command is not None,
        'expected_sample_ms': e.RC_SAMPLE_MS if rc else 4,
        'linear': {'motion_speed_ceiling_mps': e.RC_SPEED_MPS if rc else e.MAX_V_MPS,
                   'active_speed_cap_mps': min(e.RC_SPEED_MPS if rc else e.MAX_V_MPS, m.LINEAR_CMD_MAX_MPS),
                   'accel_mps2': e.MAX_A_MPS2, 'jerk_mps3': e.MAX_LINEAR_JERK_MPS3,
                   'stop_accel_mps2': e.STOP_MAX_A_MPS2, 'stop_jerk_mps3': e.STOP_MAX_JERK_MPS3},
        'angular': {'cmd_rad_s': e.RC_ANGULAR_SPEED if rc else o.CMD_SPEED,
                    'ref_cap_rad_s': e.RC_ANGULAR_SPEED if rc else o.MAX_REF_SPEED,
                    'accel_rad_s2': o.MAX_REF_ACC, 'jerk_rad_s3': o.MAX_ANG_JERK,
                    'stop_accel_rad_s2': o.STOP_DECEL, 'stop_jerk_rad_s3': o.STOP_ANG_JERK},
        'workspace_m': (g.RC_WORKSPACE if rc else g.WORKSPACE).tolist(),
        'reference_workspace_m': (g.RC_REF_WORKSPACE if rc else g.WORKSPACE).tolist(),
        'rc_conveyor_survey_m': g.RC_CONVEYOR_POINTS.tolist() if rc else None,
        'rc_conveyor_reference_margin_m': g.RC_MARGIN_M if rc else None,
        'demo_orientation_xyz_deg': g.DEMO_CONFIG['orientation_xyz_deg'],
        'rc_reference_roll_pitch_rad': g.RC_REF_TILT_LIMIT_RAD.tolist() if rc else None,
        'sigma_warn': g.SIGMA_WARN, 'sigma_stop': g.SIGMA_STOP,
        'note': 'Python configuration only; verify RAPID SampleRate and physical clearance separately. RC_HOLD holds pose.',
        'rws_command_events': [],
    }

class TeleopSystem:
    def __init__(self, playback_file, backend="pybullet", *, enable_rws=False, robot_mode="VC"):
        if robot_mode not in EGM_ENDPOINTS:
            raise ValueError("Invalid robot mode")
        if robot_mode != "VC" and playback_file is not None:
            raise ValueError("RC commissioning requires live camera")
        if robot_mode == "VC" and enable_rws:
            raise ValueError("Physical RWS is not allowed in VC mode")
        self.robot_mode = robot_mode
        self.egm_endpoint = EGM_ENDPOINTS[robot_mode]
        from src.shared_state import SharedPoseState, SharedFrameState, SharedEgmState
        from src.egm_process_bridge import MirroredPoseState, SharedControls
        if enable_rws and playback_file:
            raise ValueError("Physical DO3 requires a live camera")
        self.backend = backend
        self.shared_pose = SharedPoseState()
        self.shared_do3_command = SharedPoseState() if enable_rws else None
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
        self.do3_clutch_started_mono_s = 0.0
        self.selected_tool_axis = 'Z'

        # Parent: GUI/Vision/RWS. Child: Motion/EGM. No legacy launcher.
        self._split_bridge = _create_ipc_bridge()
        self.shared_pose = MirroredPoseState(self.shared_pose, self._split_bridge['pose'])
        self._shared_controls = SharedControls(self._split_bridge['ctrl'])
        self._shared_controls.publish(False, self.selected_tool_axis)

    def set_teleop_state(self, active_target, space_down=None):
        # Keep the original window-focus + SPACE behavior.
        active = bool(self.system_ready and active_target)
        if active and not self.teleop_active:
            self.do3_clutch_started_mono_s = time.perf_counter()
        self.teleop_active = active
        self._shared_controls.publish(self.teleop_active, self.selected_tool_axis, space_down)

    def start_all(self):
        from src.worker_perception import PerceptionWorker
        from src.direct_vision_logger import DirectVisionLogger
        from src.worker_rws import RwsWorker
        from src.egm_process_bridge import MultiprocessEgmWorker
        self.is_running = True

        current_time_str = datetime.now().strftime("%Y%m%d_%H%M%S")
        mode_prefix = self.robot_mode if self.robot_mode != 'VC' else ('PB' if self.playback_file else 'RT')
        log_prefix = f"{mode_prefix}_{current_time_str}"
        self.log_prefix = log_prefix
        self.session_path = Path('logs') / f'{log_prefix}_session.json'
        self.session_config = _session_config(self)
        self.session_path.parent.mkdir(parents=True, exist_ok=True)
        self.session_path.write_text(json.dumps(self.session_config, indent=2), encoding='utf-8')
        self.shared_log = DirectVisionLogger(log_prefix, out_dir="logs")
        self.logger_vision_path = self.shared_log.path
        # Keep the working perception pipeline (camera, gesture UI and 3D filter).
        self.perception_worker = PerceptionWorker(self)
        self.egm_worker = MultiprocessEgmWorker(self)
        self.rws_worker = RwsWorker(self) if self.shared_do3_command is not None else None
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
        # Fail-closed: release clutch and ask child to exit before join.
        self.teleop_active = False
        self._shared_controls.publish(False, self.selected_tool_axis)
        self._split_bridge['stop'].set()
        for t in self.threads:
            t.join()
        print("[System] All threads stopped.")

        if self.rws_worker is not None:
            self.session_config['rws_command_events'] = self.rws_worker.command_events
            _safe(self.session_path.write_text, json.dumps(self.session_config, indent=2), encoding='utf-8')

        if self.shared_log is not None:
            self.shared_log.close()

        # Direct EGM diagnostics only; no old IK/PyBullet reports.
        path = getattr(self.egm_worker, "metrics_path", None)
        if path:
            from tools.analyze_direct_egm_metrics import analyze_session
            _safe(analyze_session, path, self.logger_vision_path,
                  out_dir="figs/direct_egm", make_plots=True, stop_plots=True)
        else:
            print("[EGM METRICS] No metrics path found.")

def main():
    # Import GUI/vision only in the parent process. Spawned EGM child does not
    # import MediaPipe, RealSense, OpenCV, or other GUI dependencies.
    import ctypes
    import cv2
    global user32
    user32 = ctypes.windll.user32

    from src.orientation_control import ToolRotation
    if not hasattr(ToolRotation(), 'alpha_world'):
        raise RuntimeError(
            'Source version mismatch: worker_direct_egm expects ToolRotation.alpha_world'
        )

    system = TeleopSystem(playback_file=PB, backend=BACKEND,
                          enable_rws=ENABLE_RWS and ROBOT_MODE != "VC", robot_mode=ROBOT_MODE)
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
            space_down = _key_down(VK_SPACE)
            system.set_teleop_state(active_target=focused and space_down, space_down=space_down)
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
                            do3 = rws.get("do3")
                            do3_text = {0: "0 RELEASE", 1: "1 SUCTION"}.get(do3, "?")
                            rws_txt = f"RWS: {rws.get('opmode', '?')} | {rws.get('ctrl', '?')} | DO3 {do3_text}"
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
    mp.freeze_support()
    if sys.platform != 'win32':
        raise SystemExit('Only Windows + RobotStudio Virtual Controller supported')

    # CRITICAL DIFFERENCE VS v2/v3:
    # v1 imported the old `main.py` from its launcher, so its
    # `if __name__ == '__main__'` timeBeginPeriod(1) block NEVER ran.
    # Match that exact timer behavior by default.
    use_timer_1ms = '--timer-1ms' in sys.argv
    if use_timer_1ms:
        sys.argv.remove('--timer-1ms')
    print('[SPLIT] Standalone main.py; EGM in spawned child process', flush=True)
    print('[TIMER] Windows timeBeginPeriod(1): ' +
          ('EXPERIMENTAL / ENABLED' if use_timer_1ms else 'DISABLED (v1-matched)'),
          flush=True)
    rws_mode = 'disabled' if not ENABLE_RWS or ROBOT_MODE == 'VC' else 'read-only' if ROBOT_MODE == 'RC_HOLD' else 'enabled (SPACE + new gesture)'
    print(f'[RWS] Physical DO3 {rws_mode}', flush=True)
    print('[SAFETY] SPACE is an application-level control.', flush=True)

    if use_timer_1ms:
        # OPTIONAL controlled A/B experiment INSIDE the real application.
        import ctypes
        winmm = ctypes.windll.winmm
        result = winmm.timeBeginPeriod(1)
        if result != 0:
            raise RuntimeError('timeBeginPeriod(1) failed with code %r' % result)
        try:
            main()
        finally:
            winmm.timeEndPeriod(1)
    else:
        main()
