"""Recorded new_back forth vision+OpenCV GUI load vs constant-X EGM, RobotStudio VC ONLY.

The constant-X EGM probe and the existing vision worker are not modified.
GUI runs on one dedicated thread; all OpenCV HighGUI calls stay on that thread.
Vision frames/poses are NEVER connected to the robot command generator.
"""
import argparse
import csv
import ctypes
import hashlib
import importlib.util
import json
import statistics
import sys
import threading
import time
from pathlib import Path

import cv2
from egm_vc_probe_new_back_forth import VisionLoad

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
PROBE = Path(__file__).with_name('egm_vc_constant_reference_probe.py')
EXPECTED_PROBE_SHA256 = 'c0417d25fb19e11c51f2d4cd05ab2777cc1893568d33a06d660f03681b743d3f'


class GUIWorker:
    """Exercise original Direct-EGM main.py display path without enabling teleop control.

    SharedFrameState.read() copies the image, as in normal main.py.
    After that: overlays -> imshow -> waitKey(10), as in main.py.
    """
    def __init__(self, shared_frame):
        self.shared_frame = shared_frame
        self.stop_event = threading.Event()
        self.thread = None
        self.ready = threading.Event()
        self.error = None
        self.frames = 0
        self.samples = []
        self.started_perf = None
        self.finished_perf = None
        self.window_title = 'Teleoperation Pipeline'
        self.ended_by_escape = False

    def start(self):
        self.thread = threading.Thread(target=self._run, name='TeleoperationPipelineGUI', daemon=True)
        self.thread.start()
        if not self.ready.wait(timeout=12):
            self.stop()
            raise RuntimeError('GUI did not display >=3 frames within 12 seconds; A/B cannot start.')
        if self.error is not None:
            self.stop()
            raise RuntimeError(f'GUI failed to start: {self.error}')
        print(f'[GUI] READY: "{self.window_title}" is drawing recorded video with original read/copy and imshow/waitKey path.')
        print('[GUI] SPACE and keys 4/5/6 do NOT command the robot in this diagnostic.')

    def _run(self):
        named = False
        try:
            self.started_perf = time.perf_counter()
            cv2.namedWindow(self.window_title, cv2.WINDOW_NORMAL)
            named = True
            while not self.stop_event.is_set():
                t0 = time.perf_counter()
                display_frame = self.shared_frame.read()   # COPY like existing main.py
                t1 = time.perf_counter()
                if display_frame is not None:
                    h, w = display_frame.shape[:2]
                    x2, y2 = w-20, h-20
                    x1, y1 = x2-300, y2-50
                    cv2.rectangle(display_frame, (x1, y1), (x2, y2), (0, 200, 0), cv2.FILLED)
                    cv2.putText(display_frame, 'VISION + GUI LOAD TEST', (x1+9, y1+32),
                                cv2.FONT_HERSHEY_SIMPLEX, .65, (255,255,255), 2, cv2.LINE_AA)
                    cv2.putText(display_frame, 'TOOL AXIS: Z (4=X 5=Y 6=Z)', (20, 210),
                                cv2.FONT_HERSHEY_SIMPLEX, 1.5, (0,255,255), 2, cv2.LINE_AA)
                    cv2.putText(display_frame, 'EGM: CONSTANT-X PROBE (no hand control)', (20,260),
                                cv2.FONT_HERSHEY_SIMPLEX, .8, (0,255,0), 2, cv2.LINE_AA)
                    cv2.putText(display_frame, 'RWS: not started for A/B test', (20,292),
                                cv2.FONT_HERSHEY_SIMPLEX, .8, (0,165,255), 2, cv2.LINE_AA)
                    cv2.putText(display_frame, 'ROTATION: disabled for A/B', (20,405),
                                cv2.FONT_HERSHEY_SIMPLEX, .65, (0,255,255), 2, cv2.LINE_AA)
                    cv2.putText(display_frame, 'Robot reference: X +300 mm / -300 mm', (20,475),
                                cv2.FONT_HERSHEY_SIMPLEX, .7, (255,255,0), 2, cv2.LINE_AA)
                    cv2.putText(display_frame, 'Controls: console VC ONLY / START / STOP', (20,505),
                                cv2.FONT_HERSHEY_SIMPLEX, .7, (0,255,0), 2, cv2.LINE_AA)
                    t2 = time.perf_counter()
                    cv2.imshow(self.window_title, display_frame)
                    t3 = time.perf_counter()
                    self.frames += 1
                    self.samples.append({
                        'pc_perf_counter_s': t0,
                        'read_copy_ms': (t1-t0)*1000.,
                        'overlay_ms': (t2-t1)*1000.,
                        'imshow_ms': (t3-t2)*1000.,
                        'frame_total_before_wait_ms': (t3-t0)*1000.,
                        'gui_frame_index': self.frames,
                    })
                    if self.frames >= 3:
                        self.ready.set()
                key = cv2.waitKey(10) & 0xFF
                if key == 27:  # ESC closes display ONLY; it NEVER stops EGM probe.
                    print('[GUI] ESC pressed: display closed, but EGM probe is still running.')
                    print('[GUI] AB RESULT INVALID if GUI closes before EGM motion completes. Stop RAPID safely if needed.')
                    self.ended_by_escape = True
                    break
        except Exception as exc:
            self.error = f'{type(exc).__name__}: {exc}'
            print('[GUI ERROR]', self.error)
            self.ready.set()
        finally:
            self.finished_perf = time.perf_counter()
            if named:
                try:
                    cv2.destroyWindow(self.window_title)
                    cv2.waitKey(1)
                except cv2.error:
                    pass
            print('[GUI] Closed; rendered frames:', self.frames)

    def stop(self):
        self.stop_event.set()
        if self.thread is not None and self.thread.is_alive():
            self.thread.join(timeout=4.)

    def save(self, outfile, egm_file):
        outfile.parent.mkdir(parents=True, exist_ok=True)
        cols = ['pc_perf_counter_s','read_copy_ms','overlay_ms','imshow_ms',
                'frame_total_before_wait_ms','gui_frame_index']
        with outfile.open('w', newline='', encoding='utf-8') as f:
            writer = csv.DictWriter(f, fieldnames=cols)
            writer.writeheader()
            writer.writerows(self.samples)
        def metrics(col):
            values = sorted(s[col] for s in self.samples)
            if not values:
                return {'mean': None, 'median': None, 'p95': None}
            return {'mean':sum(values)/len(values),
                    'median':statistics.median(values),
                    'p95':values[min(len(values)-1,int(.95*(len(values)-1)))]}
        egm_overlap = None
        egm_samples = 0
        if egm_file.is_file() and self.started_perf is not None and self.finished_perf is not None:
            with egm_file.open('r', newline='', encoding='utf-8') as f:
                for rec in csv.DictReader(f):
                    try:
                        t = float(rec['t_rx_mono_s'])
                    except (KeyError, ValueError, TypeError):
                        continue
                    if rec.get('stage') == 'MOVING':
                        egm_samples += 1
                        if egm_overlap is None:
                            egm_overlap = 0
                        if self.started_perf <= t <= self.finished_perf:
                            egm_overlap += 1
        duration = max(0.001, (self.finished_perf or time.perf_counter()) - (self.started_perf or time.perf_counter()))
        result = {
            'test':'Recorded RealSense playback + original shared-frame read/copy + OpenCV GUI vs constant-X EGM',
            'gui_window':'Teleoperation Pipeline',
            'gui_rendered_frames': self.frames,
            'gui_wall_s': round(duration,3),
            'gui_average_fps': round(self.frames/duration,3),
            'read_copy_ms': metrics('read_copy_ms'),
            'overlay_ms': metrics('overlay_ms'),
            'imshow_ms': metrics('imshow_ms'),
            'gui_error': self.error,
            'gui_closed_by_escape': self.ended_by_escape,
            'egm_moving_samples': egm_samples,
            'egm_moving_samples_while_gui_alive': egm_overlap,
            'egm_moving_gui_overlap_fraction': (egm_overlap/egm_samples if egm_samples else None),
            'vision_pose_controls_egm':False,
            'notes':'OpenCV GUI uses a separate dedicated Python thread while unmodified EGM probe stays on main thread for console prompts and safe CSV saving. Not a full normal teleoperation reproduction: no RWS and no hand target into EGM. GUI closing early invalidates A/B.',
        }
        path = outfile.with_name(outfile.stem+'_summary.json')
        path.write_text(json.dumps(result, indent=2, ensure_ascii=False)+'\n',encoding='utf-8')
        print('[GUI LOG SAVED]', outfile)
        print('[GUI SUMMARY]', path)
        return path


def main():
    intro = argparse.ArgumentParser(add_help=False)
    intro.add_argument('--playback-file', default=str(Path('data')/'nnew_back forth.db3'),
                       help='Recorded file, default data/nnew_back forth.db3; physical camera not needed.')
    extra, egm_args = intro.parse_known_args()
    if '--simulate' in egm_args or '--live-vc' not in egm_args:
        raise SystemExit('GUI A/B supports only --live-vc on RobotStudio Virtual Controller.')
    if not PROBE.is_file():
        raise SystemExit('Missing tools/egm_vc_constant_reference_probe.py')
    hash_current = hashlib.sha256(PROBE.read_bytes()).hexdigest()
    if hash_current != EXPECTED_PROBE_SHA256:
        raise SystemExit('Original EGM probe mismatch. Expected '+EXPECTED_PROBE_SHA256+' but got '+hash_current)
    if not Path('model/gesture_recognizer.task').is_file():
        raise SystemExit('Missing model/gesture_recognizer.task; run from project root.')
    pb = Path(extra.playback_file)
    if not pb.is_file() or pb.suffix.lower() not in ('.db3','.bag'):
        raise SystemExit(f'Cannot find RealSense recording: {pb}')
    if '--out' not in egm_args:
        name = 'VC_CONST_X_REPLAY_GUI_'+time.strftime('%Y%m%d_%H%M%S')+'.csv'
        egm_args += ['--out', str(Path('logs')/name)]
    out_file = Path(egm_args[egm_args.index('--out')+1])
    vision_csv = out_file.with_name(out_file.stem+'_vision_load.csv')
    gui_csv = out_file.with_name(out_file.stem+'_gui_load.csv')

    print('=== ROBOTSTUDIO VC A/B: NEW BACK FORTH PLAYBACK + VISION GUI ===')
    print('[PLAYBACK]',pb.resolve())
    print('[SAFETY] Robot is commanded ONLY by deterministic constant-X probe.')
    print('[SAFETY] All hand/gesture data discarded for robot control.')
    print('[SAFETY] No real robot. Check +300 mm clearance and current tool/workspace.')
    print('[NOTE] GUI and shared-frame copies run as in Direct EGM main.py; RWS intentionally omitted.')
    if input('Type LOAD PLAYBACK to start video/MediaPipe/GUI: ').strip() != 'LOAD PLAYBACK':
        raise SystemExit('Not armed.')

    vision = VisionLoad(extra.playback_file, out_file.stem)
    gui = None
    timer_enabled = False
    try:
        if sys.platform == 'win32':
            ctypes.windll.winmm.timeBeginPeriod(1)
            timer_enabled = True
        vision.start()
        gui = GUIWorker(vision.state.shared_frame)
        gui.start()
        original_spec = importlib.util.spec_from_file_location('egm_vc_original_probe', PROBE)
        original = importlib.util.module_from_spec(original_spec)
        original_spec.loader.exec_module(original)
        old_argv = sys.argv
        try:
            sys.argv = [str(PROBE)]+egm_args
            original.main()  # SAME EGM protocol/command logic; unmodified source SHA-256
        finally:
            sys.argv = old_argv
    finally:
        if gui is not None:
            gui.stop()
        vision.stop()
        if gui is not None:
            gui.save(gui_csv, out_file)
        vision.save(vision_csv, PROBE, out_file)
        if timer_enabled:
            ctypes.windll.winmm.timeEndPeriod(1)


if __name__ == '__main__':
    main()
