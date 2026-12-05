"""RobotStudio VC A/B test: SAME deterministic constant-X EGM probe, plus ORIGINAL PerceptionWorker reading recorded RealSense .db3.

Reference and controller communication code are NOT modified. Vision data NEVER touches robot commands.
Run from repository root, after putting this script and the original probe in tools/.
"""
import argparse
import csv
import hashlib
import importlib.util
import json
import statistics
import sys
import threading
import time
from collections import deque
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
PROBE = Path(__file__).with_name('egm_vc_constant_reference_probe.py')

class VisionCounters:
    def __init__(self):
        self.lock = threading.Lock()
        self.frame_times = deque(maxlen=180)
        self.frames = 0
        self.poses = 0
        self.last_frame_t = None
        self.last_pose_t = None

    def mark_frame(self):
        t = time.perf_counter()
        with self.lock:
            self.frames += 1
            self.last_frame_t = t
            self.frame_times.append(t)

    def mark_pose(self):
        t = time.perf_counter()
        with self.lock:
            self.poses += 1
            self.last_pose_t = t

    def snapshot(self):
        t = time.perf_counter()
        with self.lock:
            window = [q for q in self.frame_times if q >= t-3.0]
            hz = (len(window)-1)/(window[-1]-window[0]) if len(window)>1 and window[-1]>window[0] else 0.
            age = (t-self.last_frame_t)*1000 if self.last_frame_t is not None else None
            return {'pc_perf_counter_s':t, 'vision_frames':self.frames,
                    'vision_poses':self.poses,'vision_fps_rolling_3s':hz,
                    'vision_last_frame_age_ms':age}

class VisionLoad:
    def __init__(self, playback_file, log_prefix):
        self.playback_file = playback_file
        self.log_prefix = log_prefix
        self.stop_flag = threading.Event()
        self.counters = VisionCounters()
        self.thread = None
        self.worker = None
        self.state = None
        self.samples = []
        self.monitor_thread = None
        self.started_mono_s = None

    def start(self):
        # Lazy imports: the ORIGINAL project's camera, depth filtering and MediaPipe pipeline.
        from src.shared_state import SharedPoseState, SharedFrameState, SharedLogState
        from src.worker_perception import PerceptionWorker
        counters = self.counters

        class CountingSharedFrame(SharedFrameState):
            def write(self, frame):
                super().write(frame)  # match the original shared-frame copy workload
                if frame is not None:
                    counters.mark_frame()

        class CountingSharedPose(SharedPoseState):
            def write(self, pose, timestamp):
                super().write(pose, timestamp)
                counters.mark_pose()

        class DummySystem:
            def __init__(self, playback_file, log_prefix):
                # Required by newer src.worker_perception.PerceptionWorker: camera_timing.csv
                self.log_prefix = log_prefix
                self.is_running = True
                self.backend = "egm"
                self.playback_file = playback_file
                self.teleop_active = True   # exercise gesture pipeline; this state is not connected to EGM
                self.worker_errors = []
                self.shared_pose = CountingSharedPose()
                self.shared_frame = CountingSharedFrame()
                self.shared_log = SharedLogState()
                # IMPORTANT: NO shared_egm, NO robot controller target, NO RWS, NO EGM.

        Path('logs').mkdir(parents=True, exist_ok=True)
        self.state = DummySystem(self.playback_file, self.log_prefix)
        self.worker = PerceptionWorker(self.state)
        self.started_mono_s = time.perf_counter()
        def vision_entrypoint():
            try:
                self.worker.run()
            except Exception as exc:
                self.state.worker_errors.append(f'{type(exc).__name__}: {exc}')
                self.state.is_running = False
                print('[VISION ERROR]', repr(exc))
        self.thread = threading.Thread(target=vision_entrypoint, name='VisionLoadRecordedPipeline', daemon=True)
        self.thread.start()
        self.monitor_thread = threading.Thread(target=self._monitor, name='VisionLoadMonitor', daemon=True)
        self.monitor_thread.start()
        deadline = time.perf_counter()+20.0
        while time.perf_counter()<deadline:
            snap = self.counters.snapshot()
            if not self.thread.is_alive() or self.state.worker_errors:
                break
            if snap['vision_frames'] >= 8:
                print(f"[VISION] READY: {snap['vision_frames']} frames processed; "
                      f"rolling rate ~{snap['vision_fps_rolling_3s']:.1f} FPS")
                return
            time.sleep(0.15)
        self.stop()
        detail = '; '.join(self.state.worker_errors) or 'Camera / MediaPipe did not produce at least 8 frames in 20 seconds.'
        raise RuntimeError('Vision load startup FAILED: '+detail)

    def _monitor(self):
        last_print = time.perf_counter()
        warned = False
        while not self.stop_flag.is_set():
            snap = self.counters.snapshot()
            snap['worker_alive'] = int(self.thread.is_alive()) if self.thread is not None else 0
            snap['worker_error_count'] = len(self.state.worker_errors) if self.state else 0
            self.samples.append(snap)
            now = time.perf_counter()
            if now-last_print>=10.0:
                print('[VISION STATUS] frames={vision_frames} poses={vision_poses} fps~{vision_fps_rolling_3s:.1f} age={vision_last_frame_age_ms}'.format(**snap))
                last_print=now
            if not snap['worker_alive'] and not warned and self.state is not None and self.state.is_running:
                print('[VISION WARNING] Vision worker EXITED. A/B result is INVALID after this moment. '
                      'Stop RAPID if unexpected; do not use this log as a valid vision-load test.')
                warned=True
            self.stop_flag.wait(.5)

    def stop(self):
        if self.state is not None:
            self.state.is_running = False
        self.stop_flag.set()
        if self.monitor_thread is not None and self.monitor_thread.is_alive():
            self.monitor_thread.join(timeout=2.0)
        if self.thread is not None and self.thread.is_alive():
            # camera.get_frames() may wait up to 5s for a frame
            self.thread.join(timeout=6.0)

    def save(self, path, script_path, egm_csv):
        path.parent.mkdir(parents=True, exist_ok=True)
        fieldnames = ['pc_perf_counter_s','vision_frames','vision_poses',
                      'vision_fps_rolling_3s','vision_last_frame_age_ms','worker_alive','worker_error_count']
        with path.open('w', newline='', encoding='utf-8') as f:
            wr = csv.DictWriter(f, fieldnames=fieldnames, extrasaction='ignore')
            wr.writeheader()
            wr.writerows(self.samples)
        counts = self.counters.snapshot()
        duration = max(0.001, time.perf_counter()-(self.started_mono_s or time.perf_counter()))
        intervals = [r['vision_fps_rolling_3s'] for r in self.samples if r['vision_frames']>=8 and r['worker_alive']]
        errors = list(self.state.worker_errors) if self.state is not None else []
        summary = {
          'test': 'Recorded RealSense .db3 A/B: original EGM constant-X probe UNMODIFIED + original PerceptionWorker',
          'vision_enabled': True, 'vision_source': self.playback_file or 'RealSense live',
          'vision_model': 'model/gesture_recognizer.task',
          'vision_frames': counts['vision_frames'], 'vision_poses': counts['vision_poses'],
          'internal_teleop_active_for_gesture_workload': True,
          'vision_data_connected_to_egm_control': False,
          'vision_wall_duration_s': round(duration,3),
          'vision_average_fps_including_startup': counts['vision_frames']/duration,
          'vision_median_rolling_fps_after_startup': statistics.median(intervals) if intervals else 0.,
          'vision_worker_errors': errors,
          'vision_worker_alive_until_end': bool(self.samples and self.samples[-1]['worker_alive']),
          'vision_operational_at_end_of_probe': not bool(errors) and counts['vision_frames']>=8 and bool(self.samples and self.samples[-1]['worker_alive']),
          'EGM_control_script_sha256': hashlib.sha256(script_path.read_bytes()).hexdigest(),
          'EGM_csv': str(egm_csv), 'vision_timeline_csv':str(path),
          'clock': 'time.perf_counter() in both EGM csv and vision timeline; shared PC monotonic timebase',
          'warning': 'A/B invalid if playback stalls/crashes. This tests recorded-vision workload, not live camera I/O or hand-driven robot motion.',
        }
        meta = path.with_name(path.stem+'_summary.json')
        meta.write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
        print('[VISION LOG SAVED]',path)
        print('[VISION SUMMARY]',meta)
        print('[VISION RESULT] frames:',counts['vision_frames'],'avg FPS:',f"{summary['vision_average_fps_including_startup']:.1f}")
        if errors:
            print('[VISION RESULT] INVALID: vision errors:',errors)
        return meta


def main():
    intro = argparse.ArgumentParser(add_help=False)
    intro.add_argument('--playback-file', default=str(Path('data') / 'nnew_back forth.db3'),
                       help='Recorded RealSense .db3 path; default: data/nnew_back forth.db3 (NO physical camera).')
    extra, egm_args = intro.parse_known_args()
    if '--simulate' in egm_args:
        raise SystemExit('A/B vision-load only supports --live-vc. Use original probe for --simulate.')
    if '--live-vc' not in egm_args:
        raise SystemExit('Must pass --live-vc (RobotStudio VC ONLY).')
    if not PROBE.exists():
        raise SystemExit('Missing original tools/egm_vc_constant_reference_probe.py. Copy it from the ZIP.')
    expected_hash = 'c0417d25fb19e11c51f2d4cd05ab2777cc1893568d33a06d660f03681b743d3f'
    actual_hash = hashlib.sha256(PROBE.read_bytes()).hexdigest()
    if actual_hash != expected_hash:
        raise SystemExit('Original EGM probe changed since previous 300 mm run! Expected '+expected_hash+' but got '+actual_hash+'. Use original probe from this ZIP to perform clean A/B test.')
    if not Path('model/gesture_recognizer.task').is_file():
        raise SystemExit('Cannot find model/gesture_recognizer.task. Run from project root.')
    playback = Path(extra.playback_file)
    if not playback.is_file():
        raise SystemExit(f'Cannot find recording: {playback}. Check path relative to the project root.')
    if playback.suffix.lower() not in ('.db3', '.bag'):
        raise SystemExit(f'Expected a RealSense recording .db3 or .bag, got: {playback.suffix}')

    # NOTE: Input confirmation before activating camera; EGM script additionally requires VC ONLY + START.
    print('=== PLAYBACK nnew_back forth.db3 + EGM CONSTANT-X A/B ===')
    print('Uses ORIGINAL src.worker_perception.PerceptionWorker from existing main.py. ')
    print('Recorded RealSense + MediaPipe process frames, but hand pose NEVER reaches the EGM probe.')
    print('Robot motion still comes ONLY from unchanged deterministic X reference.')
    print('[PLAYBACK FILE]', playback.resolve())
    print('[PLAYBACK] repeat_playback=True; set_real_time(True); NO physical camera required')
    print('Verify +300 mm World/EGM X path in Virtual Controller; not safe for a real robot.')
    if input('Type LOAD PLAYBACK to enable recorded vision load, or Ctrl+C to cancel: ').strip() != 'LOAD PLAYBACK':
        raise SystemExit('Not armed.')

    # Use a distinct prefix to match EGM CSV and vision stats.
    if '--out' not in egm_args:
        name = 'VC_CONST_X_REPLAY_'+time.strftime('%Y%m%d_%H%M%S')+'.csv'
        egm_args += ['--out', str(Path('logs')/name)]
    out_path = Path(egm_args[egm_args.index('--out')+1])
    vision_path = out_path.with_name(out_path.stem+'_vision_load.csv')
    vision = VisionLoad(extra.playback_file, out_path.stem)
    try:
        print('[VISION] Starting original perception worker on recorded .db3 (MediaPipe + filter + gestures) ...')
        vision.start()
        spec = importlib.util.spec_from_file_location('egm_vc_original_probe',PROBE)
        original = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(original)
        old_argv = sys.argv
        try:
            sys.argv = [str(PROBE)]+egm_args
            original.main()  # the SAME 300 mm probe code, no editing and no patches
        finally:
            sys.argv = old_argv
    finally:
        vision.stop()
        vision.save(vision_path, PROBE, out_path)

if __name__ == '__main__':
    main()
