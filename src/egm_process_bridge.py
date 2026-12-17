"""Process isolation for DirectEgmWorker (RobotStudio Virtual Controller only).

Keep the original Motion/EGM worker unmodified.  Main/vision/RWS remain in the
parent process.  This module only mirrors the *latest* pose + controls through
small synchronized shared arrays; it relays EGM display status by a bounded queue.
No Manager, socket-based IPC, or unbounded target FIFO is used.

This is a diagnostics/research controller, NOT a safety-rated robot stop.
"""

import math
import multiprocessing as mp
import queue
import time
import traceback
from pathlib import Path


# IEEE doubles: atomic snapshot is guaranteed by multiprocessing.Array lock.
# Each record overwrites the previous one; no pose queue can accumulate.
_POSE_FIELDS = (
    'version', 'write_mono_s', 'frame_timestamp_s', 'has_position',
    'x_m', 'y_m', 'z_m', 'rot_cmd', 'gripper_code',
    'frame_received_mono', 'vision_publish_mono',
    'camera_frame_timestamp_ms', 'mp_timestamp_ms',
    'mp_submit_mono', 'mp_callback_mono',
    'rs_color_frame_no', 'rs_depth_frame_no',
)
_I = {key: index for index, key in enumerate(_POSE_FIELDS)}
_CTRL_N = 5  # active, axis, GUI heartbeat, version, physical SPACE
_AXIS_TO_N = {'X': 1, 'Y': 2, 'Z': 3}
_N_TO_AXIS = {v: k for k, v in _AXIS_TO_N.items()}
_GRIPPER_TO_N = {None: 0, 'Open': 1, 'Close': 2}
_N_TO_GRIPPER = {v: k for k, v in _GRIPPER_TO_N.items()}
POSE_MAX_AGE_S = 0.20       # Match DirectEgmWorker.HAND_STALE_S
GUI_MAX_AGE_S = 0.35        # Stale UI => SPACE released, conservative default
STATUS_MIN_INTERVAL_S = 0.05  # ~20 GUI status updates per second, not 250


def _number(value):
    if value is None:
        return float('nan')
    try:
        v = float(value)
    except (TypeError, ValueError):
        return float('nan')
    return v if math.isfinite(v) else float('nan')


def _optional(value):
    return None if not math.isfinite(value) else float(value)


class MirroredPoseState:
    """Parent-side adapter: original SharedPoseState still serves RWS/GUI.

    Only the latest pose is mirrored to shared memory.  The main program's
    PerceptionWorker and RwsWorker are unchanged.
    """
    def __init__(self, local_pose, shared_array):
        self._local = local_pose
        self._shared = shared_array

    def write(self, pose, timestamp):
        # Preserve original behavior for the local Vision/RWS workers first.
        self._local.write(pose, timestamp)
        values = [float('nan')] * len(_POSE_FIELDS)
        values[_I['write_mono_s']] = time.perf_counter()
        values[_I['frame_timestamp_s']] = _number(timestamp)
        if isinstance(pose, dict):
            p = pose.get('position')
            if p is not None and len(p) == 3:
                xyz = [_number(x) for x in p]
                if all(math.isfinite(x) for x in xyz):
                    values[_I['has_position']] = 1.0
                    for j, x in enumerate(xyz):
                        values[_I['x_m'] + j] = x
            values[_I['rot_cmd']] = _number(pose.get('rot_cmd', 0))
            values[_I['gripper_code']] = float(_GRIPPER_TO_N.get(pose.get('gripper'), 0))
            for key in ('frame_received_mono', 'vision_publish_mono',
                        'camera_frame_timestamp_ms', 'mp_timestamp_ms',
                        'mp_submit_mono', 'mp_callback_mono',
                        'rs_color_frame_no', 'rs_depth_frame_no'):
                values[_I[key]] = _number(pose.get(key))
        with self._shared.get_lock():
            values[_I['version']] = self._shared[_I['version']] + 1.0
            self._shared[:] = values

    def read(self):
        return self._local.read()


class ProcessPoseReader:
    def __init__(self, shared_array):
        self._shared = shared_array

    def read(self):
        with self._shared.get_lock():
            values = self._shared[:]
        if (values[_I['version']] <= 0.0 or values[_I['has_position']] != 1.0
                or not math.isfinite(values[_I['write_mono_s']])):
            return None, None
        # Reject old poses even if a delayed frame arrived just now.
        published = values[_I['frame_received_mono']]
        if not math.isfinite(published):
            published = values[_I['vision_publish_mono']]
        if not math.isfinite(published):
            published = values[_I['write_mono_s']]
        if not 0 <= time.perf_counter() - published <= POSE_MAX_AGE_S:
            return None, None
        pose = {
            'position': [values[_I['x_m']], values[_I['y_m']], values[_I['z_m']]],
            'rot_cmd': int(values[_I['rot_cmd']]) if math.isfinite(values[_I['rot_cmd']]) else 0,
            'gripper': _N_TO_GRIPPER.get(int(values[_I['gripper_code']]), None)
                       if math.isfinite(values[_I['gripper_code']]) else None,
        }
        for key in ('frame_received_mono', 'vision_publish_mono',
                    'camera_frame_timestamp_ms', 'mp_timestamp_ms',
                    'mp_submit_mono', 'mp_callback_mono',
                    'rs_color_frame_no', 'rs_depth_frame_no'):
            pose[key] = _optional(values[_I[key]])
        return pose, _optional(values[_I['frame_timestamp_s']])


class SharedControls:
    """GUI heartbeat and clutch state. GUI stall always releases SPACE."""
    def __init__(self, array):
        self._shared = array

    def publish(self, active, axis, space_down=None):
        if space_down is None:
            space_down = active
        with self._shared.get_lock():
            self._shared[:] = [float(bool(active)), float(_AXIS_TO_N.get(str(axis).upper(), 3)),
                               time.perf_counter(), self._shared[3] + 1.0, float(bool(space_down))]

    def raw_snapshot(self):
        with self._shared.get_lock():
            active, axis, tick, version, space_down = self._shared[:]
        fresh = version > 0 and 0 <= time.perf_counter() - tick <= GUI_MAX_AGE_S
        return bool(active) and fresh, _N_TO_AXIS.get(int(axis), 'Z'), fresh, bool(space_down)

    def snapshot(self):
        return self.raw_snapshot()[:3]


class ProcessStatusPublisher:
    def __init__(self, q):
        self._queue = q
        self._last = 0.0
        self._last_key = None

    def write_status(self, status):
        now = time.perf_counter()
        key = (status.get('linked'), status.get('controller_ready'),
               status.get('armed'), status.get('controller_reason'), status.get('needs_release'),
               status.get('guard_status'))
        if key == self._last_key and (now - self._last) < STATUS_MIN_INTERVAL_S:
            return
        try:
            self._queue.put_nowait(('status', {**status, 'status_mono_s':now}))
        except queue.Full:
            return  # Never block 250-Hz EGM on GUI telemetry.
        self._last, self._last_key = now, key


def _child_entry(pose_array, controls_array, stop_event, status_queue, log_prefix, endpoint, robot_mode='VC'):
    """Import the original worker INSIDE the child; no main.py/camera imports."""
    class ChildSystem:
        def __init__(self):
            self.shared_pose = ProcessPoseReader(pose_array)
            self.shared_egm = ProcessStatusPublisher(status_queue)
            self.controls = SharedControls(controls_array)
            self.log_prefix = log_prefix
            self.egm_endpoint = endpoint
            self.robot_mode = robot_mode
            self.system_ready = False

        @property
        def is_running(self):
            return not stop_event.is_set()

        def control_snapshot(self):
            return self.controls.raw_snapshot()

        @property
        def teleop_active(self):
            return self.controls.snapshot()[0]

        @property
        def selected_tool_axis(self):
            return self.controls.snapshot()[1]

    try:
        from src.worker_direct_egm import DirectEgmWorker
        print('[SPLIT EGM] Child started; Python interpreter/GIL separate from Vision.', flush=True)
        DirectEgmWorker(ChildSystem()).run()
    except BaseException as exc:
        detail = ''.join(traceback.format_exception(type(exc), exc, exc.__traceback__))
        print('[SPLIT EGM ERROR]', detail, flush=True)
        try:
            status_queue.put_nowait(('error', detail[-4000:]))
        except queue.Full:
            pass
        raise


class MultiprocessEgmWorker:
    """Drop-in DirectEgmWorker replacement for original TeleopSystem.start_all.

    run() is called by the existing EgmTh in the *parent*.  Actual EGM worker
    runs in a new OS process.  Only the child opens UDP port 6510.
    """
    def __init__(self, system):
        self.sys = system
        self._child = None
        self.metrics_path = str(Path('logs') / f'{system.log_prefix}_direct_met.csv')

    def run(self):
        bridge = self.sys._split_bridge
        if not bridge['ctx'].get_start_method() == 'spawn':
            raise RuntimeError('Only multiprocessing spawn is supported')
        child = bridge['ctx'].Process(
            target=_child_entry,
            args=(bridge['pose'], bridge['ctrl'], bridge['stop'], bridge['status'], self.sys.log_prefix, self.sys.egm_endpoint, getattr(self.sys,'robot_mode','VC')),
            name='IsolatedEgmWorker', daemon=False)
        self._child = child
        child.start()
        print('[SPLIT EGM] PID:', child.pid, flush=True)
        try:
            while self.sys.is_running and child.is_alive():
                try:
                    kind, payload = bridge['status'].get(timeout=.06)
                except queue.Empty:
                    continue
                if kind == 'status':
                    self.sys.shared_egm.write_status(payload)
                    self.sys.system_ready = bool(payload.get('linked'))
                elif kind == 'error':
                    print('[SPLIT EGM] Child reported error:', payload, flush=True)
            if not self.sys.is_running:
                bridge['stop'].set()
            child.join(timeout=7.0)
            if child.is_alive():
                print('[SPLIT EGM] Graceful shutdown timeout; terminating CHILD (VC ONLY).', flush=True)
                child.terminate()
                child.join(timeout=3.0)
                self.metrics_path = None  # A force-terminated CSV may be incomplete.
            elif child.exitcode not in (0, None):
                print('[SPLIT EGM] Child exited with code', child.exitcode, flush=True)
                if not Path(self.metrics_path).is_file():
                    self.metrics_path = None
        finally:
            bridge['stop'].set()
            self.sys.system_ready = False
            self.sys.teleop_active = False
            self.sys.shared_egm.write_status({
                'linked': False, 'was_linked': True, 'armed': False,
                'controller_ready': False, 'warnings': ['EGM child disconnected/stopped']})
            if self.metrics_path and not Path(self.metrics_path).is_file():
                self.metrics_path = None
            print('[SPLIT EGM] Process stopped. Metrics:', self.metrics_path, flush=True)


def configure_main(original_main):
    """Patch only constructor/wiring IN MEMORY; never overwrite main.py."""
    OriginalSystem = original_main.TeleopSystem

    class SplitTeleopSystem(OriginalSystem):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            ctx = mp.get_context('spawn')
            pose_array = ctx.Array('d', len(_POSE_FIELDS), lock=True)
            ctrl_array = ctx.Array('d', _CTRL_N, lock=True)
            stop = ctx.Event()
            status = ctx.Queue(maxsize=8)
            self._split_bridge = {
                'ctx': ctx, 'pose': pose_array, 'ctrl': ctrl_array,
                'stop': stop, 'status': status}
            self.shared_pose = MirroredPoseState(self.shared_pose, pose_array)
            SharedControls(ctrl_array).publish(False, self.selected_tool_axis)
            print('[SPLIT] Vision+GUI+RWS parent; Motion+EGM child. Original main.py unchanged.')

        def set_teleop_state(self, active_target):
            super().set_teleop_state(active_target)
            # Called every GUI iteration. Stale main/GUI automatically releases SPACE.
            SharedControls(self._split_bridge['ctrl']).publish(
                self.teleop_active, self.selected_tool_axis)

    original_main.TeleopSystem = SplitTeleopSystem
    original_main.DirectEgmWorker = MultiprocessEgmWorker
    return SplitTeleopSystem
