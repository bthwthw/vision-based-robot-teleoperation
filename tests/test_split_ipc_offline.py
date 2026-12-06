"""Offline tests: NO robot, NO UDP, NO camera, NO RobotStudio required.

From project root after copying new files:
    python tests/test_split_ipc_offline.py
"""
import multiprocessing as mp
import queue
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from src.egm_process_bridge import (
    _POSE_FIELDS, _CTRL_N, MirroredPoseState, ProcessPoseReader,
    SharedControls, ProcessStatusPublisher, configure_main,
)


class LocalPose:
    def __init__(self):
        self.pose = None
        self.timestamp = None

    def write(self, pose, timestamp):
        self.pose, self.timestamp = pose, timestamp

    def read(self):
        return self.pose, self.timestamp


def child_check_pose(pose_array, ctrl_array, q, start_event):
    q.put("ready")
    if not start_event.wait(5):
        return
    pose, ts = ProcessPoseReader(pose_array).read()
    active, axis, fresh = SharedControls(ctrl_array).snapshot()
    q.put((pose, ts, active, axis, fresh))


def check(condition, label):
    if not condition:
        raise AssertionError(label)
    print('[PASS]', label)


def main():
    ctx = mp.get_context('spawn')
    pa = ctx.Array('d', len(_POSE_FIELDS), lock=True)
    ca = ctx.Array('d', _CTRL_N, lock=True)
    q = ctx.Queue(maxsize=2)
    local = LocalPose()
    publisher = MirroredPoseState(local, pa)
    controls = SharedControls(ca)

    check(ProcessPoseReader(pa).read() == (None, None), 'No stale initial pose')
    ready = ctx.Event()
    child = ctx.Process(target=child_check_pose, args=(pa, ca, q, ready))
    child.start()
    check(q.get(timeout=5) == 'ready', 'Spawned child is ready')
    now = time.perf_counter()
    publisher.write({
        'position': [0.1, 0.2, 0.3], 'rot_cmd': -1, 'gripper': 'Open',
        'frame_received_mono': now-0.01, 'vision_publish_mono': now,
        'camera_frame_timestamp_ms': 12345.0, 'mp_timestamp_ms': 12345,
        'mp_submit_mono': now-0.009, 'mp_callback_mono': now-0.003,
        'rs_color_frame_no': 66, 'rs_depth_frame_no': 67}, 12.345)
    controls.publish(True, 'Y')
    pose, ts = local.read()
    check(pose['gripper'] == 'Open' and ts == 12.345, 'Local Vision/RWS pose untouched')

    ready.set()
    actual_pose, actual_ts, active, axis, fresh = q.get(timeout=5)
    child.join(timeout=5)
    check(child.exitcode == 0, 'Spawn child finished normally')
    check(actual_pose['position'] == [0.1,0.2,0.3] and actual_ts == 12.345,
          'Pose XYZ & camera timestamp received across OS processes')
    check(actual_pose['rot_cmd'] == -1 and actual_pose['gripper'] == 'Open'
          and actual_pose['rs_depth_frame_no'] == 67.0, 'Gestures + metadata preserved')
    check(active and axis == 'Y' and fresh, 'SPACE + axis received across processes')

    for i in range(20):
        publisher.write({'position': [i/100., 0.0, 0.0], 'rot_cmd': 0,
                         'vision_publish_mono': time.perf_counter()}, 100.+i)
    recent, ts = ProcessPoseReader(pa).read()
    check(abs(recent['position'][0]-.19)<1e-12 and ts == 119.0,
          'Latest-only IPC: overwritten targets do not queue up')

    with ca.get_lock():
        ca[2] = time.perf_counter() - 1.0
    check(SharedControls(ca).snapshot()[0] is False, 'GUI hang => SPACE released')
    with pa.get_lock():
        pa[10] = time.perf_counter() - 1.0  # vision_publish_mono
    check(ProcessPoseReader(pa).read() == (None, None), 'Stale vision target rejected')

    q2 = ctx.Queue(maxsize=1)
    st = ProcessStatusPublisher(q2)
    st.write_status({'linked': True, 'armed': False})
    st.write_status({'linked': True, 'armed': False})
    check(q2.get(timeout=3)[0] == 'status', 'EGM GUI status sent using bounded queue')

    class DummySystem:
        def __init__(self):
            self.shared_pose = LocalPose()
            self.selected_tool_axis = 'Z'
            self.teleop_active = False
            self.system_ready = True
        def set_teleop_state(self, active_target):
            self.teleop_active = bool(active_target and self.system_ready)
    class DummyMain:
        TeleopSystem = DummySystem
        DirectEgmWorker = None
    configure_main(DummyMain)
    system = DummyMain.TeleopSystem()
    system.set_teleop_state(True)
    check(SharedControls(system._split_bridge['ctrl']).snapshot()[0],
          'Original GUI clutch setter mirrored without editing main.py')

    print('\nALL SPLIT IPC OFFLINE TESTS PASSED; RobotStudio runtime NOT tested.')


if __name__ == '__main__':
    main()
