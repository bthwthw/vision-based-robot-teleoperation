"""Offline process and latest-only IPC smoke test; no RobotStudio dependency."""
import sys
import time
import multiprocessing as mp
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from src.egm_process_bridge import (  # noqa: E402
    MirroredPoseState, ProcessPoseReader, SharedControls,
)


from main import _create_ipc_bridge, TeleopSystem


class DummyLocalPose:
    def __init__(self):
        self.data = None

    def write(self, pose, timestamp):
        self.data = pose, timestamp

    def read(self):
        return self.data


def child_check(pose_array, ctrl_array, result_queue, ready_event, go_event):
    # Child uses its own interpreter (spawn). Handshake so 200ms pose TTL is not
    # consumed by Python interpreter startup, which may be slow on Windows.
    ready_event.set()
    assert go_event.wait(timeout=8), "parent did not publish pose"
    pose, timestamp = ProcessPoseReader(pose_array).read()
    active, axis, fresh = SharedControls(ctrl_array).snapshot()
    result_queue.put((pose, timestamp, active, axis, fresh))


def main():
    bridge = _create_ipc_bridge()
    local = DummyLocalPose()
    mirror = MirroredPoseState(local, bridge['pose'])
    controls = SharedControls(bridge['ctrl'])
    hand = {
        'position': [0.12, 0.05, 0.48],
        'rot_cmd': 1, 'gripper': 'Open',
        'vision_publish_mono': None,
    }
    q = bridge['ctx'].Queue()
    ready_event = bridge['ctx'].Event()
    go_event = bridge['ctx'].Event()
    p = bridge['ctx'].Process(target=child_check, args=(bridge['pose'], bridge['ctrl'], q, ready_event, go_event))
    p.start()
    assert ready_event.wait(timeout=8), 'child startup timeout'
    now = time.perf_counter()
    hand['vision_publish_mono'] = now
    mirror.write(hand, now)
    assert local.read() == (hand, now)
    controls.publish(True, 'X')
    go_event.set()
    result = q.get(timeout=8)
    p.join(timeout=8)
    assert p.exitcode == 0, f'child failed: {p.exitcode}'
    pose, ts, active, axis, fresh = result
    assert pose['position'] == hand['position'] and pose['rot_cmd'] == 1
    assert pose['gripper'] == 'Open' and active and axis == 'X' and fresh
    assert abs(ts - now) < .001
    # Latest-only: writing a replacement overwrites the previous target.
    mirror.write(dict(hand, position=[0.2, 0.3, 0.4], vision_publish_mono=time.perf_counter()), time.perf_counter())
    latest, _ = ProcessPoseReader(bridge['pose']).read()
    assert latest['position'] == [0.2, 0.3, 0.4]
    # Fail-closed clutch on fresh GUI release; no queue of control events.
    controls.publish(False, 'X')
    assert not controls.snapshot()[0]
    # Focus loss is not a physical release; stale heartbeat cannot re-arm.
    controls.publish(False, 'X', space_down=True)
    assert controls.raw_snapshot() == (False, 'X', True, True)
    with bridge['ctrl'].get_lock():
        bridge['ctrl'][2] = time.perf_counter() - 1.0
    assert controls.raw_snapshot() == (False, 'X', False, True)
    # Delayed frames and explicit invalidation must not keep moving targets alive.
    now = time.perf_counter()
    mirror.write(dict(hand, frame_received_mono=now-1, vision_publish_mono=now), now)
    assert ProcessPoseReader(bridge['pose']).read() == (None, None)
    mirror.write(None, now)
    assert ProcessPoseReader(bridge['pose']).read() == (None, None)
    assert TeleopSystem(None, robot_mode='VC').egm_endpoint == ('127.0.0.1', '127.0.0.1', 6510)
    for mode in ('RC_HOLD','RC'):
        system=TeleopSystem(None, robot_mode=mode)
        assert system.robot_mode==mode and system.egm_endpoint==('192.168.125.5','192.168.125.1',6510)
        assert TeleopSystem(None, robot_mode=mode, enable_rws=True).shared_do3_command is not None
        for playback,rws in [('recorded',False),('recorded',True)]:
            try:
                TeleopSystem(playback, robot_mode=mode, enable_rws=rws)
            except ValueError:
                pass
            else:
                raise AssertionError('RC must reject playback')
    try:
        TeleopSystem(None, robot_mode='VC', enable_rws=True)
    except ValueError:
        pass
    else:
        raise AssertionError('VC must reject physical RWS')
    print('PASS: spawned process, hand pose, physical SPACE, freshness, invalidation, RC mode restrictions')


if __name__ == '__main__':
    mp.freeze_support()
    main()
