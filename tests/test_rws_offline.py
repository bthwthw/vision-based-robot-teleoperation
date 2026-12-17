"""DO3 commissioning checks with no network, camera or robot."""
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from main import TeleopSystem
from src.worker_rws import RwsWorker, DO3_PATH, RwsError
from src.module_rws import RwsClient
from src.worker_perception import GESTURE_DO3


class FakeClient:
    mode = 'AUTO'
    ctrl = 'motoron'
    mismatch = False

    def __init__(self):
        self.writes = []

    def op_mode(self):
        return self.mode

    def ctrl_state(self):
        return self.ctrl

    def set_signal(self, path, value):
        self.writes.append((path, value))

    def get_signal(self, path):
        assert path == DO3_PATH
        return 1 - self.writes[-1][1] if self.mismatch else self.writes[-1][1]


def main():
    assert GESTURE_DO3 == {'Closed_Fist': 1, 'Open_Palm': 0}
    system = TeleopSystem(None, robot_mode='RC', enable_rws=True)
    system.is_running = True
    worker = RwsWorker(system)
    client = FakeClient()

    def prepare(value=1, **status_overrides):
        system.robot_mode = 'RC'
        system.teleop_active = True
        system._shared_controls.publish(True, 'Z', space_down=True)
        now = time.perf_counter()
        status = dict(linked=True, controller_ready=True, armed=True,
                      needs_release=False, status_mono_s=now)
        status.update(status_overrides)
        system.shared_egm.write_status(status)
        system.shared_do3_command.write(value, now)
        return value, now

    def rejected(command, *, writes=0):
        before = len(client.writes)
        try:
            worker._write_do3(client, *command)
        except RwsError:
            pass
        else:
            raise AssertionError('Unpermitted output command')
        assert len(client.writes) == before + writes

    for value in (1, 0):
        worker._write_do3(client, *prepare(value))
        assert client.writes[-1] == (DO3_PATH, value)
        event=worker.command_events[-1]
        assert event['result']=='confirmed' and event['readback']==value
        assert event['gesture_frame_mono_s'] <= event['post_mono_s'] <= event['readback_mono_s']
    for mode in ('RC_HOLD', 'VC'):
        cmd = prepare()
        system.robot_mode = mode
        rejected(cmd)
    cmd = prepare()
    system._shared_controls.publish(False, 'Z', space_down=False)
    rejected(cmd)
    cmd = prepare()
    with system._split_bridge['ctrl'].get_lock():
        system._split_bridge['ctrl'][2] = time.perf_counter() - 1
    rejected(cmd)
    for status in ({'linked': False}, {'armed': False}, {'needs_release': True},
                   {'controller_ready': False}, {'status_mono_s': time.perf_counter()-1}):
        rejected(prepare(**status))
    cmd = prepare()
    old = cmd[1] - 1
    system.shared_do3_command.write(1, old)
    rejected((1, old))
    cmd = prepare()
    system.shared_do3_command.write(0, time.perf_counter())
    rejected(cmd)
    client.mode = 'MANR'
    rejected(prepare())
    client.mode = 'AUTO'
    client.ctrl = 'motoroff'
    rejected(prepare())
    client.ctrl = 'motoron'
    client.mismatch = True
    rejected(prepare(), writes=1)
    assert worker.command_events[-1]['result']=='failed' and worker.command_events[-1]['readback']==0

    # Mock only HTTP transport: verify the real ABB request path and payload.
    requests = []
    http = RwsClient()
    http._request = lambda path, data=None: (requests.append((path, data)) or (204, ''))
    for value in (1, 0):
        http.set_signal(DO3_PATH, value)
        assert requests[-1] == (DO3_PATH + '?action=set', {'lvalue': value})
    print('PASS: DO3 mapping, write/readback, RC-only, SPACE, freshness, AUTO/motoron, HTTP payload')


if __name__ == '__main__':
    main()
