"""DO3 commissioning checks with no network, camera or robot."""
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from main import TeleopSystem
from src import worker_rws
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
    system.system_ready = True
    system.set_teleop_state(True,space_down=True)
    started=system.do3_clutch_started_mono_s
    system.set_teleop_state(True,space_down=True)
    assert system.do3_clutch_started_mono_s==started
    system.set_teleop_state(False,space_down=False)
    system.set_teleop_state(True,space_down=True)
    assert system.do3_clutch_started_mono_s>=started
    system.do3_clutch_started_mono_s=0.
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
        system.shared_do3_command.write((value,now), now)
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
    system.shared_do3_command.write((1,old), old)
    rejected((1, old))
    cmd = prepare()
    system.shared_do3_command.write((0,time.perf_counter()), time.perf_counter())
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

    # Slow RWS poll may miss the first frame of a held gesture; the most
    # recent matching frame is sufficient, not the gesture start timestamp.
    client.mismatch = False
    value,now = prepare()
    episode = now-.5
    system.shared_do3_command.write((value,episode),now)
    worker._write_do3(client,value,episode)
    assert worker.command_events[-1]['result']=='confirmed'
    # During the HTTP preflight, a fresh frame for the same episode is valid.
    value,episode = prepare()
    original_mode=client.op_mode
    client.op_mode=lambda: (system.shared_do3_command.write((value,episode),time.perf_counter()) or 'AUTO')
    worker._write_do3(client,value,episode)
    assert worker.command_events[-1]['post_frame_mono_s']>=episode
    # A changed/released gesture or new SPACE episode invalidates the old request.
    value,episode=prepare()
    client.op_mode=lambda: (system.shared_do3_command.write(None,time.perf_counter()) or 'AUTO')
    rejected((value,episode))
    client.op_mode=original_mode
    value,episode=prepare()
    system.do3_clutch_started_mono_s=episode+.001
    rejected((value,episode))
    system.do3_clutch_started_mono_s=0.

    # Exercise the real run-loop: refreshing the same episode must not repeat
    # POST, a new episode must POST, and a held gesture before connect is ignored.
    class PollClient(FakeClient):
        def __init__(self,*args,**kwargs): super().__init__()
        def get_signal(self,path): return self.writes[-1][1] if self.writes else 0
        def elog(self): return []
    poll=PollClient()
    worker=RwsWorker(system)
    prepare()
    steps=0
    episode=None
    def advance(_):
        nonlocal steps,episode
        steps+=1
        if steps==1:
            _,episode=prepare(1)
        elif steps in (2,3):
            system.shared_do3_command.write((1,episode),time.perf_counter())
        elif steps==4:
            system.shared_do3_command.write(None,time.perf_counter())
        elif steps==5:
            prepare(0)
        else:
            system.is_running=False
    original_client,original_sleep=worker_rws.RwsClient,worker_rws.time.sleep
    worker_rws.RwsClient=lambda *a,**k: poll
    worker_rws.time.sleep=advance
    try: worker.run()
    finally:
        worker_rws.RwsClient,worker_rws.time.sleep=original_client,original_sleep
    assert poll.writes==[(DO3_PATH,1),(DO3_PATH,0)],poll.writes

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
