import os
import time

from src.module_rws import RwsClient, RwsError

RWS_HOST = "192.168.125.1"
RWS_PORT = 80
DO3_SIGNAL = "DSQC1030_0_DO3"
DO3_PATH = f"/rw/iosystem/signals/EtherNetIP/DSQC1030/{DO3_SIGNAL}"
COMMAND_MAX_AGE_S = 0.20
EGM_STATUS_MAX_AGE_S = 0.20
POLL_S = 0.5
RETRY_S = 2.0
EVENT_KEEP = 5
WARN_MSGTYPE = 2


class RwsWorker:
    def __init__(self, system):
        self.sys = system
        self.command_events = []

    def _publish(self, status, events):
        self.sys.shared_egm.write_rws({**status, "events": list(events)})

    def _current_frame(self, value, episode):
        if not (self.sys.robot_mode=='RC' and self.sys.is_running and self.sys.teleop_active):
            return None
        active,_,fresh,space_down=self.sys._shared_controls.raw_snapshot()
        status=self.sys.shared_egm.read_status()
        now=time.perf_counter()
        command, timestamp = self.sys.shared_do3_command.read()
        if (active and fresh and space_down and status.get('linked') and status.get('controller_ready')
                and status.get('armed') and not status.get('needs_release',True)
                and 0 <= now-status.get('status_mono_s',-1e9) <= EGM_STATUS_MAX_AGE_S
                and 0 <= now-timestamp <= COMMAND_MAX_AGE_S
                and episode >= self.sys.do3_clutch_started_mono_s
                and command == (value, episode)):
            return timestamp
        return None

    def _write_do3(self, client, value, episode):
        _, timestamp = self.sys.shared_do3_command.read()
        event = {'requested': value, 'gesture_start_mono_s': episode, 'gesture_frame_mono_s': timestamp,
                 'attempt_mono_s': time.perf_counter(), 'post_mono_s': None,
                 'post_frame_mono_s': None,
                 'readback_mono_s': None, 'readback': None, 'result': 'failed'}
        try:
            self._write_do3_checked(client, value, episode, event)
            event['result'] = 'confirmed'
        except Exception as exc:
            event['error'] = str(exc)
            raise
        finally:
            self.command_events.append(event)

    def _write_do3_checked(self, client, value, episode, event):
        if self._current_frame(value, episode) is None:
            raise RwsError('DO3 command expired or not armed; repeat gesture when ready')
        mode = client.op_mode().upper()
        ctrl = client.ctrl_state().lower()
        if mode != "AUTO" or ctrl != "motoron":
            raise RwsError(f"write blocked in {mode}/{ctrl}")
        timestamp = self._current_frame(value, episode)
        if timestamp is None:
            raise RwsError('DO3 command expired or not armed; repeat gesture when ready')
        event['post_frame_mono_s'] = timestamp
        event['post_mono_s'] = time.perf_counter()
        client.set_signal(DO3_PATH, value)
        actual = client.get_signal(DO3_PATH)
        event['readback_mono_s'] = time.perf_counter()
        event['readback'] = actual
        if actual != value:
            raise RwsError(f"readback {actual}, requested {value}")
        print(f"[RWS] {DO3_SIGNAL}={actual}")

    def run(self):
        client = None
        last_id = None
        last_command = 0.0
        events = []
        status = {"online": False, "err": "not connected"}
        t_poll = 0.0
        t_retry = 0.0
        last_write_err = None
        t_write_err = 0.0

        while self.sys.is_running:
            now = time.perf_counter()
            try:
                if client is None:
                    if now < t_retry:
                        time.sleep(0.05)
                        continue
                    password = os.getenv("ABB_RWS_PASSWORD")
                    credentials = {"pwd": password} if password else {}
                    client = RwsClient(RWS_HOST, RWS_PORT, **credentials)
                    client.ctrl_state()
                    # A reconnect requires a new gesture.
                    last_command = time.perf_counter()
                    print(f"[RWS] Connected to {RWS_HOST}:{RWS_PORT}")
                    status = {"online": True}

                command, _ = self.sys.shared_do3_command.read()
                if command is not None and command[0] in (0,1) and command[1] > last_command:
                    value, episode = command
                    last_command = episode
                    try:
                        self._write_do3(client, value, episode)
                    except RwsError as e:
                        print(f"[RWS] DO3: {e}")
                        last_write_err, t_write_err = str(e), now
                    else:
                        last_write_err = None

                if now - t_poll >= POLL_S:
                    t_poll = now
                    warnings = []
                    ctrl = client.ctrl_state()
                    if ctrl.lower() not in ("motoron", "motoroff"):
                        warnings.append(f"CONTROLLER {ctrl.upper()}")
                    try:
                        do3 = client.get_signal(DO3_PATH)
                    except RwsError as e:
                        do3 = None
                        warnings.append(f"DO3 read: {str(e).rsplit(' -> ', 1)[-1]}"[:72])
                    if last_write_err is not None and now - t_write_err < 10.0:
                        warnings.append(f"DO3: {last_write_err.rsplit(' -> ', 1)[-1]}"[:72])
                    msgs = client.elog()
                    if msgs:
                        newest = max(m["id"] for m in msgs)
                        if last_id is None:
                            last_id = newest
                        else:
                            for m in sorted(msgs, key=lambda message: message["id"]):
                                if m["id"] > last_id and m["msgtype"] >= WARN_MSGTYPE:
                                    print(f"[RWS] {m['tstamp']} [{m['code']}] {m['title']}")
                                    events.append({"code": m["code"], "title": m["title"],
                                                   "msgtype": m["msgtype"], "t": time.time()})
                            last_id = max(last_id, newest)
                            events = events[-EVENT_KEEP:]
                    status = {"online": True, "ctrl": ctrl, "opmode": client.op_mode(),
                              "do3": do3, "warnings": warnings}
                    self._publish(status, events)
            except (RwsError, OSError, ValueError, KeyError, IndexError) as e:
                if status.get("online") or status.get("err") != str(e):
                    print(f"[RWS] {e}")
                client = None
                t_retry = time.perf_counter() + RETRY_S
                status = {"online": False, "err": str(e)}
                self._publish(status, events)
            time.sleep(0.05)
        print("[RWS] Closed")
