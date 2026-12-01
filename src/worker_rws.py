import time

from src.module_rws import RwsClient, RwsError

# 127.0.0.1
# 192.168.125.1
RWS_HOST = "127.0.0.1"
RWS_PORT = 80
GRIPPER_SIGNAL = "doGripperOpen"
# Normally-closed gripper: the output is energised (1) to OPEN it. Set to "Close" for a normally-open gripper.
GRIPPER_ACTIVE_WHEN = "Open"
STATE_TXT = {"Open": "OPEN", "Close": "CLOSED"}
MISMATCH_S = 1.0

POLL_S = 0.5
RETRY_S = 2.0
CMD_RETRY_S = 1.0
EVENT_KEEP = 5
WARN_MSGTYPE = 2


class RwsWorker:
    def __init__(self, system, host=RWS_HOST, port=RWS_PORT, signal=GRIPPER_SIGNAL):
        self.sys = system
        self.host, self.port, self.signal = host, port, signal

    def _publish(self, status, events):
        self.sys.shared_egm.write_rws({**status, "events": list(events)})

    def run(self):
        client = None
        last_id = None
        sig_path = None
        desired_prev = None
        events = []
        status = {"online": False, "err": "not connected"}
        t_poll = 0.0
        t_retry = 0.0
        t_cmd_retry = 0.0
        sig_missing = False
        mismatch_t0 = None
        gripper_txt = None
        last_write_err = None
        t_write_err = 0.0

        while self.sys.is_running:
            now = time.perf_counter()
            try:
                if client is None:
                    if now < t_retry:
                        time.sleep(0.05)
                        continue
                    client = RwsClient(self.host, self.port)
                    client.ctrl_state()
                    print(f"[RWS] Connected to {self.host}:{self.port}")
                    status = {"online": True}

                pose, _ = self.sys.shared_pose.read()
                cmd_state = None if pose is None else pose.get("gripper")
                desired = None if cmd_state is None else (1 if cmd_state == GRIPPER_ACTIVE_WHEN else 0)
                if desired is not None:
                    if desired_prev is None:
                        desired_prev = desired
                    elif desired != desired_prev and now >= t_cmd_retry:
                        try:
                            if sig_path is None:
                                sig_path = client.resolve_signal(self.signal)
                            client.set_signal(sig_path, desired)
                            print(f"[RWS] Gripper {STATE_TXT.get(cmd_state, cmd_state)} -> {self.signal}={desired}")
                            desired_prev = desired
                            last_write_err = None
                        except RwsError as e:
                            if "not found" in str(e):
                                sig_path = None
                                sig_missing = True
                            elif str(e).startswith("set "):
                                if str(e) != last_write_err:
                                    print(f"[RWS] Gripper write rejected: {e}")
                                last_write_err = str(e)
                                t_write_err = now
                            else:
                                raise
                            t_cmd_retry = now + CMD_RETRY_S

                if now - t_poll >= POLL_S:
                    t_poll = now
                    warnings = []
                    ctrl = client.ctrl_state()
                    if ctrl != "motoron":
                        warnings.append(f"CONTROLLER {ctrl.upper()}")
                    msgs = client.elog()
                    if msgs:
                        newest = max(m["id"] for m in msgs)
                        if last_id is None:
                            last_id = newest
                        else:
                            for m in sorted(msgs, key=lambda x: x["id"]):
                                if m["id"] > last_id and m["msgtype"] >= WARN_MSGTYPE:
                                    print(f"[RWS] {m['tstamp']} [{m['code']}] {m['title']}")
                                    events.append({"code": m["code"], "title": m["title"], "msgtype": m["msgtype"], "t": time.time()})
                            last_id = max(last_id, newest)
                            events = events[-EVENT_KEEP:]
                    gripper_do = None
                    try:
                        if sig_path is None:
                            sig_path = client.resolve_signal(self.signal)
                        gripper_do = client.get_signal(sig_path)
                        sig_missing = False
                    except RwsError as e:
                        sig_path = None
                        sig_missing = "not found" in str(e) or "404" in str(e)
                    if sig_missing:
                        warnings.append(f"GRIPPER SIGNAL '{self.signal}' NOT FOUND")
                    if last_write_err is not None and now - t_write_err < 10.0:
                        warnings.append("GRIPPER WRITE REJECTED - set signal Access Level = All")
                    other = "Close" if GRIPPER_ACTIVE_WHEN == "Open" else "Open"
                    actual_state = None if gripper_do is None else (GRIPPER_ACTIVE_WHEN if gripper_do == 1 else other)
                    gripper_txt = None if actual_state is None else STATE_TXT[actual_state]
                    if actual_state is not None and cmd_state is not None and actual_state != cmd_state:
                        mismatch_t0 = mismatch_t0 or now
                        if now - mismatch_t0 >= MISMATCH_S:
                            warnings.append(f"GRIPPER {STATE_TXT[actual_state]} BUT COMMAND IS {STATE_TXT[cmd_state]}")
                    else:
                        mismatch_t0 = None
                    status = {"online": True, "ctrl": ctrl, "opmode": client.op_mode(),
                              "gripper_do": gripper_do, "gripper_txt": gripper_txt, "warnings": warnings}
                    self._publish(status, events)
            except (RwsError, OSError, ValueError, KeyError, IndexError) as e:
                if status.get("online") or status.get("err") != str(e):
                    print(f"[RWS] {e}")
                client = None
                sig_path = None
                t_retry = time.perf_counter() + RETRY_S
                status = {"online": False, "err": str(e)}
                self._publish(status, events)
            time.sleep(0.05)
        print("[RWS] Closed")