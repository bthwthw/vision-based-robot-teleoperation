import math
import socket
import time
import numpy as np
from scipy.spatial.transform import Rotation as R

from src import egm_pb2

EGM_HOST = "127.0.0.1"
EGM_PORT = 6510

V_MAX = 0.25
W_MAX = math.radians(45.0)
A_LIN = 0.6
A_ANG = 2.5
LEAD_SOFT_M = 0.06
LEAD_MAX_M = 0.15
LEAD_SOFT_RAD = math.radians(12.0)
LEAD_MAX_RAD = math.radians(30.0)

FRAME_TOL_M = 0.005
FRAME_TOL_RAD = math.radians(2.0)
HOME_JOINT_TOL_DEG = 1.0

RX_TIMEOUT_S = 0.2
LINK_LOST_S = 1.0
DT_DEFAULT, DT_MIN, DT_MAX = 0.02, 0.001, 0.2

JOINT_LIMITS_DEG = [(-170.0, 170.0), (-100.0, 130.0), (-200.0, 70.0), (-270.0, 270.0), (-130.0, 130.0), (-360.0, 360.0)]
LIMIT_MARGIN_DEG = 5.0
WRIST_SING_DEG = 5.0
SHOULDER_SING_M = 0.05
SHOULDER_Z = 0.3991
UPPER_ARM_M = 0.448
FOREARM_M = math.hypot(0.451, 0.042)
TOOL_TO_WRIST_M = 0.243
REACH_WARN = 0.97
STATE_WARN_HOLD_S = 0.5


def kin_warnings(joints_deg, tcp_pos, tcp_rot):
    out = []
    if len(joints_deg) >= 6:
        for i, (lo, hi) in enumerate(JOINT_LIMITS_DEG):
            q = joints_deg[i]
            if q <= lo + LIMIT_MARGIN_DEG or q >= hi - LIMIT_MARGIN_DEG:
                out.append(f"J{i + 1} NEAR LIMIT ({q:.0f} deg)")
        if abs(joints_deg[4]) < WRIST_SING_DEG:
            out.append("WRIST SINGULARITY (J5 ~ 0)")
    wc = np.asarray(tcp_pos) - tcp_rot.apply([0.0, 0.0, TOOL_TO_WRIST_M])
    if math.hypot(wc[0], wc[1]) < SHOULDER_SING_M:
        out.append("SHOULDER SINGULARITY")
    if np.linalg.norm(wc - np.array([0.0, 0.0, SHOULDER_Z])) > REACH_WARN * (UPPER_ARM_M + FOREARM_M):
        out.append("ARM NEARLY STRETCHED")
    return out


def state_warnings(robot, lead_m):
    out = []
    if robot.motorState.state == egm_pb2.EgmMotorState.MOTORS_OFF:
        out.append("MOTORS OFF")
    if robot.mciState.state == egm_pb2.EgmMCIState.MCI_ERROR:
        out.append("EGM ERROR")
    elif robot.mciState.state == egm_pb2.EgmMCIState.MCI_STOPPED:
        out.append("EGM STOPPED")
    if robot.rapidExecState.state == egm_pb2.EgmRapidCtrlExecState.RAPID_STOPPED:
        out.append("RAPID STOPPED")
    if lead_m > 0.7 * LEAD_MAX_M:
        out.append(f"ROBOT NOT FOLLOWING (lag {lead_m * 1000:.0f} mm)")
    return out


class _Session:
    def __init__(self):
        self.linked = False
        self.t_rx = 0.0
        self.t_tx = None
        self.ref_pos = None
        self.ref_rot = None
        self.q_prev = None
        self.armed = False
        self.checked = False
        self.seq = 0
        self.warn_t0 = {}
        self.vel = np.zeros(3)
        self.wvel = np.zeros(3)


class EgmWorker:
    def __init__(self, system, host=EGM_HOST, port=EGM_PORT):
        self.sys = system
        self.addr = (host, port)

    def _check_frame(self, st, fb_pos, fb_rot, joints):
        home = self.sys.shared_egm.read_home()
        if home is None:
            return
        st.checked = True
        q_home = np.array(home["q_deg"])
        if len(joints) < 6 or np.max(np.abs(np.array(joints[:6]) - q_home)) > HOME_JOINT_TOL_DEG:
            st.armed = True
            print("[EGM WARN] Robot not at home joints: frame check skipped")
            return
        w, x, y, z = home["quat_wxyz"]
        dp = np.linalg.norm(fb_pos - np.array(home["position"]))
        da = (fb_rot * R.from_quat([x, y, z, w]).inv()).magnitude()
        if dp <= FRAME_TOL_M and da <= FRAME_TOL_RAD:
            st.armed = True
            print(f"[EGM] Frame check OK (pos err {dp * 1000:.1f} mm, rot err {math.degrees(da):.2f} deg)")
        else:
            print(f"[EGM ERROR] Frame mismatch at home joints: pos err {dp * 1000:.1f} mm, rot err {math.degrees(da):.2f} deg")
            print(f"[EGM ERROR] feedback pos={np.round(fb_pos, 4).tolist()} expected={np.round(home['position'], 4).tolist()}")
            print("[EGM ERROR] Check tooldata TCP, work object and EGM frames. Holding position")

    @staticmethod
    def _advance(st, tgt, fb_pos, fb_rot, dt):
        tgt_pos = np.asarray(tgt["position"], dtype=float)
        w, x, y, z = tgt["quat_wxyz"]
        tgt_rot = R.from_quat([x, y, z, w])

        d = tgt_pos - st.ref_pos
        dist = float(np.linalg.norm(d))
        v_des = np.zeros(3)
        if dist > 1e-6:
            direction = d / dist
            v_mag = min(V_MAX, math.sqrt(2.0 * A_LIN * dist))
            away = st.ref_pos - fb_pos
            lead = float(np.linalg.norm(away))
            if lead > LEAD_SOFT_M and float(np.dot(direction, away)) > 0.0:
                v_mag *= max(0.0, (LEAD_MAX_M - lead) / (LEAD_MAX_M - LEAD_SOFT_M))
            v_des = direction * v_mag
        dv = v_des - st.vel
        n = float(np.linalg.norm(dv))
        max_dv = A_LIN * dt
        st.vel = v_des if n <= max_dv else st.vel + dv * (max_dv / n)
        step = st.vel * dt
        if float(np.linalg.norm(step)) >= dist:
            step = d
            st.vel = np.zeros(3)
        st.ref_pos = st.ref_pos + step

        rv = (tgt_rot * st.ref_rot.inv()).as_rotvec()
        ang = float(np.linalg.norm(rv))
        w_des = np.zeros(3)
        if ang > 1e-6:
            axis = rv / ang
            w_mag = min(W_MAX, math.sqrt(2.0 * A_ANG * ang))
            rv_lead = (st.ref_rot * fb_rot.inv()).as_rotvec()
            lead_a = float(np.linalg.norm(rv_lead))
            if lead_a > LEAD_SOFT_RAD and float(np.dot(axis, rv_lead)) > 0.0:
                w_mag *= max(0.0, (LEAD_MAX_RAD - lead_a) / (LEAD_MAX_RAD - LEAD_SOFT_RAD))
            w_des = axis * w_mag
        dw = w_des - st.wvel
        n = float(np.linalg.norm(dw))
        max_dw = A_ANG * dt
        st.wvel = w_des if n <= max_dw else st.wvel + dw * (max_dw / n)
        step_rv = st.wvel * dt
        if float(np.linalg.norm(step_rv)) >= ang:
            step_rv = rv
            st.wvel = np.zeros(3)
        st.ref_rot = R.from_rotvec(step_rv) * st.ref_rot

    def run(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if hasattr(socket, "SIO_UDP_CONNRESET"):
            sock.ioctl(socket.SIO_UDP_CONNRESET, False)
        sock.bind(self.addr)
        sock.settimeout(RX_TIMEOUT_S)
        print(f"[EGM] Listening on {self.addr[0]}:{self.addr[1]}")

        st = _Session()
        try:
            while self.sys.is_running:
                try:
                    data, peer = sock.recvfrom(4096)
                except socket.timeout:
                    if st.linked and time.perf_counter() - st.t_rx > LINK_LOST_S:
                        print("[EGM] Link lost")
                        st = _Session()
                        self.sys.shared_egm.write_status({"linked": False, "was_linked": True})
                    continue
                except OSError:
                    continue

                t_in = time.perf_counter()
                robot = egm_pb2.EgmRobot()
                try:
                    robot.ParseFromString(data)
                except Exception:
                    continue
                fb = robot.feedBack
                if not (fb.HasField("cartesian") and fb.cartesian.HasField("pos") and fb.cartesian.HasField("orient")):
                    continue

                c = fb.cartesian
                fb_pos = np.array([c.pos.x, c.pos.y, c.pos.z]) / 1000.0
                fb_rot = R.from_quat([c.orient.u1, c.orient.u2, c.orient.u3, c.orient.u0])
                joints = list(fb.joints.joints)

                st.t_rx = t_in
                if not st.linked:
                    st.linked = True
                    print(f"[EGM] Link up from {peer[0]}:{peer[1]}")
                if st.ref_pos is None:
                    st.ref_pos, st.ref_rot = fb_pos.copy(), fb_rot
                if not st.checked:
                    self._check_frame(st, fb_pos, fb_rot, joints)

                dt = DT_DEFAULT if st.t_tx is None else min(max(t_in - st.t_tx, DT_MIN), DT_MAX)
                st.t_tx = t_in

                tgt_gap = 0.0
                if not st.armed or not self.sys.teleop_active:
                    st.ref_pos, st.ref_rot = fb_pos.copy(), fb_rot
                    st.vel = np.zeros(3)
                    st.wvel = np.zeros(3)
                else:
                    tgt = self.sys.shared_egm.read_target()
                    if tgt is not None:
                        self._advance(st, tgt, fb_pos, fb_rot, dt)
                        tgt_gap = float(np.linalg.norm(np.asarray(tgt["position"]) - st.ref_pos))

                q = st.ref_rot.as_quat()
                if st.q_prev is not None and float(np.dot(q, st.q_prev)) < 0.0:
                    q = -q
                st.q_prev = q

                st.seq += 1
                reply = egm_pb2.EgmSensor()
                reply.header.seqno = st.seq
                reply.header.tm = int(time.time() * 1000) & 0xFFFFFFFF
                reply.header.mtype = egm_pb2.EgmHeader.MSGTYPE_CORRECTION
                p = reply.planned.cartesian
                p.pos.x, p.pos.y, p.pos.z = (st.ref_pos * 1000.0).tolist()
                p.orient.u0, p.orient.u1, p.orient.u2, p.orient.u3 = q[3], q[0], q[1], q[2]
                sock.sendto(reply.SerializeToString(), peer)
                proc_ms = (time.perf_counter() - t_in) * 1000.0

                pb_state = getattr(self.sys, "shared_pb_state", None)
                if pb_state is not None:
                    fq = [c.orient.u0, c.orient.u1, c.orient.u2, c.orient.u3]
                    q_rad = np.radians(joints[:6]).tolist() if len(joints) >= 6 else [0.0] * 6
                    pb_state.write({"tcp_pos": fb_pos.tolist(), "tcp_quat_wxyz": fq, "q": q_rad}, time.time())

                lead_m = float(np.linalg.norm(st.ref_pos - fb_pos))
                held = {}
                for wmsg in state_warnings(robot, lead_m):
                    key = wmsg.split(" (")[0]
                    st.warn_t0.setdefault(key, t_in)
                    held[key] = wmsg
                st.warn_t0 = {k: v for k, v in st.warn_t0.items() if k in held}
                warnings = [held[k] for k, t0 in st.warn_t0.items() if t_in - t0 >= STATE_WARN_HOLD_S]
                warnings += kin_warnings(joints, fb_pos, fb_rot)

                self.sys.shared_egm.write_status({
                    "linked": True, "armed": st.armed, "warnings": warnings,
                    "lead_mm": lead_m * 1000.0,
                    "tgt_gap_mm": tgt_gap * 1000.0,
                    "motors": int(robot.motorState.state), "mci": int(robot.mciState.state),
                    "rapid": int(robot.rapidExecState.state), "proc_ms": proc_ms,
                })
        finally:
            sock.close()
            print("[EGM] Closed")