"""Virtual-controller-only Cartesian EGM test backend.
No cuRobo / PyBullet / RWS. Refuses non-loopback peers and bind interfaces.
Not a safety-rated real-robot controller.
"""
import math
import socket
import time
import numpy as np
from scipy.spatial.transform import Rotation as R
from src import egm_pb2

BIND_IP = '127.0.0.1'
PORT = 6510
MAX_V_MPS = .100
MAX_A_MPS2 = .300
MAX_RELATIVE_M = .080
MAX_HAND_STEP_M = .060
HAND_STALE_S = .20
# ABB TCP local frame mapping, copied from existing cuRobo controller:
CAM_TO_LOCAL = np.array([[1., 0., 0.], [0., 0., -1.], [0., 1., 0.]])
GAIN = 1.5

class DirectEgmWorker:
    def __init__(self, system):
        self.sys = system
        self.status = 'Waiting for Virtual Controller feedback'

    def run(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if hasattr(socket, 'SIO_UDP_CONNRESET'):
            sock.ioctl(socket.SIO_UDP_CONNRESET, False)
        sock.bind((BIND_IP, PORT))
        sock.settimeout(.2)
        print(f'[DIRECT EGM / VIRTUAL ONLY] Listening on {BIND_IP}:{PORT}')
        last_hand_ts = None
        last_hand_tick = -1e9
        last_hand = None
        prev_press = False
        inhibit = True  # require released SPACE after launch / a new session
        anchored = False
        p_hand0 = p_tcp0 = q_tcp0 = None
        ref = None
        vel = np.zeros(3)
        prev_time = None
        seq = 0
        peer_last = None
        rx_last = time.monotonic()
        try:
            while self.sys.is_running:
                try:
                    dat, peer = sock.recvfrom(4096)
                except socket.timeout:
                    if time.monotonic() - rx_last > .5:
                        self.sys.shared_egm.write_status({'linked': False, 'armed': False, 'warnings': ['EGM feedback missing']})
                        anchored = False
                        inhibit = True
                        prev_time = None
                        peer_last = None
                    continue
                if peer[0] != '127.0.0.1':
                    print('[DIRECT EGM] Rejected non-loopback peer', peer)
                    continue
                t = time.monotonic()
                rx_last = t
                if peer_last is not None and peer != peer_last:
                    anchored = False
                    inhibit = True
                    ref = None
                peer_last = peer
                msg = egm_pb2.EgmRobot()
                try:
                    msg.ParseFromString(dat)
                    fb = msg.feedBack
                    if not (fb.HasField('cartesian') and fb.cartesian.HasField('pos') and fb.cartesian.HasField('orient') and fb.HasField('joints') and len(fb.joints.joints) >= 6):
                        continue
                    p = fb.cartesian.pos
                    o = fb.cartesian.orient
                    xyz = np.asarray([p.x,p.y,p.z], dtype=float)/1000.
                    quat = np.asarray([o.u0,o.u1,o.u2,o.u3], dtype=float)
                    joints = np.asarray(fb.joints.joints[:6], dtype=float)
                    qnorm = np.linalg.norm(quat)
                    if not (np.isfinite(xyz).all() and np.isfinite(quat).all() and np.isfinite(joints).all() and .99 < qnorm < 1.01):
                        continue
                    quat /= qnorm
                except Exception:
                    continue
                # START OF SESSION: freeze at actual TCP, never jump to a cuRobo 'Home'.
                if ref is None:
                    ref = xyz.copy()
                    vel[:] = 0
                    inhibit = True
                    anchored = False
                    print('[DIRECT EGM] Session initialized at actual TCP (mm):', np.round(xyz*1000,2).tolist())
                dt = .016 if prev_time is None else min(.05, max(.001,t-prev_time))
                prev_time = t
                pose, hand_ts = self.sys.shared_pose.read()
                if pose is not None and pose.get('position') is not None and hand_ts != last_hand_ts:
                    last_hand_ts = hand_ts
                    last_hand_tick = t
                fresh_hand = t-last_hand_tick <= HAND_STALE_S
                hp = np.asarray(pose['position'], dtype=float) if fresh_hand and pose is not None and pose.get('position') is not None else None
                if hp is not None and (hp.shape != (3,) or not np.isfinite(hp).all()):
                    hp = None
                pressed = bool(self.sys.teleop_active)
                if not pressed:
                    inhibit = False
                    anchored = False
                    last_hand = None
                    # Cancel the queued trajectory immediately. Do not keep sending
                    # the last target, because that makes the robot chase it.
                    ref = xyz.copy()
                    q_tcp0 = quat.copy()
                    vel[:] = 0
                    reason = 'HOLD ACTUAL (SPACE released)'
                elif inhibit:
                    ref = xyz.copy()
                    q_tcp0 = quat.copy()
                    vel[:] = 0
                    reason = 'INHIBITED: release SPACE to re-arm'
                elif hp is None:
                    inhibit = True
                    anchored = False
                    ref = xyz.copy()
                    q_tcp0 = quat.copy()
                    vel[:] = 0
                    reason = 'INHIBITED: missing/stale hand tracking'
                elif last_hand is not None and np.linalg.norm(hp-last_hand) > MAX_HAND_STEP_M:
                    inhibit = True
                    anchored = False
                    ref = xyz.copy()
                    q_tcp0 = quat.copy()
                    vel[:] = 0
                    reason = 'INHIBITED: hand tracking jump'
                else:
                    if not anchored:
                        # Only re-anchor if robot caught up with previous command.
                        if np.linalg.norm(xyz-ref) > .005:
                            reason = 'WAIT: robot catching previous target; keep SPACE held'
                        else:
                            p_hand0 = hp.copy()
                            p_tcp0 = xyz.copy()
                            q_tcp0 = quat.copy()
                            ref = xyz.copy()
                            vel[:] = 0
                            anchored = True
                            reason = 'ACTIVE: clutch anchored'
                    else:
                        delta = hp-p_hand0
                        r = R.from_quat([q_tcp0[1],q_tcp0[2],q_tcp0[3],q_tcp0[0]])
                        offset = r.apply(GAIN*CAM_TO_LOCAL@delta)
                        norm = np.linalg.norm(offset)
                        if norm > MAX_RELATIVE_M:
                            offset *= MAX_RELATIVE_M/norm
                        target = p_tcp0+offset
                        diff = target-ref
                        dist = np.linalg.norm(diff)
                        v_des = np.zeros(3) if dist < 1e-9 else diff/dist*min(MAX_V_MPS,math.sqrt(2*MAX_A_MPS2*dist))
                        dv = v_des-vel
                        dvnorm = np.linalg.norm(dv)
                        vel += dv * min(1.0,MAX_A_MPS2*dt/max(dvnorm,1e-12))
                        step = vel*dt
                        if np.linalg.norm(step) >= dist:
                            ref = target.copy()
                            vel[:] = 0
                        else:
                            ref += step
                        reason = 'ACTIVE: DIRECT EGM'
                if hp is not None:
                    last_hand = hp.copy()
                # Fail closed if the virtual controller has stopped its EGM motion.
                # State values are inspected but not considered safety-rated.
                mci = int(msg.mciState.state) if msg.HasField('mciState') else -1
                rapid = int(msg.rapidExecState.state) if msg.HasField('rapidExecState') else -1
                if mci == egm_pb2.EgmMCIState.MCI_ERROR:
                    anchored = False
                    inhibit = True
                    ref = xyz.copy()
                    q_tcp0 = quat.copy()
                    vel[:] = 0
                    reason = 'EGM MCI ERROR - release SPACE'
                seq += 1
                reply = egm_pb2.EgmSensor()
                reply.header.seqno = seq
                reply.header.tm = int(time.time()*1000) & 0xffffffff
                reply.header.mtype = egm_pb2.EgmHeader.MSGTYPE_CORRECTION
                cart = reply.planned.cartesian
                cart.pos.x,cart.pos.y,cart.pos.z = (ref*1000).tolist()
                cart.orient.u0,cart.orient.u1,cart.orient.u2,cart.orient.u3 = quat.tolist() if q_tcp0 is None else q_tcp0.tolist()
                sock.sendto(reply.SerializeToString(),peer)
                self.sys.shared_egm.write_status({
                    'linked': True, 'armed': anchored and not inhibit,
                    'lead_mm': float(np.linalg.norm(ref-xyz)*1000),
                    'tgt_gap_mm': 0., 'warnings': [reason],
                    'motors': int(msg.motorState.state) if msg.HasField('motorState') else -1,
                    'mci':mci, 'rapid':rapid,
                    'actual_xyz_mm': (xyz*1000).tolist(),
                    'ref_xyz_mm':(ref*1000).tolist(),
                })
                self.sys.system_ready = True
                self.sys.shared_pb_state.write({'tcp_pos': xyz.tolist(),'tcp_quat_wxyz':quat.tolist(), 'q':np.radians(joints).tolist()}, time.time())
        finally:
            sock.close()
            print('[DIRECT EGM] Closed')
