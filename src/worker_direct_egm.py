"""Virtual-controller-only Direct EGM Cartesian pose teleoperation.
XYZ translation, TCP-local X/Y/Z orientation gestures, independent RWS gripper.
Not a safety-rated real-robot controller. Refuses non-loopback EGM peers.
"""
import math
import socket
import time
import numpy as np
from scipy.spatial.transform import Rotation as R
from src import egm_pb2
from src.direct_egm_metrics import EgmMetricsLogger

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
# Restore angular limits from the working original EGM Pose backend.
ROT_RATE_RAD_S = math.radians(20.)
W_MAX_RAD_S = math.radians(45.)
A_ANG_RAD_S2 = 2.5
LEAD_SOFT_RAD = math.radians(12.)
LEAD_MAX_RAD = math.radians(30.)
MAX_TARGET_LEAD_RAD = math.radians(25.)
# Warning/guard based on actual joint feedback only. This is NOT an IK,
# singularity or collision predictor. ABB Virtual Controller remains responsible
# for accepting and executing an EGM Pose reference.
JOINT_LIMITS_DEG = [(-170.,170.),(-100.,130.),(-200.,70.),(-270.,270.),(-130.,130.),(-360.,360.)]
LIMIT_MARGIN_DEG = 5.
WRIST_SING_DEG = 5.
TOOL_LOCAL_AXES = {'X': np.array([1.,0.,0.]), 'Y': np.array([0.,1.,0.]), 'Z': np.array([0.,0.,1.])}


def advance_tool_target(target_rot, selected_axis, direction, dt):
    """Rotate around the CURRENT TCP-local axis, not the robot base axis.

    scipy Rotation composition: right-multiplication means body/tool frame.
    """
    if selected_axis not in TOOL_LOCAL_AXES:
        raise ValueError('Invalid TCP local rotation axis')
    return target_rot * R.from_rotvec(TOOL_LOCAL_AXES[selected_axis] * (direction * ROT_RATE_RAD_S * dt))



def _advance_angular(ref_rot, target_rot, fb_rot, omega, dt):
    """Original EGM angular velocity/acceleration limiter, feedback-aware."""
    rv = (target_rot * ref_rot.inv()).as_rotvec()
    angle = float(np.linalg.norm(rv))
    wanted = np.zeros(3)
    if angle > 1e-6:
        axis = rv / angle
        speed = min(W_MAX_RAD_S, math.sqrt(2.0*A_ANG_RAD_S2*angle))
        lead_vec = (ref_rot * fb_rot.inv()).as_rotvec()
        lead = float(np.linalg.norm(lead_vec))
        if lead > LEAD_SOFT_RAD and np.dot(axis, lead_vec) > 0:
            speed *= max(0., (LEAD_MAX_RAD-lead)/(LEAD_MAX_RAD-LEAD_SOFT_RAD))
        wanted = axis * speed
    dv = wanted - omega
    dv_norm = float(np.linalg.norm(dv))
    omega = wanted if dv_norm <= A_ANG_RAD_S2*dt else omega + dv*(A_ANG_RAD_S2*dt/dv_norm)
    step = omega*dt
    if np.linalg.norm(step) >= angle:
        return target_rot, np.zeros(3)
    return R.from_rotvec(step)*ref_rot, omega


class DirectEgmWorker:
    def __init__(self, system):
        self.sys = system
        self.status = 'Waiting for Virtual Controller feedback'
        print('[DIRECT EGM] TCP-local XYZ rotation enabled (no URDF / cuRobo)')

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
        rx_last = time.perf_counter()
        metrics = EgmMetricsLogger(session_prefix=self.sys.log_prefix)
        self.metrics_path = metrics.path
        last_actual = last_ref = None
        last_sample_t = None
        prev_armed = False
        last_pressed = False
        rot_target = None
        rot_ref = None
        angular_vel = np.zeros(3)
        sent_quat_xyzw = None
        previous_axis_selection = self.sys.selected_tool_axis
        rotation_block = False
        try:
            while self.sys.is_running:
                try:
                    dat, peer = sock.recvfrom(4096)
                except socket.timeout:
                    if time.perf_counter() - rx_last > .5:
                        self.sys.shared_egm.write_status({'linked': False, 'armed': False, 'warnings': ['EGM feedback missing']})
                        anchored = False
                        inhibit = True
                        prev_time = None
                        peer_last = None
                    continue
                if peer[0] != '127.0.0.1':
                    print('[DIRECT EGM] Rejected non-loopback peer', peer)
                    continue
                t = time.perf_counter()
                dt_rx_ms = None if last_sample_t is None else (t-last_sample_t)*1000.0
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
                fb_rot = R.from_quat([quat[1], quat[2], quat[3], quat[0]])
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
                event = ('PRESS' if pressed else 'RELEASE') if pressed != last_pressed else ''
                last_pressed = pressed
                raw_target = None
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
                        raw_target = target.copy()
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
                # EGM Pose: rotate around local TCP X/Y/Z using right-composed
                # quaternion increments. ABB controller handles Cartesian IK.
                selected_axis = str(self.sys.selected_tool_axis).upper()
                rot_cmd = int(pose.get('rot_cmd', 0)) if pose is not None and fresh_hand else 0
                rot_status = 'READY: TOOL ' + selected_axis
                if selected_axis != previous_axis_selection:
                    rotation_block = True
                    previous_axis_selection = selected_axis
                if rot_cmd == 0:
                    rotation_block = False
                active_motion = bool(anchored and not inhibit and reason == 'ACTIVE: DIRECT EGM')
                if not active_motion:
                    # SPACE release, tracking loss or EGM error cancel angular chase.
                    rot_target = fb_rot
                    rot_ref = fb_rot
                    angular_vel[:] = 0
                    if not pressed:
                        rotation_block = False
                else:
                    if rot_target is None or rot_ref is None:
                        rot_target = fb_rot
                        rot_ref = fb_rot
                        angular_vel[:] = 0
                    if rot_cmd and not rotation_block:
                        if selected_axis not in TOOL_LOCAL_AXES:
                            rot_status = 'BLOCKED: INVALID TOOL AXIS'
                        elif any(q <= lo + LIMIT_MARGIN_DEG or q >= hi - LIMIT_MARGIN_DEG
                                 for q, (lo, hi) in zip(joints, JOINT_LIMITS_DEG)):
                            rot_status = 'BLOCKED: JOINT NEAR LIMIT'
                        elif abs(joints[4]) < WRIST_SING_DEG:
                            rot_status = 'BLOCKED: WRIST NEAR SINGULARITY'
                        else:
                            candidate = advance_tool_target(rot_target, selected_axis, rot_cmd, dt)
                            if (candidate * fb_rot.inv()).magnitude() > MAX_TARGET_LEAD_RAD:
                                rot_status = 'BLOCKED: ANGULAR TARGET LEAD'
                            else:
                                rot_target = candidate
                                rot_status = f'TOOL {selected_axis} {"+" if rot_cmd > 0 else "-"}'
                    elif rotation_block:
                        rot_status = 'AXIS CHANGED: RELEASE GESTURE'
                    rot_ref, angular_vel = _advance_angular(rot_ref, rot_target, fb_rot, angular_vel, dt)
                q_out_xyzw = rot_ref.as_quat()
                if sent_quat_xyzw is not None and np.dot(q_out_xyzw, sent_quat_xyzw) < 0:
                    q_out_xyzw = -q_out_xyzw
                sent_quat_xyzw = q_out_xyzw.copy()
                q_out_wxyz = [q_out_xyzw[3], q_out_xyzw[0], q_out_xyzw[1], q_out_xyzw[2]]
                ang_follow_deg = math.degrees((rot_ref * fb_rot.inv()).magnitude())
                ang_target_deg = math.degrees((rot_target * fb_rot.inv()).magnitude())
                seq += 1
                reply = egm_pb2.EgmSensor()
                reply.header.seqno = seq
                reply.header.tm = int(time.time()*1000) & 0xffffffff
                reply.header.mtype = egm_pb2.EgmHeader.MSGTYPE_CORRECTION
                cart = reply.planned.cartesian
                cart.pos.x,cart.pos.y,cart.pos.z = (ref*1000).tolist()
                cart.orient.u0,cart.orient.u1,cart.orient.u2,cart.orient.u3 = q_out_wxyz
                sock.sendto(reply.SerializeToString(),peer)
                sample_finish = time.perf_counter()
                dt_sample = None if last_sample_t is None else (t-last_sample_t)
                actual_speed = None if dt_sample is None or dt_sample <= 0 else float(np.linalg.norm(xyz-last_actual)/dt_sample*1000)
                # SPACE release/re-anchor changes reference discontinuously; not physical motion.
                continuous_ref = bool(anchored and not inhibit and event == '' and last_pressed and prev_armed)
                ref_speed = (float(np.linalg.norm(ref-last_ref)/dt_sample*1000)
                             if continuous_ref and dt_sample is not None and dt_sample > 0 else None)
                if raw_target is None:
                    raw_target = ref.copy()
                frame_recv = None if pose is None else pose.get('frame_received_mono')
                vision_publish = None if pose is None else pose.get('vision_publish_mono')
                target_error = float(np.linalg.norm(raw_target-xyz)*1000)

                header = msg.header if msg.HasField('header') else None
                planned = msg.planned if msg.HasField('planned') else None
                planned_pos = planned.cartesian.pos if planned is not None and planned.HasField('cartesian') and planned.cartesian.HasField('pos') else None
                feedback_clock = fb.time if fb.HasField('time') else None
                planned_clock = planned.time if planned is not None and planned.HasField('time') else None

                diag = {
                    'vision_mp_timestamp_ms':None if pose is None else pose.get('mp_timestamp_ms'),
                    'vision_mp_submit_mono_s':None if pose is None else pose.get('mp_submit_mono'),
                    'vision_mp_callback_mono_s':None if pose is None else pose.get('mp_callback_mono'),
                    'vision_rs_color_frame_no':None if pose is None else pose.get('rs_color_frame_no'),
                    'vision_rs_depth_frame_no':None if pose is None else pose.get('rs_depth_frame_no'),
                    'abb_seqno':header.seqno if header is not None and header.HasField('seqno') else None,
                    'abb_header_tm_ms':header.tm if header is not None and header.HasField('tm') else None,
                    'abb_feedback_sec':feedback_clock.sec if feedback_clock is not None else None,
                    'abb_feedback_usec':feedback_clock.usec if feedback_clock is not None else None,
                    'abb_planned_sec':planned_clock.sec if planned_clock is not None else None,
                    'abb_planned_usec':planned_clock.usec if planned_clock is not None else None,
                    'abb_planned_x_mm':planned_pos.x if planned_pos is not None else None,
                    'abb_planned_y_mm':planned_pos.y if planned_pos is not None else None,
                    'abb_planned_z_mm':planned_pos.z if planned_pos is not None else None,
                    'abb_utilization_rate':msg.utilizationRate if msg.HasField('utilizationRate') else None,
                }

                metrics.push({
                    't_mono_s': t,'event': event,'clutch_active': int(pressed),
                    'armed': int(anchored and not inhibit),'inhibit':int(inhibit),'reason':reason,
                    'frame_received_mono_s':frame_recv,'vision_publish_mono_s':vision_publish,
                    'vision_frame_timestamp_ms':None if pose is None else pose.get('camera_frame_timestamp_ms'),
                    'perception_ms': None if frame_recv is None or vision_publish is None else (vision_publish-frame_recv)*1000,
                    'vision_age_ms':None if vision_publish is None else (t-vision_publish)*1000,
                    'egm_rx_interval_ms':dt_rx_ms,
                    'egm_packet_process_ms':(sample_finish-t)*1000,
                    'hand_x_m':None if hp is None else hp[0],
                    'hand_y_m':None if hp is None else hp[1],
                    'hand_z_m':None if hp is None else hp[2],
                    'raw_target_x_m':raw_target[0], 'raw_target_y_m':raw_target[1], 'raw_target_z_m':raw_target[2],
                    'ref_x_m':ref[0], 'ref_y_m':ref[1], 'ref_z_m':ref[2],
                    'actual_x_m':xyz[0], 'actual_y_m':xyz[1], 'actual_z_m':xyz[2],
                    'selected_tool_axis':selected_axis,'rot_cmd':rot_cmd,
                    'rotation_status':rot_status,
                    'actual_qw':quat[0],'actual_qx':quat[1],'actual_qy':quat[2],'actual_qz':quat[3],
                    'ref_qw':q_out_wxyz[0],'ref_qx':q_out_wxyz[1],'ref_qy':q_out_wxyz[2],'ref_qz':q_out_wxyz[3],
                    'angular_target_error_deg':ang_target_deg,
                    'angular_ref_follow_error_deg':ang_follow_deg,
                    'angular_ref_speed_deg_s':math.degrees(np.linalg.norm(angular_vel)),
                    'raw_target_error_mm':target_error,
                    'ref_follow_error_mm':float(np.linalg.norm(ref-xyz)*1000),
                    'target_ref_gap_mm':float(np.linalg.norm(raw_target-ref)*1000),
                    'command_speed_mm_s':float(np.linalg.norm(vel)*1000),
                    'actual_speed_mm_s':actual_speed,'ref_speed_mm_s':ref_speed,
                    **{f'q{i+1}_deg':float(joints[i]) for i in range(6)},
                    'mci_state':mci,'rapid_state':rapid,
                    'motor_state':int(msg.motorState.state) if msg.HasField('motorState') else -1,
                    **diag,
                    'seq':seq,'dropped_rows':metrics.dropped,
                })
                last_actual = xyz.copy()
                last_ref = ref.copy()
                last_sample_t = t
                prev_armed = bool(anchored and not inhibit)
                self.sys.shared_egm.write_status({
                    'linked': True, 'armed': anchored and not inhibit,
                    'lead_mm': float(np.linalg.norm(ref-xyz)*1000),
                    'tgt_gap_mm': 0., 'rotation_status':rot_status,
                    'rotation_follow_deg':ang_follow_deg,
                    'warnings': [reason] + ([rot_status] if rot_status.startswith('BLOCKED') else []),
                    'motors': int(msg.motorState.state) if msg.HasField('motorState') else -1,
                    'mci':mci, 'rapid':rapid,
                    'actual_xyz_mm': (xyz*1000).tolist(),
                    'ref_xyz_mm':(ref*1000).tolist(),
                })
                self.sys.system_ready = True
        finally:
            metrics.close()
            sock.close()
            print('[DIRECT EGM] Closed')
