"""Virtual-controller-only Cartesian EGM test backend.
No cuRobo / PyBullet / RWS. Refuses non-loopback peers and bind interfaces.
Not a safety-rated real-robot controller.
"""
import math
import socket
import time
import numpy as np
from src import egm_pb2
from src.direct_egm_metrics import EgmMetricsLogger
from src.egm_timebase import EgmTimebase
from src.orientation_control import ToolRotation, wxyz_to_rotation, rotation_to_wxyz, MAX_REF_SPEED
from src.motion_profile import OnlineTranslation

BIND_IP = '127.0.0.1'
PORT = 6510
MAX_V_MPS = .26221              # VC response test: 150 mm/s ceiling (was 100)
MAX_A_MPS2 = .84556              # 600 mm/s^2, reference acceleration limit
MAX_LINEAR_JERK_MPS3 = 8.82731    # reference jerk ceiling
STOP_MAX_A_MPS2 = 3.00          # normal SPACE stop, VC only
STOP_MAX_JERK_MPS3 = 102.17       # normal SPACE stop, VC only
MAX_HAND_STEP_M = .060
HAND_STALE_S = .20
# Hand-camera -> EGM Cartesian frame, FIXED (RobotStudio VC only).
# RealSense camera: +X right, +Y down, +Z away from camera.
# EGM Cartesian:   camera +X -> Y, +Y -> -Z, +Z -> -X.
# Only column signs should be flipped if the on-screen direction is reversed.
# Do not premultiply by TCP orientation: translation must never rotate with TCP.
CAM_TO_EGM_FIXED = np.array([[ 0.,  0., -1.],
                             [ 1.,  0.,  0.],
                             [ 0., -1.,  0.]])
GAIN = 1
JOINT_LIMITS_DEG = [(-170.0,170.0),(-100.0,130.0),(-200.0,70.0),(-270.0,270.0),(-130.0,130.0),(-360.0,360.0)]
JOINT_MARGIN_DEG = 5.0
WRIST_SINGULARITY_MARGIN_DEG = 5.0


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
        p_hand0 = p_tcp0 = None
        ref = None
        vel = np.zeros(3)
        motion = OnlineTranslation(MAX_V_MPS, MAX_A_MPS2,
                                   MAX_LINEAR_JERK_MPS3,
                                   STOP_MAX_A_MPS2, STOP_MAX_JERK_MPS3)
        prev_acceleration = None
        prev_angular_acceleration = None
        prev_time = None
        timebase = EgmTimebase()
        rotation = ToolRotation()
        prev_rot_cmd = 0
        prev_sent_rot = None
        # Controller must be actively running EGM, not merely sending UDP.
        # Latch a fresh SPACE release after controller recovery or transport loss.
        needs_release = True
        controller_ready_last = False
        had_feedback = False
        last_controller_message = None
        seq = 0
        peer_last = None
        rx_last = time.perf_counter()
        metrics = EgmMetricsLogger(session_prefix=self.sys.log_prefix)
        self.metrics_path = metrics.path
        last_actual = last_ref = None
        last_sample_t = None
        diag_last_loop_end_s = None  # EGM_DIAG_DESIRED_V_TIMING_V1
        prev_armed = False
        last_pressed = False
        try:
            while self.sys.is_running:
                try:
                    dat, peer = sock.recvfrom(4096)
                except socket.timeout:
                    if time.perf_counter() - rx_last > .5:
                        self.sys.shared_egm.write_status({
                            'linked': False, 'was_linked': had_feedback,
                            'controller_ready': False, 'armed': False,
                            'controller_reason': 'NO EGM UDP FEEDBACK',
                            'warnings': ['EGM feedback missing - restart/check EGM routine']})
                        needs_release = True
                        controller_ready_last = False
                        anchored = False
                        inhibit = True
                        prev_time = None
                        timebase.reset()
                        rotation.enabled_last = False
                        rotation.require_release = False
                        rotation.ref = None
                        rotation.target = None
                        prev_rot_cmd = 0
                        prev_sent_rot = None
                        motion.position = None
                        motion.stop_profile = None
                        ref = None
                        vel[:] = 0
                        peer_last = None
                    continue
                if peer[0] != '127.0.0.1':
                    print('[DIRECT EGM] Rejected non-loopback peer', peer)
                    continue
                t = time.perf_counter()
                diag_track_called = False  # EGM_DIAG_DESIRED_V_TIMING_V1
                dt_rx_ms = None if last_sample_t is None else (t-last_sample_t)*1000.0
                rx_last = t
                if peer_last is not None and peer != peer_last:
                    anchored = False
                    inhibit = True
                    needs_release = True
                    controller_ready_last = False
                    ref = None
                    motion.position = None
                    motion.stop_profile = None
                    timebase.reset()
                    rotation.enabled_last = False
                    rotation.require_release = False
                    rotation.ref = None
                    rotation.target = None
                    prev_rot_cmd = 0
                    prev_sent_rot = None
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
                had_feedback = True
                # START OF SESSION: freeze at actual TCP, never jump to a cuRobo 'Home'.
                if ref is None:
                    ref = motion.reset(xyz).copy()
                    vel[:] = 0
                    inhibit = True
                    anchored = False
                    print('[DIRECT EGM] Session initialized at actual TCP (mm):', np.round(xyz*1000,2).tolist())
                header = msg.header if msg.HasField('header') else None
                host_dt = None if prev_time is None else t-prev_time
                tick = timebase.step(header, host_dt)
                dt = tick.dt_s
                prev_time = t
                fb_rot = wxyz_to_rotation(quat)
                if tick.fault:
                    # Cancel all commands; require SPACE release to re-arm.
                    inhibit, anchored = True, False
                    ref = motion.reset(xyz).copy()
                    vel = motion.velocity.copy()
                    rotation.cancel(fb_rot, 'CLOCK_FAULT')
                    rotation.enabled_last = False
                    needs_release = True
                # EGM feedback can continue while MCI/RAPID is stopped or motors are off.
                # Only accept operator motion when EGM is actually running.
                # RAPID_UNDEFINED (0) is tolerated ONLY while MCI_RUNNING and
                # MOTORS_ON: RW6 may report UNDEFINED even after RAPID has restarted.
                mci = int(msg.mciState.state) if msg.HasField('mciState') else -1
                rapid = int(msg.rapidExecState.state) if msg.HasField('rapidExecState') else -1
                motor = int(msg.motorState.state) if msg.HasField('motorState') else -1
                inactive = []
                if motor != egm_pb2.EgmMotorState.MOTORS_ON:
                    inactive.append('MOTORS OFF' if motor == egm_pb2.EgmMotorState.MOTORS_OFF else 'MOTOR STATE UNKNOWN')
                if mci != egm_pb2.EgmMCIState.MCI_RUNNING:
                    inactive.append({0:'MCI UNDEFINED',1:'MCI ERROR',2:'EGM STOPPED'}.get(mci, 'MCI UNKNOWN'))
                if rapid == egm_pb2.EgmRapidCtrlExecState.RAPID_STOPPED:
                    inactive.append('RAPID STOPPED')
                elif rapid not in (egm_pb2.EgmRapidCtrlExecState.RAPID_RUNNING,
                                    egm_pb2.EgmRapidCtrlExecState.RAPID_UNDEFINED):
                    inactive.append('RAPID STATE UNKNOWN')
                controller_ready = not inactive
                controller_reason = ', '.join(inactive) if inactive else 'EGM RUNNING'
                if controller_reason != last_controller_message:
                    print('[DIRECT EGM] Controller:', controller_reason)
                    last_controller_message = controller_reason
                if not controller_ready or (controller_ready and not controller_ready_last):
                    # Never keep a previous clutch anchor across a controller stop/restart.
                    needs_release = True
                    anchored = False
                    inhibit = True
                    ref = motion.reset(xyz).copy()
                    vel[:] = 0
                controller_ready_last = controller_ready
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
                if not controller_ready:
                    inhibit = True
                    anchored = False
                    ref = motion.reset(xyz).copy()
                    vel[:] = 0
                    reason = 'EGM NOT READY: ' + controller_reason
                elif not pressed:
                    # Ordinary operator stop: do not latch/snap to feedback.
                    # Continue a finite time-polynomial stop in ABB clock time.
                    if not tick.fault:
                        needs_release = False
                    inhibit = False
                    anchored = False
                    last_hand = None
                    ref = motion.stop(dt).copy()
                    vel = motion.velocity.copy()
                    reason = 'SOFT STOP XYZ' if motion.braking else 'HOLD STOP POSE XYZ'
                elif needs_release:
                    inhibit = True
                    anchored = False
                    ref = motion.reset(xyz).copy()
                    vel[:] = 0
                    reason = 'WAIT: RELEASE SPACE AFTER EGM RESTART'
                elif inhibit:
                    ref = motion.reset(xyz).copy()
                    vel[:] = 0
                    reason = 'INHIBITED: release SPACE to re-arm'
                elif hp is None:
                    inhibit = True
                    anchored = False
                    ref = motion.reset(xyz).copy()
                    vel[:] = 0
                    reason = 'INHIBITED: missing/stale hand tracking'
                elif last_hand is not None and np.linalg.norm(hp-last_hand) > MAX_HAND_STEP_M:
                    inhibit = True
                    anchored = False
                    ref = motion.reset(xyz).copy()
                    vel[:] = 0
                    reason = 'INHIBITED: hand tracking jump'
                else:
                    if not anchored:
                        if motion.braking:
                            ref = motion.stop(dt).copy()
                            vel = motion.velocity.copy()
                            reason = 'WAIT: XYZ SOFT STOP IN PROGRESS'
                        elif np.linalg.norm(xyz-ref) > .005:
                            # Hold terminal stop reference. Do not silently drag
                            # reference to the robot feedback every cycle.
                            ref = motion.stop(dt).copy()
                            vel = motion.velocity.copy()
                            reason = 'WAIT: robot catching previous stop pose'
                        else:
                            p_hand0 = hp.copy()
                            p_tcp0 = xyz.copy()
                            ref = motion.reset(xyz).copy()
                            vel[:] = 0
                            anchored = True
                            reason = 'ACTIVE: clutch anchored'
                    else:
                        delta = hp-p_hand0
                        # Fixed camera-to-EGM map: independent of TCP rotation.
                        offset = GAIN * (CAM_TO_EGM_FIXED @ delta)
                        target = p_tcp0+offset
                        raw_target = target.copy()
                        ref = motion.track(target, dt).copy()
                        diag_track_called = True  # EGM_DIAG_DESIRED_V_TIMING_V1
                        vel = motion.velocity.copy()
                        reason = 'ACTIVE: ONLINE TRAJECTORY'
                if tick.fault:
                    needs_release = True
                    inhibit, anchored = True, False
                    ref = motion.reset(xyz).copy()
                    vel[:] = 0
                    reason = 'INHIBITED: EGM controller clock discontinuity'
                if hp is not None:
                    last_hand = hp.copy()
                # Fail closed if the virtual controller has stopped its EGM motion.
                # State values are inspected but not considered safety-rated.
                if mci == egm_pb2.EgmMCIState.MCI_ERROR:
                    anchored = False
                    inhibit = True
                    ref = motion.reset(xyz).copy()
                    vel[:] = 0
                    reason = 'EGM MCI ERROR - release SPACE'
                # Normal rotation stops use a polynomial profile (Ch. 5).
                # Fault/guard handling may still cancel immediately: VC ONLY.
                selected_axis = str(getattr(self.sys, 'selected_tool_axis', None) or
                                    {4:'X',5:'Y',6:'Z'}.get(getattr(self.sys,'selected_joint',6),'Z')).upper()
                rot_cmd = int(np.sign(pose.get('rot_cmd', 0))) if pose is not None and fresh_hand else 0
                rot_enabled = bool(pressed and anchored and not inhibit and not needs_release
                                   and controller_ready and not tick.fault and hp is not None)
                near_limits = any(q<=lo+JOINT_MARGIN_DEG or q>=hi-JOINT_MARGIN_DEG for q,(lo,hi) in zip(joints, JOINT_LIMITS_DEG))
                near_singular = abs(joints[4])<WRIST_SINGULARITY_MARGIN_DEG
                pre_stop_lead = math.degrees((rotation.ref*fb_rot.inv()).magnitude()) if rotation.ref is not None else 0.0
                if event == 'RELEASE':
                    stop_type = 'SPACE_RELEASE_WHILE_ROTATING' if prev_rot_cmd else 'SPACE_RELEASE_AFTER_STOP'
                elif rot_enabled and prev_rot_cmd and not rot_cmd:
                    stop_type = 'GESTURE_STOP'
                else:
                    stop_type = ''
                out_rot, rot_status = rotation.update(fb_rot, selected_axis, rot_cmd, dt, rot_enabled,
                                                      joint_warning=(near_limits or near_singular))
                if rotation.stop_peak_speed is not None and rotation.stop_peak_speed > MAX_REF_SPEED*(1+1e-8):
                    rot_status += ' | STOP SPEED LIMIT EXCEEDED (VC)'
                prev_rot_cmd = rot_cmd if rot_enabled else 0
                if not controller_ready:
                    out_rot = rotation.cancel(fb_rot, 'CONTROLLER_NOT_READY')
                    rotation.enabled_last = False
                    rot_status = 'BLOCKED: ' + controller_reason
                elif tick.fault:
                    out_rot = rotation.cancel(fb_rot,'CLOCK_FAULT')
                    rotation.enabled_last = False
                    rot_status = 'CLOCK FAULT: RE-ARM REQUIRED'
                angular_ref_follow = math.degrees((out_rot*fb_rot.inv()).magnitude())
                angular_target_error = math.degrees((rotation.target*fb_rot.inv()).magnitude())
                q_out = rotation_to_wxyz(out_rot)
                # Reference motion on stop edge; normal soft stop should not jump.
                stop_ref_step_deg = (math.degrees((prev_sent_rot.inv()*out_rot).magnitude())
                                     if stop_type and prev_sent_rot is not None else None)
                prev_sent_rot = out_rot
                seq += 1
                reply = egm_pb2.EgmSensor()
                reply.header.seqno = seq
                reply.header.tm = int(time.time()*1000) & 0xffffffff
                reply.header.mtype = egm_pb2.EgmHeader.MSGTYPE_CORRECTION
                cart = reply.planned.cartesian
                cart.pos.x,cart.pos.y,cart.pos.z = (ref*1000).tolist()
                cart.orient.u0,cart.orient.u1,cart.orient.u2,cart.orient.u3 = q_out
                # VC startup handshake: continue the EGM UDP reply stream even
                # while the controller reports MCI_STOPPED. Otherwise Python can
                # wait for MCI_RUNNING while ABB waits for the sender to reply.
                # Critically, never send an operator motion command in this state:
                # hold the *current feedback* pose until controller-ready is true.
                # This is ordinary EGM protocol traffic, NOT a safety-rated stop.
                if not controller_ready or tick.fault:
                    cart.pos.x, cart.pos.y, cart.pos.z = (xyz*1000).tolist()
                    cart.orient.u0, cart.orient.u1, cart.orient.u2, cart.orient.u3 = quat.tolist()
                diag_send_start_s = time.perf_counter()  # EGM_DIAG_DESIRED_V_TIMING_V1
                sock.sendto(reply.SerializeToString(), peer)
                diag_send_end_s = time.perf_counter()
                sample_finish = time.perf_counter()
                dt_sample = dt if not tick.fault and dt>0 else None
                actual_speed = None if dt_sample is None or dt_sample <= 0 else float(np.linalg.norm(xyz-last_actual)/dt_sample*1000)
                # Only log meaningful continuous reference motion; include the
                # normal soft stop after SPACE release (unlike old logging).
                continuous_ref = bool(controller_ready and not tick.fault and last_ref is not None
                                      and (anchored or motion.braking))
                ref_speed = (float(np.linalg.norm(ref-last_ref)/dt_sample*1000)
                             if continuous_ref and dt_sample is not None and dt_sample > 0 else None)
                if raw_target is None:
                    raw_target = ref.copy()
                frame_recv = None if pose is None else pose.get('frame_received_mono')
                vision_publish = None if pose is None else pose.get('vision_publish_mono')
                target_error = float(np.linalg.norm(raw_target-xyz)*1000)

                planned = msg.planned if msg.HasField('planned') else None
                planned_pos = planned.cartesian.pos if planned is not None and planned.HasField('cartesian') and planned.cartesian.HasField('pos') else None
                feedback_clock = fb.time if fb.HasField('time') else None
                planned_clock = planned.time if planned is not None and planned.HasField('time') else None

                linear_jerk = (float(np.linalg.norm(motion.acceleration-prev_acceleration)/dt)
                               if prev_acceleration is not None and dt_sample else None)
                angular_jerk = (float(np.linalg.norm(rotation.alpha_world-prev_angular_acceleration)/dt)
                                if prev_angular_acceleration is not None and dt_sample else None)
                diag = {
                    'translation_status': motion.status,
                    'linear_ref_accel_mm_s2': float(np.linalg.norm(motion.acceleration)*1000),
                    'linear_ref_jerk_mm_s3': None if linear_jerk is None else linear_jerk*1000,
                    'angular_ref_accel_deg_s2': math.degrees(float(np.linalg.norm(rotation.alpha_world))),
                    'angular_ref_jerk_deg_s3': None if angular_jerk is None else math.degrees(angular_jerk),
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
                    'abb_dt_ms':dt*1000 if dt>0 and not tick.fault else None,
                    'abb_dt_source':tick.source,
                    'abb_seq_step':tick.seq_step,
                    'egm_clock_fault':int(tick.fault),
                    'stop_type':stop_type,
                    'stop_lead_deg':pre_stop_lead if stop_type else None,
                    'stop_ref_step_deg':stop_ref_step_deg,
                    'rot_cmd':rot_cmd if rot_enabled else 0,
                    'selected_tool_axis':selected_axis,
                    'rotation_status':rot_status,
                    'translation_status': motion.status,
                    'angular_ref_follow_error_deg':angular_ref_follow,
                    'angular_target_error_deg':angular_target_error,
                    'angular_ref_speed_deg_s':math.degrees(np.linalg.norm(rotation.omega_world)),
                    **{f'rot_target_q{c}':rotation_to_wxyz(rotation.target)[i] for i,c in enumerate('wxyz')},
                    **{f'ref_q{c}':q_out[i] for i,c in enumerate('wxyz')},
                    **{f'actual_q{c}':quat[i] for i,c in enumerate('wxyz')},
                }

                # EGM_DIAG_DESIRED_V_TIMING_V1: telemetry only, not part of EGM correction.
                diag_desired_v = getattr(motion, "debug_desired_v", None) if diag_track_called else None
                diag_motion_velocity = getattr(motion, "velocity", None) if diag_track_called else None
                diag_motion_accel = getattr(motion, "acceleration", getattr(motion, "accel", None)) if diag_track_called else None
                metrics.push({
                    # EGM_DIAG_DESIRED_V_TIMING_V1
                    'diag_track_called':int(diag_track_called),
                    'diag_desired_v_x_m_s':None if diag_desired_v is None else float(diag_desired_v[0]),
                    'diag_desired_v_y_m_s':None if diag_desired_v is None else float(diag_desired_v[1]),
                    'diag_desired_v_z_m_s':None if diag_desired_v is None else float(diag_desired_v[2]),
                    'diag_desired_speed_mm_s':None if diag_desired_v is None else float(np.linalg.norm(diag_desired_v)*1000),
                    'diag_target_gap_before_motion_mm':None if not diag_track_called else float(motion.debug_target_gap_m*1000),
                    'diag_motion_v_x_m_s':None if diag_motion_velocity is None else float(diag_motion_velocity[0]),
                    'diag_motion_v_y_m_s':None if diag_motion_velocity is None else float(diag_motion_velocity[1]),
                    'diag_motion_v_z_m_s':None if diag_motion_velocity is None else float(diag_motion_velocity[2]),
                    'diag_motion_a_x_m_s2':None if diag_motion_accel is None else float(diag_motion_accel[0]),
                    'diag_motion_a_y_m_s2':None if diag_motion_accel is None else float(diag_motion_accel[1]),
                    'diag_motion_a_z_m_s2':None if diag_motion_accel is None else float(diag_motion_accel[2]),
                    'diag_rx_mono_s':t,
                    'diag_send_start_mono_s':diag_send_start_s,
                    'diag_send_end_mono_s':diag_send_end_s,
                    'diag_prev_loop_end_mono_s':diag_last_loop_end_s,
                    't_mono_s': t,'event': event,'clutch_active': int(pressed),
                    'armed': int(controller_ready and not needs_release and anchored and not inhibit),
                    'inhibit':int(inhibit or needs_release or not controller_ready),'reason':reason,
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
                prev_armed = bool(controller_ready and not needs_release and anchored and not inhibit)
                prev_acceleration = motion.acceleration.copy() if controller_ready and not tick.fault else None
                prev_angular_acceleration = rotation.alpha_world.copy() if controller_ready and not tick.fault else None
                self.sys.shared_egm.write_status({
                    'linked': True, 'controller_ready': controller_ready,
                    'controller_reason': controller_reason,
                    'needs_release': needs_release,
                    'armed': controller_ready and not needs_release and anchored and not inhibit,
                    'lead_mm': float(np.linalg.norm(ref-xyz)*1000),
                    'rotation_status':rot_status,
                    'translation_status': motion.status,
                    'angular_lead_deg':angular_ref_follow,
                    'tgt_gap_mm': float(np.linalg.norm(raw_target-ref)*1000), 'warnings': [reason],
                    'motors': motor,
                    'mci':mci, 'rapid':rapid,
                    'actual_xyz_mm': (xyz*1000).tolist(),
                    'ref_xyz_mm':(ref*1000).tolist(),
                })
                self.sys.system_ready = True
                diag_last_loop_end_s = time.perf_counter()  # EGM_DIAG_DESIRED_V_TIMING_V1
        finally:
            metrics.close()
            sock.close()
            print('[DIRECT EGM] Closed')
