"""Deterministic X reference vs ABB planned/actual -- RobotStudio VC ONLY.

Run from the repository ROOT, with the original DirectEgmWorker stopped:
  python tools/egm_vc_constant_reference_probe.py --live-vc --speed-mm-s 80 --distance-mm 80 --pairs 3

Explicit START in console is required. No camera, ROS or DirectEgmWorker involved.
This is not a protective/safety-rated stop and must NEVER control a physical robot.
"""
import argparse
import csv
import math
import socket
import sys
import threading
import time
from pathlib import Path

# Allow `python tools/foo.py` from the project root.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from src import egm_pb2
from src.egm_timebase import EgmTimebase

HOST, PORT = '127.0.0.1', 6510
JOINT_LIMITS_DEG = [(-170., 170.), (-100., 130.), (-200., 70.),
                    (-270., 270.), (-130., 130.), (-360., 360.)]
JOINT_MARGIN_DEG = 5.
WRIST_SINGULARITY_MARGIN_DEG = 5.
FIELDS = [
    'session_mode','t_rx_mono_s','t_tx_mono_s','rx_interval_ms','tx_interval_ms',
    'python_processing_ms','abb_seqno','abb_header_tm_ms','abb_dt_ms','abb_seq_step',
    'mci_state','motor_state','rapid_state','controller_ready','stage','phase',
    'phase_time_abb_s','elapsed_abb_s','command_v_x_mm_s',
    'ref_x_mm','ref_y_mm','ref_z_mm',
    'abb_planned_x_mm','abb_planned_y_mm','abb_planned_z_mm',
    'actual_x_mm','actual_y_mm','actual_z_mm','ref_actual_error_mm',
    'abb_feedback_time_s','abb_planned_time_s',
    'q1_deg','q2_deg','q3_deg','q4_deg','q5_deg','q6_deg',
    'abb_timebase_fault','fault_reason','send_seqno'
]


def smootherstep(u):
    u = max(0., min(1., u))
    return 6*u**5 - 15*u**4 + 10*u**3


def smootherstep_integral(u):
    u = max(0., min(1., u))
    return u**6 - 3*u**5 + 2.5*u**4


class ReferencePath:
    """Bounded closed path: forward X, hold, backward X, hold, repeat.

    Smoothstep V(t) ramps with a constant-speed plateau. Integral generates
    continuous position. Accel and jerk approach 0 at velocity ramp endpoints.
    """
    def __init__(self, v_mm_s, distance_mm, pairs, hold_s=0.70):
        self.v = v_mm_s / 1000.
        self.d = distance_mm / 1000.
        self.pairs = int(pairs)
        self.hold = hold_s
        # Max acceleration of smootherstep velocity is 1.875 * v / ramp_s.
        self.ramp = max(0.25, 1.875 * self.v / 0.60)
        self.plateau = self.d / self.v - self.ramp
        if self.plateau < 0.35:
            raise ValueError('Distance too short: need a >=350 ms constant-speed plateau')
        self.move_time = 2 * self.ramp + self.plateau
        self.cycle_time = 2 * (self.move_time + self.hold)
        self.total_time = self.cycle_time * self.pairs

    def move(self, tau):
        """Scalar displacement in [0,d] and positive scalar velocity (m/s)."""
        if tau <= 0:
            return 0., 0., 'RAMP_UP'
        if tau < self.ramp:
            u = tau / self.ramp
            return self.v * self.ramp * smootherstep_integral(u), self.v * smootherstep(u), 'RAMP_UP'
        if tau < self.ramp + self.plateau:
            return self.v * self.ramp / 2 + self.v * (tau-self.ramp), self.v, 'PLATEAU'
        if tau < self.move_time:
            u = (tau-self.ramp-self.plateau) / self.ramp
            x = self.v * (self.ramp / 2 + self.plateau + self.ramp * (u-smootherstep_integral(u)))
            return x, self.v * (1 - smootherstep(u)), 'RAMP_DOWN'
        return self.d, 0., 'COMPLETE'

    def at(self, elapsed):
        if elapsed >= self.total_time:
            return 0., 0., 'COMPLETE', 'FINISHED', 0.
        cycle = min(self.pairs-1, int(elapsed // self.cycle_time))
        t = elapsed - cycle*self.cycle_time
        if t < self.move_time:
            dx, v, sub = self.move(t)
            return dx, v, 'FORWARD_'+sub, sub, t
        t -= self.move_time
        if t < self.hold:
            return self.d, 0., 'TOP_HOLD', 'HOLD', t
        t -= self.hold
        if t < self.move_time:
            dx, v, sub = self.move(t)
            return self.d-dx, -v, 'RETURN_'+sub, sub, t
        return 0., 0., 'BOTTOM_HOLD', 'HOLD', t-self.move_time


def stamp_sec(clock):
    if clock is None:
        return None
    return float(clock.sec) + float(clock.usec)*1e-6


def write_log(rows, path):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=FIELDS, extrasaction='ignore')
        w.writeheader()
        w.writerows(rows)
    print(f'\n[LOG SAVED] {path} ({len(rows)} rows)')


def keyboard_thread(start_event, abort_event):
    print('\n[CONTROL] Type START + Enter to begin ONLY after EGM RUNNING.')
    print('[CONTROL] Type STOP + Enter to freeze test reference. Ctrl+C to exit and save CSV.\n')
    while not abort_event.is_set():
        try:
            command = input().strip().upper()
        except (EOFError, OSError):
            return
        if command == 'START':
            start_event.set()
            print('[CONTROL] START requested -- waits for stable EGM state before moving.')
        elif command in ('STOP','ABORT'):
            abort_event.set()
            print('[CONTROL] STOP requested -- holding last reference; NOT safety rated.')
        elif command:
            print('[CONTROL] Unknown command. Use START or STOP.')


def run_live(args, path):
    profile = ReferencePath(args.speed_mm_s, args.distance_mm, args.pairs)
    print('=== ROBOTSTUDIO VIRTUAL CONTROLLER ONLY ===')
    print('Stop your normal Direct EGM Python program first (port 6510 must be free).')
    print('Confirm the RAPID module is DirectPoseVirtual, tool/targets are correct,')
    print('the robot is clear for X motion, and no physical controller is connected.')
    print(f'[CHECK] Verify X +{args.distance_mm:.1f} mm is reachable and collision-free in VC before START.')
    print(f'Command: X +{args.distance_mm:.1f} mm and return, {args.pairs} pair(s),')
    print(f'          plateau {args.speed_mm_s:.1f} mm/s for {profile.plateau:.3f} s ABB each leg.')
    print('Other Cartesian axes and orientation will remain at the starting feedback pose.')
    if args.distance_mm > 120:
        print('[WARNING] Extended travel >120 mm: existing joint/envelope software guards cannot predict collisions or IK failures.')
    confirmation = input('Type exactly VC ONLY to open the EGM listener: ').strip()
    if confirmation != 'VC ONLY':
        raise SystemExit('Not armed. No UDP connection opened.')

    start = threading.Event()
    abort = threading.Event()
    threading.Thread(target=keyboard_thread, args=(start, abort), daemon=True).start()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if hasattr(socket, 'SIO_UDP_CONNRESET'):
            s.ioctl(socket.SIO_UDP_CONNRESET, False)
        s.bind((HOST, PORT))
        s.settimeout(0.2)
    except OSError as exc:
        raise SystemExit(f'Cannot bind {HOST}:{PORT}: {exc}. Stop the regular Direct EGM worker.')
    print(f'[EGM] Listening {HOST}:{PORT}; start RAPID DirectPoseVirtual() in RobotStudio.')

    tb = EgmTimebase()
    rows = []
    peer0 = None
    initial = None
    initial_q = None
    started_abb_ms = None
    ready_packets = 0
    previous_rx = previous_tx = None
    seq_send = 0
    old_phase = None
    status = 'WAITING_FOR_EGM'
    last_ref_x = None
    start_time = time.perf_counter()
    done_printed = False
    abort_reason = ''
    # For this test, max commanded reference displacement is exactly `distance_mm`.
    # Actual excursion guard leaves 25 mm margin for tracking error; VC only.
    max_actual_excursion_mm = args.distance_mm + 25.

    try:
        while True:
            try:
                packet, peer = s.recvfrom(4096)
            except socket.timeout:
                if previous_rx is not None and time.perf_counter()-previous_rx > .5:
                    if status in ('MOVING', 'FINISHED'):
                        abort_reason = abort_reason or 'FEEDBACK_TIMEOUT'
                        status = 'ABORTED'
                    ready_packets = 0
                continue
            if peer[0] != HOST:
                continue
            if peer0 is None:
                peer0 = peer
            elif peer != peer0:
                abort_reason = abort_reason or 'EGM_PEER_CHANGED'
                status = 'ABORTED'
            t_rx = time.perf_counter()
            gap_rx = (t_rx-previous_rx)*1000 if previous_rx is not None else None
            previous_rx = t_rx
            try:
                msg = egm_pb2.EgmRobot()
                msg.ParseFromString(packet)
                fb = msg.feedBack
                if not (fb.HasField('cartesian') and fb.cartesian.HasField('pos')
                        and fb.cartesian.HasField('orient') and fb.HasField('joints')
                        and len(fb.joints.joints)>=6):
                    continue
                xyz = [fb.cartesian.pos.x, fb.cartesian.pos.y, fb.cartesian.pos.z]
                orientation = [fb.cartesian.orient.u0, fb.cartesian.orient.u1,
                               fb.cartesian.orient.u2, fb.cartesian.orient.u3]
                joints = list(fb.joints.joints[:6])
                if not all(math.isfinite(z) for z in xyz+orientation+joints):
                    continue
                if not 0.99 < math.sqrt(sum(z*z for z in orientation)) < 1.01:
                    continue
            except Exception:
                continue

            tick = tb.step(msg.header if msg.HasField('header') else None,
                           gap_rx/1000. if gap_rx is not None else None)
            mci = int(msg.mciState.state) if msg.HasField('mciState') else -1
            rapid = int(msg.rapidExecState.state) if msg.HasField('rapidExecState') else -1
            motor = int(msg.motorState.state) if msg.HasField('motorState') else -1
            ready = (mci == egm_pb2.EgmMCIState.MCI_RUNNING and
                     motor == egm_pb2.EgmMotorState.MOTORS_ON and
                     rapid in (egm_pb2.EgmRapidCtrlExecState.RAPID_RUNNING,
                               egm_pb2.EgmRapidCtrlExecState.RAPID_UNDEFINED))
            if ready and not tick.fault and not abort_reason:
                ready_packets += 1
            else:
                ready_packets = 0
            if abort_reason and status not in ('ABORTED','FINISHED'):
                status = 'ABORTED'
            if status == 'MOVING' and (not ready or tick.fault):
                abort_reason = abort_reason or ('EGM_CLOCK_FAULT' if tick.fault else 'CONTROLLER_NOT_RUNNING')
                status = 'ABORTED'
            if status == 'MOVING' and any(j<=lo+JOINT_MARGIN_DEG or j>=hi-JOINT_MARGIN_DEG
                                          for j,(lo,hi) in zip(joints, JOINT_LIMITS_DEG)):
                abort_reason = abort_reason or 'JOINT_LIMIT_MARGIN'
                status = 'ABORTED'
            if status == 'MOVING' and abs(joints[4]) < WRIST_SINGULARITY_MARGIN_DEG:
                abort_reason = abort_reason or 'NEAR_WRIST_SINGULARITY'
                status = 'ABORTED'
            if status == 'MOVING' and initial is not None:
                if any(abs(xyz[k]-initial[k]) > (max_actual_excursion_mm if k==0 else 25.) for k in range(3)):
                    abort_reason = abort_reason or 'ACTUAL_OUTSIDE_TEST_ENVELOPE'
                    status = 'ABORTED'
            if abort.is_set() and status == 'MOVING':
                abort_reason = abort_reason or 'OPERATOR_STOP'
                status = 'ABORTED'
            if status == 'WAITING_FOR_EGM' and ready_packets >= 125:
                status = 'READY'
                initial = list(xyz)
                initial_q = list(orientation)
                last_ref_x = xyz[0]
                print('[EGM] READY, at TCP (mm):', [round(v,2) for v in initial])
            if status == 'READY' and not ready:
                status = 'WAITING_FOR_EGM'
                initial = initial_q = None
                last_ref_x = None
            if status == 'READY' and start.is_set() and ready_packets >= 125 and not abort.is_set() and not abort_reason:
                # Re-anchor to newest feedback once; then never re-anchor during movement.
                if any(j<=lo+JOINT_MARGIN_DEG or j>=hi-JOINT_MARGIN_DEG
                       for j,(lo,hi) in zip(joints, JOINT_LIMITS_DEG)) or abs(joints[4])<WRIST_SINGULARITY_MARGIN_DEG:
                    start.clear()
                    print('[EGM] Cannot start: joint margin / wrist singularity guard.')
                else:
                    initial = list(xyz)
                    initial_q = list(orientation)
                    last_ref_x = xyz[0]
                    started_abb_ms = tick.controller_ms
                    status = 'MOVING'
                    print('[EGM] TEST STARTED, controller timestamp:', started_abb_ms)
            ref = list(xyz) if not ready or initial is None else [last_ref_x, initial[1], initial[2]]
            command_speed = 0.
            phase = status
            phase_t = None
            t_elapsed = None
            if status == 'MOVING' and started_abb_ms is not None:
                t_elapsed = ((tick.controller_ms-started_abb_ms) % (1<<32))/1000.
                dx, command_speed, phase, _, phase_t = profile.at(t_elapsed)
                ref = [initial[0]+dx*1000., initial[1], initial[2]]
                last_ref_x = ref[0]
                if t_elapsed >= profile.total_time:
                    status = 'FINISHED'
            elif status == 'FINISHED':
                ref = [initial[0], initial[1], initial[2]]
                phase = 'FINISHED_HOLD'
            elif status == 'ABORTED':
                # Freeze last sent reference instead of snapping back to the robot feedback.
                # This is not a safety-rated stop; stop RAPID if needed.
                if initial is not None and last_ref_x is not None and ready:
                    ref = [last_ref_x, initial[1], initial[2]]
                phase = 'ABORTED_HOLD'
                if not abort_reason:
                    abort_reason = 'ABORTED'
            if phase != old_phase:
                print(f'[EGM] {phase} (t_ABB={t_elapsed if t_elapsed is not None else 0:.3f} s)')
                old_phase = phase
            if status == 'FINISHED' and not done_printed:
                done_printed = True
                print('[EGM] COMPLETE. Reference holding at start pose.')
                print('[EGM] Stop RAPID safely in RobotStudio, then press Ctrl+C to save CSV.')
            if status == 'ABORTED' and not done_printed:
                done_printed = True
                print('[EGM] ABORT:', abort_reason, '. No new test motion allowed. Stop RAPID if necessary.')
                print('[EGM] Ctrl+C to save CSV.')
            if not ready or tick.fault:
                # Startup/stop: heartbeat feedback hold, never replay test motion.
                ref = list(xyz)
                command_speed = 0.
            seq_send += 1
            outgoing = egm_pb2.EgmSensor()
            outgoing.header.seqno = seq_send
            outgoing.header.tm = int(time.time()*1000) & 0xFFFFFFFF
            outgoing.header.mtype = egm_pb2.EgmHeader.MSGTYPE_CORRECTION
            p = outgoing.planned.cartesian.pos
            p.x, p.y, p.z = ref
            q = outgoing.planned.cartesian.orient
            q.u0, q.u1, q.u2, q.u3 = (initial_q if ready and initial_q is not None else orientation)
            s.sendto(outgoing.SerializeToString(), peer)
            t_tx = time.perf_counter()
            gap_tx = (t_tx-previous_tx)*1000 if previous_tx is not None else None
            previous_tx = t_tx
            abb_planned = msg.planned if msg.HasField('planned') else None
            planned_p = (abb_planned.cartesian.pos if abb_planned is not None
                         and abb_planned.HasField('cartesian') and abb_planned.cartesian.HasField('pos') else None)
            planned_clock = (abb_planned.time if abb_planned is not None and abb_planned.HasField('time') else None)
            fb_clock = fb.time if fb.HasField('time') else None
            error = math.sqrt(sum((ref[k]-xyz[k])**2 for k in range(3)))
            rows.append({
                'session_mode':'VC_CONSTANT_X', 't_rx_mono_s':t_rx,'t_tx_mono_s':t_tx,
                'rx_interval_ms':gap_rx,'tx_interval_ms':gap_tx,'python_processing_ms':(t_tx-t_rx)*1000,
                'abb_seqno':tick.seqno,'abb_header_tm_ms':tick.controller_ms,
                'abb_dt_ms':tick.dt_s*1000 if not tick.fault else None,'abb_seq_step':tick.seq_step,
                'mci_state':mci,'motor_state':motor,'rapid_state':rapid,'controller_ready':int(ready),
                'stage':status,'phase':phase,'phase_time_abb_s':phase_t,'elapsed_abb_s':t_elapsed,
                'command_v_x_mm_s':command_speed*1000,
                'ref_x_mm':ref[0],'ref_y_mm':ref[1],'ref_z_mm':ref[2],
                'abb_planned_x_mm':planned_p.x if planned_p is not None else None,
                'abb_planned_y_mm':planned_p.y if planned_p is not None else None,
                'abb_planned_z_mm':planned_p.z if planned_p is not None else None,
                'actual_x_mm':xyz[0],'actual_y_mm':xyz[1],'actual_z_mm':xyz[2],
                'ref_actual_error_mm':error,
                'abb_feedback_time_s':stamp_sec(fb_clock),'abb_planned_time_s':stamp_sec(planned_clock),
                **{f'q{i+1}_deg':joints[i] for i in range(6)},
                'abb_timebase_fault':int(tick.fault),'fault_reason':abort_reason,'send_seqno':seq_send
            })
    except KeyboardInterrupt:
        print('[CONTROL] Stopped by Ctrl+C; writing log.')
    finally:
        s.close()
        write_log(rows, path)
        import json
        import hashlib
        metadata = {
            'type': 'RobotStudio VC-only deterministic X EGM probe',
            'speed_mm_s': args.speed_mm_s,
            'distance_mm': args.distance_mm,
            'pairs': args.pairs,
            'ramp_abb_s': profile.ramp,
            'plateau_abb_s': profile.plateau,
            'max_acceleration_mm_s2': 600.,
            'intended_rapid': 'EGM_Teleop.DirectPoseVirtual',
            'intended_RAPID_LpFilter': 10,
            'intended_RAPID_SampleRate': 4,
            'intended_RAPID_MaxSpeedDeviation': 40,
            'RAPID_setting_verification': 'operator responsibility, NOT independently read from controller',
            'start_controller_tm_ms': started_abb_ms,
            'ended_stage': status,
            'abort_reason': abort_reason,
            'source_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
            'csv': str(path),
        }
        metapath = path.with_name(path.stem+'_config.json')
        metapath.write_text(json.dumps(metadata, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
        print('[CONFIG SAVED]', metapath)
        print('[TIP] Analyze with: python tools/analyze_egm_constant_probe.py', path)


def run_simulation(args, path):
    path.parent.mkdir(parents=True, exist_ok=True)
    profile = ReferencePath(args.speed_mm_s, args.distance_mm, args.pairs)
    rows = []
    for n in range(int(profile.total_time/0.004)+1):
        t = n*0.004
        dx, v, phase, _, phase_t = profile.at(t)
        rows.append({'t_abb_s':t,'ref_x_mm':dx*1000,'command_v_x_mm_s':v*1000,
                     'phase':phase,'phase_time_abb_s':phase_t})
    with path.open('w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=['t_abb_s','ref_x_mm','command_v_x_mm_s','phase','phase_time_abb_s'])
        w.writeheader(); w.writerows(rows)
    print(f'[SIMULATION OK] {len(rows)} rows, plateau {profile.plateau:.3f}s, output: {path}')


def main():
    a = argparse.ArgumentParser(description='RobotStudio VC-only EGM constant-X diagnostic; NOT safety rated.')
    m = a.add_mutually_exclusive_group(required=True)
    m.add_argument('--live-vc', action='store_true', help='Enable localhost UDP and require VC ONLY confirmation')
    m.add_argument('--simulate', action='store_true', help='No UDP; generate reference CSV offline')
    a.add_argument('--speed-mm-s', type=float, default=80., help='40..100, default 80')
    a.add_argument('--distance-mm', type=float, default=80., help='40..300, default 80; check VC workspace before using >120 mm')
    a.add_argument('--pairs', type=int, default=3, help='1..5, default 3')
    a.add_argument('--out', default='', help='Output CSV path (default: logs/VC_CONST_X_*.csv)')
    args = a.parse_args()
    if not (40 <= args.speed_mm_s <= 100 and 40 <= args.distance_mm <= 300 and 1 <= args.pairs <= 5):
        a.error('Allowed ranges: speed 40..100 mm/s, distance 40..300 mm, pairs 1..5.')
    try:
        p = ReferencePath(args.speed_mm_s,args.distance_mm,args.pairs)
    except ValueError as e:
        a.error(str(e))
    default_name = 'VC_CONST_X_'+time.strftime('%Y%m%d_%H%M%S')+'.csv'
    out = Path(args.out or str(Path('logs')/default_name))
    if args.simulate:
        run_simulation(args,out)
    else:
        run_live(args,out)


if __name__ == '__main__':
    main()
