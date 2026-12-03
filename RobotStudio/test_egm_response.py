
"""Virtual Controller EGM Pose response test. Does not import/modify main.py.

Loopback ONLY; not a safety-rated controller. Execute only in RobotStudio VC.
"""
import argparse
import csv
import math
import socket
import statistics
import time
from datetime import datetime
from pathlib import Path

import egm_pb2


def smoothstep(s):
    s = max(0.0, min(1.0, s))
    return 10.0*s**3 - 15.0*s**4 + 6.0*s**5


def profile(t, warmup, move, dwell, settle, distance_mm, cycles=1):
    """Continuous smooth up/hold/down/hold cycles; no target discontinuities."""
    t -= warmup
    if t < 0:
        return 0.0, 'initial_hold', -1
    period = 2*move + 2*dwell
    total_cycle = cycles * period
    if t >= total_cycle:
        return 0.0, 'final_hold', cycles
    cycle = int(t // period)
    phase_t = t - cycle*period
    if phase_t < move:
        return distance_mm*smoothstep(phase_t/move), 'up', cycle
    phase_t -= move
    if phase_t < dwell:
        return distance_mm, 'upper_hold', cycle
    phase_t -= dwell
    if phase_t < move:
        return distance_mm*(1-smoothstep(phase_t/move)), 'down', cycle
    return 0.0, 'lower_hold', cycle


def parse_robot(packet):
    robot = egm_pb2.EgmRobot()
    robot.ParseFromString(packet)
    if not robot.HasField('feedBack'):
        return None
    fb = robot.feedBack
    if not (fb.HasField('cartesian') and fb.cartesian.HasField('pos') and fb.cartesian.HasField('orient')):
        return None
    p = fb.cartesian.pos
    o = fb.cartesian.orient
    pos = [float(p.x), float(p.y), float(p.z)]  # ABB uses millimeters
    quat = [float(o.u0), float(o.u1), float(o.u2), float(o.u3)]
    if not all(map(math.isfinite, pos + quat)):
        return None
    norm = math.sqrt(sum(x*x for x in quat))
    if not (0.99 < norm < 1.01):
        return None
    quat = [x / norm for x in quat]
    motor = robot.motorState.state if robot.HasField('motorState') else None
    mci = robot.mciState.state if robot.HasField('mciState') else None
    rapid = robot.rapidExecState.state if robot.HasField('rapidExecState') else None
    joints = list(fb.joints.joints) if fb.HasField('joints') else []
    return pos, quat, motor, mci, rapid, joints


def send_pose(sock, peer, seq, pos, quat):
    msg = egm_pb2.EgmSensor()
    msg.header.seqno = seq
    msg.header.tm = int(time.time()*1000) & 0xFFFFFFFF
    msg.header.mtype = egm_pb2.EgmHeader.MSGTYPE_CORRECTION
    p = msg.planned.cartesian
    p.pos.x, p.pos.y, p.pos.z = pos
    p.orient.u0, p.orient.u1, p.orient.u2, p.orient.u3 = quat
    sock.sendto(msg.SerializeToString(), peer)


def crossing(t, y, threshold, rising=True):
    for j in range(1, len(t)):
        y0, y1 = y[j-1], y[j]
        valid = (y0 < threshold <= y1) if rising else (y0 > threshold >= y1)
        if valid and y1 != y0:
            return t[j-1] + (threshold-y0)*(t[j]-t[j-1])/(y1-y0)
    return None


def summarize(rows, cfg):
    if not rows:
        return {'error': 'No feedback rows'}
    col = cfg.axis
    init = rows[0][f'actual_{col}_mm']
    move_rows = [r for r in rows if r['phase'] in ('up','down')]
    errs = [r[f'ref_{col}_mm']-r[f'actual_{col}_mm'] for r in move_rows]
    result = {
        'profile': cfg.profile, 'cycles': cfg.cycles, 'distance_mm': cfg.distance_mm,
        'axis': cfg.axis, 'move_duration_s': cfg.move, 'dwell_duration_s': cfg.dwell,
        'samples': len(rows), 'duration_s': round(rows[-1]['elapsed_s'],3),
        'max_feedback_interval_ms': max((r['rx_interval_ms'] for r in rows), default=0),
        'source': 'EGM feedback & streamed reference, PC monotonic time. NOT camera-to-robot latency.',
        'lp_filter_hz_label': cfg.lp, 'max_speed_deviation_deg_s_label': cfg.max_devi,
        'proportional_position_gain_label': cfg.pp_gain, 'sample_rate_ms_label': cfg.sample_rate,
        'motion_only_rmse_mm': round(math.sqrt(statistics.mean(e*e for e in errs)),3) if errs else None,
        'motion_only_peak_abs_error_mm': round(max(map(abs,errs)),3) if errs else None,
    }
    direction = 1 if cfg.distance_mm > 0 else -1
    period = 2*cfg.move+2*cfg.dwell
    legs = []
    for n in range(cfg.cycles):
        base = cfg.warmup+n*period
        for phase,start,rising in [('up',base,True),('down',base+cfg.move+cfg.dwell,False)]:
            seg = [r for r in rows if start-.02<=r['elapsed_s']<=start+cfg.move+cfg.dwell]
            ts = [r['elapsed_s'] for r in seg]
            ref = [direction*(r[f'ref_{col}_mm']-init) for r in seg]
            act = [direction*(r[f'actual_{col}_mm']-init) for r in seg]
            ref_cross = crossing(ts,ref,abs(cfg.distance_mm)*.5,rising)
            act_cross = crossing(ts,act,abs(cfg.distance_mm)*.5,rising)
            seg_motion = [r for r in rows if r['cycle']==n and r['phase']==phase]
            errors = [r[f'ref_{col}_mm']-r[f'actual_{col}_mm'] for r in seg_motion]
            holdphase = 'upper_hold' if phase=='up' else 'lower_hold'
            hold = [r for r in rows if r['cycle']==n and r['phase']==holdphase]
            hold_target = abs(cfg.distance_mm) if phase=='up' else 0.0
            overshoot = max([max(0.0, direction*(r[f'actual_{col}_mm']-init)-hold_target) if phase=='up'
                             else max(0.0,-direction*(r[f'actual_{col}_mm']-init)) for r in hold],default=None)
            leg = {'cycle':n+1,'direction':phase,
                'lag_50pct_ms':round((act_cross-ref_cross)*1000,2) if (act_cross is not None and ref_cross is not None) else None,
                'motion_rmse_mm':round(math.sqrt(statistics.mean(e*e for e in errors)),3) if errors else None,
                'peak_motion_error_mm':round(max(map(abs,errors)),3) if errors else None,
                'overshoot_during_hold_mm':round(overshoot,3) if overshoot is not None else None}
            legs.append(leg)
    result['legs'] = legs
    lagvals = [x['lag_50pct_ms'] for x in legs if x['lag_50pct_ms'] is not None]
    if lagvals:
        result['mean_leg_lag_50pct_ms'] = round(statistics.mean(lagvals),2)
    upper = [r for r in rows if r['phase']=='upper_hold']
    final = [r for r in rows if r['phase']=='final_hold' and r['elapsed_s']>=rows[-1]['elapsed_s']-.5]
    for name,segment,target in [('upper_hold',upper,cfg.distance_mm),('final_hold',final,0)]:
        if segment:
            e = [r[f'actual_{col}_mm']-init-target for r in segment]
            result[f'{name}_mean_error_mm'] = round(statistics.mean(e),4)
            result[f'{name}_peak_abs_error_mm'] = round(max(map(abs,e)),4)
    return result


def plot_result(rows, cfg, png_path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    col = cfg.axis
    times = [r['elapsed_s'] for r in rows]
    base = rows[0][f'actual_{col}_mm']
    ref = [r[f'ref_{col}_mm']-base for r in rows]
    actual = [r[f'actual_{col}_mm']-base for r in rows]
    fig, (a1,a2) = plt.subplots(2,1,figsize=(11,6.6),sharex=True,layout='constrained')
    a1.plot(times,ref,label='Streamed EGM reference',linewidth=1.9)
    a1.plot(times,actual,label='ABB actual TCP feedback',linewidth=1.6)
    a1.set_ylabel(f'Delta {cfg.axis.upper()} (mm)')
    a1.set_title(f'EGM {cfg.profile}: LP={cfg.lp} Hz, MSD={cfg.max_devi} deg/s, PPgain={cfg.pp_gain}, SR={cfg.sample_rate} ms (labels)')
    a1.legend()
    a2.plot(times,[r-a for r,a in zip(ref,actual)],linewidth=1.3)
    a2.axhline(0,linestyle=':',linewidth=1)
    a2.set_ylabel('Reference - actual (mm)')
    a2.set_xlabel('Time since first valid EGM feedback (s)')
    for ax in (a1,a2):
        ax.grid(alpha=0.25)
        for mark in [cfg.warmup+n*(2*cfg.move+2*cfg.dwell)+delta
                     for n in range(cfg.cycles) for delta in (0,cfg.move,cfg.move+cfg.dwell,2*cfg.move+cfg.dwell)]:
            ax.axvline(mark,alpha=.3,linestyle='--')
    fig.savefig(png_path,dpi=160)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description='EGM loopback Virtual Controller Cartesian response test')
    ap.add_argument('--execute', action='store_true',help='Required to enable motion (otherwise no packets sent)')
    ap.add_argument('--axis',choices=['x','y','z'],default='z')
    ap.add_argument('--distance',type=float,default=20.0,dest='distance_mm',help='Signed distance in mm, max abs 30')
    ap.add_argument('--move',type=float,default=1.0,help='Smooth move duration (s); stress mode >= 0.5')
    ap.add_argument('--profile',choices=['baseline','stress'],default='stress',help='Stress repeats rapid reversals with limited displacement')
    ap.add_argument('--cycles',type=int,default=None,help='Complete up/down cycles (baseline=1, stress=3 by default)')
    ap.add_argument('--warmup',type=float,default=2.0,help='Initial feedback/hold seconds, >= 2')
    ap.add_argument('--dwell',type=float,default=2.0,help='Upper hold seconds; stress >= 0.25s, baseline >= 1s')
    ap.add_argument('--settle',type=float,default=2.0,help='Final hold seconds, >= 1')
    ap.add_argument('--port',type=int,default=6510)
    ap.add_argument('--output',default='EGM_test')
    ap.add_argument('--lp',type=str,default='10',help='Label for current RAPID LP bandwidth; does not set RAPID')
    ap.add_argument('--max-devi',type=str,default='40',help='Label for RAPID max speed deviation; does not set RAPID')
    ap.add_argument('--pp-gain',type=str,default='12',help='Label for current External Motion Interface Data Proportional Position Gain; does not change controller configuration')
    ap.add_argument('--sample-rate',type=int,choices=[4,8,12,16,20,24,28,32],default=16,help='RAPID EGM SampleRate label in ms; does not change RAPID')
    cfg = ap.parse_args()
    if cfg.cycles is None: cfg.cycles = 3 if cfg.profile=='stress' else 1
    if cfg.profile=='stress' and cfg.move==1.0: cfg.move=0.5
    if cfg.profile=='stress' and cfg.dwell==2.0: cfg.dwell=0.35
    if not cfg.execute:
        ap.print_help()
        print('\nDRY RUN: nothing sent. Add --execute ONLY for RobotStudio Virtual Controller.')
        return
    if not (0 < abs(cfg.distance_mm) <= 30 and cfg.move >= (0.5 if cfg.profile=='stress' else 1) and cfg.warmup >= 2 and cfg.dwell >= (0.25 if cfg.profile=='stress' else 1) and cfg.settle >= 1 and 1 <= cfg.cycles <= 5):
        ap.error('Allowed: 0 < abs(distance) <= 30mm, move >= 0.5s in stress (1s baseline), warmup >= 2s, dwell >= 0.25s stress (1s baseline), settle >= 1s, cycles <= 5')
    if not (1 <= cfg.port <= 65535):
        ap.error('Invalid UDP port')
    print('VIRTUAL CONTROLLER ONLY. Do NOT use on physical IRC5.')
    print('Close main.py / shadow mode; this test owns 127.0.0.1:%d'%cfg.port)
    print('Expected EGM \\Tool/\\WObj and coordinate frame: same as current Direct EGM routine.')
    print(f'Profile: axis={cfg.axis.upper()} delta={cfg.distance_mm:+g} mm; '
          f'up={cfg.move:g}s hold={cfg.dwell:g}s down={cfg.move:g}s cycles={cfg.cycles}.')
    print('Controller parameter labels (NOT changed by script): LP=',cfg.lp,'MaxSpeedDeviation=',cfg.max_devi,'PPgain=',cfg.pp_gain,'SampleRate=',cfg.sample_rate)
    print('Start EGMRunPose in RobotStudio Virtual Controller; the script will wait for feedback.')
    sock = socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
    sock.bind(('127.0.0.1',cfg.port))
    sock.settimeout(0.2)
    peer_locked = None
    start = None
    last_rx = None
    last_pos = None
    initial = None
    quat0 = None
    seq = 0
    rows = []
    total = cfg.warmup+cfg.cycles*(2*cfg.move+2*cfg.dwell)+cfg.settle
    idx = 'xyz'.index(cfg.axis)
    outdir = Path(cfg.output)
    outdir.mkdir(parents=True,exist_ok=True)
    stem = f'EGM_{datetime.now().strftime("%Y%m%d_%H%M%S")}_response_{cfg.profile}_{cfg.axis}_LP{cfg.lp}_MSD{cfg.max_devi}_PPG{cfg.pp_gain}_SR{cfg.sample_rate}'
    csvpath = outdir / (stem+'.csv')
    pngpath = outdir / (stem+'.png')
    txtpath = outdir / (stem+'_summary.txt')
    aborted_reason = None
    wait_started = time.monotonic()
    print('[TEST] Listening on 127.0.0.1:%d'%cfg.port)
    try:
        while True:
            try:
                raw,peer = sock.recvfrom(4096)
            except socket.timeout:
                if start is None:
                    if time.monotonic()-wait_started > 30:
                        aborted_reason = 'No EGM feedback in 30 s'
                        break
                    continue
                aborted_reason = 'No EGM feedback > 200 ms; command stream interrupted'
                break
            t = time.monotonic()
            if peer[0]!='127.0.0.1':
                continue
            if peer_locked is not None and peer!=peer_locked:
                aborted_reason = 'EGM peer changed'
                break
            try:
                parsed = parse_robot(raw)
            except Exception:
                continue
            if parsed is None:
                continue
            pos, quat, motor, mci, rapid, joints = parsed
            if motor == egm_pb2.EgmMotorState.MOTORS_OFF or mci == egm_pb2.EgmMCIState.MCI_ERROR:
                aborted_reason = 'Motors off or EGM error'
                break
            if peer_locked is None:
                peer_locked = peer
                initial = list(pos)
                quat0 = list(quat)
                start = t
                print('[TEST] Connected, initial TCP (mm):', [round(v,2) for v in pos], 'peer:',peer)
            elapsed = t-start
            if last_rx is not None and t-last_rx > 0.2:
                aborted_reason = 'Feedback gap > 200 ms'
                break
            last_rx = t
            last_pos = list(pos)
            offset,phase,cycle = profile(elapsed,cfg.warmup,cfg.move,cfg.dwell,cfg.settle,cfg.distance_mm,cfg.cycles)
            target = list(initial)
            target[idx] += offset
            # Hold fixed initial quaternion, not the varying feedback quaternion.
            seq += 1
            send_pose(sock,peer,seq,target,quat0)
            record = {'pp_gain_label':cfg.pp_gain,'sample_rate_ms_label':cfg.sample_rate,'elapsed_s':round(elapsed,6),'phase':phase,'cycle':cycle,
                      'rx_interval_ms':round(1000*(t-rows[-1]['t_mono']),3) if rows else 0.0,
                      't_mono':t,'egm_seq':seq,'mci_state':mci,'motor_state':motor,'rapid_state':rapid,
                      'max_joint_abs_deg':max(map(abs,joints[:6])) if len(joints)>=6 else None}
            for i,ax in enumerate('xyz'):
                record[f'ref_{ax}_mm'] = target[i]
                record[f'actual_{ax}_mm'] = pos[i]
            rows.append(record)
            if len(rows)%125 == 0:
                print(f'[TEST] {elapsed:5.2f}s {phase:12s} ref Δ{cfg.axis.upper()}={offset:+6.2f} mm  actual Δ{cfg.axis.upper()}={pos[idx]-initial[idx]:+6.2f} mm')
            if elapsed >= total:
                break
    except KeyboardInterrupt:
        aborted_reason = 'Interrupted by user'
    finally:
        # If still receiving, send one last hold-at-current-feedback reference.
        # This is not an emergency stop. The VC remains subject to RAPID EGM state.
        if peer_locked is not None and last_pos is not None:
            try: send_pose(sock,peer_locked,seq+1,last_pos,quat0)
            except OSError: pass
        sock.close()
    if not rows:
        print('[TEST]',aborted_reason or 'No data')
        return
    keys = [k for k in rows[0] if k!='t_mono']
    with open(csvpath,'w',newline='',encoding='utf-8') as file:
        writer = csv.DictWriter(file,fieldnames=keys)
        writer.writeheader()
        writer.writerows([{k:r[k] for k in keys} for r in rows])
    summary = summarize(rows,cfg)
    if aborted_reason:
        summary['aborted'] = aborted_reason
    with open(txtpath,'w',encoding='utf-8') as f:
        for k,v in summary.items(): f.write(f'{k}: {v}\n')
    try:
        plot_result(rows,cfg,pngpath)
    except ImportError:
        print('[TEST] matplotlib unavailable; CSV and summary still saved')
    print('[TEST]', 'ABORTED: '+aborted_reason if aborted_reason else 'DONE')
    print('[TEST] CSV:',csvpath)
    print('[TEST] Summary:',txtpath)
    if pngpath.exists(): print('[TEST] Plot:',pngpath)


if __name__=='__main__':
    main()
