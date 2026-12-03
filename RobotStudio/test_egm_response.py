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


def profile(t, warmup, move, dwell, settle, distance_mm):
    """Smooth up -> hold -> smooth down -> hold, returning (offset, phase)."""
    t -= warmup
    if t < 0:
        return 0.0, 'initial_hold'
    if t < move:
        return distance_mm * smoothstep(t / move), 'up'
    t -= move
    if t < dwell:
        return distance_mm, 'upper_hold'
    t -= dwell
    if t < move:
        return distance_mm * (1.0 - smoothstep(t / move)), 'down'
    return 0.0, 'final_hold'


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
    t0 = rows[0]['elapsed_s']
    up_start = cfg.warmup
    up_end = up_start + cfg.move
    down_start = up_end + cfg.dwell
    down_end = down_start + cfg.move
    axis = 'xyz'.index(cfg.axis)
    col = ['x', 'y', 'z'][axis]
    init = rows[0][f'actual_{col}_mm']
    direction = 1 if cfg.distance_mm > 0 else -1

    def shifted(colprefix, segment):
        ts = [r['elapsed_s'] for r in segment]
        ys = [direction*(r[f'{colprefix}_{col}_mm']-init) for r in segment]
        return ts, ys

    result = {'distance_mm': cfg.distance_mm, 'axis': cfg.axis, 'samples': len(rows),
              'duration_s': rows[-1]['elapsed_s'] - t0,
              'max_feedback_interval_ms': max((r['rx_interval_ms'] for r in rows), default=0),
              'source': 'EGM feedback and sent reference; PC monotonic timestamps, NOT camera-to-robot latency'}
    for name, start, end, rising in [('up',up_start,up_end+cfg.dwell,True),
                                      ('down',down_start,down_end+cfg.settle,False)]:
        seg = [r for r in rows if start-0.05 <= r['elapsed_s'] <= end]
        tr, yr = shifted('ref',seg)
        ta, ya = shifted('actual',seg)
        for percent in (10,50,90):
            th = abs(cfg.distance_mm)*percent/100
            rr = crossing(tr,yr,th,rising)
            aa = crossing(ta,ya,th,rising)
            result[f'{name}_{percent}pct_lag_ms'] = None if rr is None or aa is None else round((aa-rr)*1000,2)
        pairs = [((r[f'ref_{col}_mm']-r[f'actual_{col}_mm'])) for r in seg]
        result[f'{name}_axis_rmse_mm'] = round(math.sqrt(statistics.mean(e*e for e in pairs)),3) if pairs else None
    for name,start,end,target in [('upper_hold',up_end,down_start,cfg.distance_mm),
                                  ('final_hold',down_end,rows[-1]['elapsed_s'],0)]:
        seg = [r for r in rows if start+0.3 <= r['elapsed_s'] <= end]
        if seg:
            errors = [direction*(r[f'actual_{col}_mm']-init)-direction*target for r in seg]
            result[f'{name}_mean_error_mm'] = round(statistics.mean(errors),3)
            result[f'{name}_peak_abs_error_mm'] = round(max(abs(e) for e in errors),3)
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
    a1.set_title('EGM Pose response: streamed reference vs controller feedback')
    a1.legend()
    a2.plot(times,[r-a for r,a in zip(ref,actual)],linewidth=1.3)
    a2.axhline(0,linestyle=':',linewidth=1)
    a2.set_ylabel('Reference - actual (mm)')
    a2.set_xlabel('Time since first valid EGM feedback (s)')
    for ax in (a1,a2):
        ax.grid(alpha=0.25)
        for mark in (cfg.warmup,cfg.warmup+cfg.move,cfg.warmup+cfg.move+cfg.dwell,
                     cfg.warmup+2*cfg.move+cfg.dwell):
            ax.axvline(mark,alpha=.3,linestyle='--')
    fig.savefig(png_path,dpi=160)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description='EGM loopback Virtual Controller Cartesian response test')
    ap.add_argument('--execute', action='store_true',help='Required to enable motion (otherwise no packets sent)')
    ap.add_argument('--axis',choices=['x','y','z'],default='z')
    ap.add_argument('--distance',type=float,default=20.0,dest='distance_mm',help='Signed distance in mm, max abs 30')
    ap.add_argument('--move',type=float,default=1.0,help='Smooth move duration (s), >= 1')
    ap.add_argument('--warmup',type=float,default=2.0,help='Initial feedback/hold seconds, >= 2')
    ap.add_argument('--dwell',type=float,default=2.0,help='Upper hold seconds, >= 1')
    ap.add_argument('--settle',type=float,default=2.0,help='Final hold seconds, >= 1')
    ap.add_argument('--port',type=int,default=6510)
    ap.add_argument('--output',default='EGM_test')
    ap.add_argument('--lp',type=str,default='10',help='Label for current RAPID LP bandwidth; does not set RAPID')
    ap.add_argument('--max-devi',type=str,default='40',help='Label for RAPID max speed deviation; does not set RAPID')
    cfg=ap.parse_args()
    if not cfg.execute:
        ap.print_help()
        print('\nDRY RUN: nothing sent. Add --execute ONLY for RobotStudio Virtual Controller.')
        return
    if not (0 < abs(cfg.distance_mm) <= 30 and cfg.move >= 1 and cfg.warmup >= 2 and cfg.dwell >= 1 and cfg.settle >= 1):
        ap.error('Allowed: 0 < abs(distance) <= 30mm, move >= 1s, warmup >= 2s, dwell >= 1s, settle >= 1s')
    if not (1 <= cfg.port <= 65535):
        ap.error('Invalid UDP port')
    print('VIRTUAL CONTROLLER ONLY. Do NOT use on physical IRC5.')
    print('Close main.py / shadow mode; this test owns 127.0.0.1:%d'%cfg.port)
    print('Expected EGM \\Tool/\\WObj and coordinate frame: same as current Direct EGM routine.')
    print(f'Profile: axis={cfg.axis.upper()} delta={cfg.distance_mm:+g} mm; '
          f'up={cfg.move:g}s hold={cfg.dwell:g}s down={cfg.move:g}s.')
    print('RAPID parameter labels (not changed by script): LP=',cfg.lp,'MaxSpeedDeviation=',cfg.max_devi)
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
    total = cfg.warmup+2*cfg.move+cfg.dwell+cfg.settle
    idx = 'xyz'.index(cfg.axis)
    outdir = Path(cfg.output)
    outdir.mkdir(parents=True,exist_ok=True)
    stem = f'EGM_{datetime.now().strftime("%Y%m%d_%H%M%S")}_response_{cfg.axis}_LP{cfg.lp}_MSD{cfg.max_devi}'
    csvpath = outdir / (stem+'.csv')
    pngpath = outdir / (stem+'.png')
    txtpath = outdir / (stem+'_summary.txt')
    aborted_reason = None
    wait_started = time.monotonic()
    print('[TEST] Listening on 127.0.0.1:%d'%cfg.port)
    try:
        while True:
            try:
                raw,peer=sock.recvfrom(4096)
            except socket.timeout:
                if start is None:
                    if time.monotonic()-wait_started > 30:
                        aborted_reason='No EGM feedback in 30 s'
                        break
                    continue
                aborted_reason='No EGM feedback > 200 ms; command stream interrupted'
                break
            t=time.monotonic()
            if peer[0]!='127.0.0.1':
                continue
            if peer_locked is not None and peer!=peer_locked:
                aborted_reason='EGM peer changed'
                break
            try:
                parsed=parse_robot(raw)
            except Exception:
                continue
            if parsed is None:
                continue
            pos, quat, motor, mci, rapid, joints=parsed
            if motor == egm_pb2.EgmMotorState.MOTORS_OFF or mci == egm_pb2.EgmMCIState.MCI_ERROR:
                aborted_reason='Motors off or EGM error'
                break
            if peer_locked is None:
                peer_locked=peer
                initial=list(pos)
                quat0=list(quat)
                start=t
                print('[TEST] Connected, initial TCP (mm):', [round(v,2) for v in pos], 'peer:',peer)
            elapsed=t-start
            if last_rx is not None and t-last_rx > 0.2:
                aborted_reason='Feedback gap > 200 ms'
                break
            last_rx=t
            last_pos=list(pos)
            offset,phase=profile(elapsed,cfg.warmup,cfg.move,cfg.dwell,cfg.settle,cfg.distance_mm)
            target=list(initial)
            target[idx] += offset
            # Hold fixed initial quaternion, not the varying feedback quaternion.
            seq+=1
            send_pose(sock,peer,seq,target,quat0)
            record={'elapsed_s':round(elapsed,6),'phase':phase,'rx_interval_ms':round(1000*(t-(rows[-1]['t_mono'])) ,3) if rows else 0.0,
                    't_mono':t,'egm_seq':seq,
                    'mci_state':mci,'motor_state':motor,'rapid_state':rapid,
                    'max_joint_abs_deg':max(map(abs,joints[:6])) if len(joints)>=6 else None}
            for i,ax in enumerate('xyz'):
                record[f'ref_{ax}_mm']=target[i]
                record[f'actual_{ax}_mm']=pos[i]
            rows.append(record)
            if len(rows)%125 == 0:
                print(f'[TEST] {elapsed:5.2f}s {phase:12s} ref Δ{cfg.axis.upper()}={offset:+6.2f} mm  actual Δ{cfg.axis.upper()}={pos[idx]-initial[idx]:+6.2f} mm')
            if elapsed >= total:
                break
    except KeyboardInterrupt:
        aborted_reason='Interrupted by user'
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
    keys=[k for k in rows[0] if k!='t_mono']
    with open(csvpath,'w',newline='',encoding='utf-8') as file:
        writer=csv.DictWriter(file,fieldnames=keys)
        writer.writeheader()
        writer.writerows([{k:r[k] for k in keys} for r in rows])
    summary=summarize(rows,cfg)
    if aborted_reason:
        summary['aborted']=aborted_reason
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
