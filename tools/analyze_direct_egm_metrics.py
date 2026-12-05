"""Analyze Direct EGM motion and perception (not cuRobo/PyBullet)."""
import argparse
import json
from pathlib import Path
import numpy as np
import pandas as pd


def summarize(s):
    a = pd.to_numeric(s, errors="coerce").to_numpy(dtype=float)
    a = a[np.isfinite(a)]
    if not len(a):
        return {"n": 0, "mean": None, "median": None, "p95": None, "max": None}
    return {"n": int(len(a)), "mean": float(a.mean()),
            "median": float(np.median(a)), "p95": float(np.percentile(a, 95)),
            "max": float(a.max())}


def rmse(s):
    a = pd.to_numeric(s, errors="coerce").to_numpy(dtype=float)
    a = a[np.isfinite(a)]
    return float(np.sqrt(np.mean(a*a))) if len(a) else None


def estimate_lag(t, a, b, max_lag_s=1.5):
    """Peak velocity correlation at 20ms bins; phase lag, NOT camera-to-robot latency."""
    t = np.asarray(t, float)
    a = np.asarray(a, float)
    b = np.asarray(b, float)
    good = np.isfinite(t) & np.isfinite(a).all(axis=1) & np.isfinite(b).all(axis=1)
    t,a,b=t[good],a[good],b[good]
    if len(t)<30 or t[-1]-t[0]<1.: return None
    keep=np.r_[True,np.diff(t)>0]
    t,a,b=t[keep],a[keep],b[keep]
    grid=np.arange(t[0], t[-1], .02)
    if len(grid)<50:return None
    aa=np.column_stack([np.interp(grid,t,a[:,i]) for i in range(3)])
    bb=np.column_stack([np.interp(grid,t,b[:,i]) for i in range(3)])
    va=np.diff(aa,axis=0)
    vb=np.diff(bb,axis=0)
    axis=int(np.argmax(np.sum(va**2,axis=0)))
    if np.sum(va[:,axis]**2)<1e-6:return None
    va=va[:,axis]; vb=vb[:,axis]
    best=None
    # Do not test lags exceeding available samples. When lag > len(va),
    # va[:len(va)-lag] becomes a nonempty negative-end slice, while
    # vb[lag:] is empty (the NumPy concatenate ValueError in short runs).
    max_shift = min(int(max_lag_s / .02), len(va) - 15)
    for lag in range(max_shift + 1):
        x = va[:-lag] if lag else va
        y = vb[lag:] if lag else vb
        if len(x) != len(y) or len(x) < 15:
            continue
        if np.std(x) < 1e-9 or np.std(y) < 1e-9:
            continue
        corr=float(np.corrcoef(x,y)[0,1])
        if not np.isfinite(corr): continue
        if best is None or corr>best["corr"]:
            best={"lag_ms":round(lag*20.,1),"corr":round(corr,3),"axis":"XYZ"[axis]}
    return best



def controller_clock(df):
    """Controller time for plotting, without pretending it is a PC timestamp.

    Bad header jumps start a new section; plotted line breaks through NaN.
    The segment counter/clock never silently joins two EGM sessions.
    """
    tm = pd.to_numeric(df.get('abb_header_tm_ms', pd.Series(np.nan,index=df.index)), errors='coerce').to_numpy(float)
    seq = pd.to_numeric(df.get('abb_seqno', pd.Series(np.nan,index=df.index)), errors='coerce').to_numpy(float)
    pc = pd.to_numeric(df.t_mono_s, errors='coerce').to_numpy(float)
    x = np.full(len(pc), np.nan)
    sections = np.full(len(pc), -1, int)
    sid = -1
    offset = 0.0
    for i in range(len(pc)):
        if not np.isfinite(tm[i]) or not np.isfinite(seq[i]):
            continue
        if i == 0 or not np.isfinite(tm[i-1]) or not np.isfinite(seq[i-1]):
            sid += 1
            x[i], sections[i] = offset, sid
            continue
        step_tm = (int(tm[i]) - int(tm[i-1])) % (1 << 32)
        step_seq = (int(seq[i]) - int(seq[i-1])) % (1 << 32)
        if 0 < step_tm <= 40 and 1 <= step_seq <= 10:
            x[i] = x[i-1] + step_tm / 1000.0 if np.isfinite(x[i-1]) else offset
            sections[i] = sid
            offset = x[i]
        else:
            sid += 1
            offset += 0.05  # explicit visual gap between sessions
            x[i], sections[i] = offset, sid
    return x, sections, pc, tm, seq


def realtime_factor(df):
    """Ratio of controller elapsed to PC elapsed, based on 2s PC windows.

    Uses contiguous header-clock segments, excludes resets/time jumps,
    returns a descriptive VC playback factor, not servo performance.
    """
    ct, section, pc, _, _ = controller_clock(df)
    r = []
    segments = []
    for sid in np.unique(section[section>=0]):
        ids=np.where((section==sid)&np.isfinite(ct)&np.isfinite(pc))[0]
        if len(ids)<20:continue
        duration_pc=pc[ids[-1]]-pc[ids[0]]
        duration_ctrl=ct[ids[-1]]-ct[ids[0]]
        if duration_pc<=0 or duration_ctrl<=0:continue
        segments.append({'packets':int(len(ids)), 'pc_elapsed_s':round(float(duration_pc),4),
                         'controller_elapsed_s':round(float(duration_ctrl),4),
                         'factor':round(float(duration_ctrl/duration_pc),4)})
        # One factor per about half-second, each measured over 2s PC.
        ends=np.arange(pc[ids[0]]+2,pc[ids[-1]]+.0001,.5)
        for end in ends:
            hi=np.searchsorted(pc[ids],end,side='right')-1
            lo=np.searchsorted(pc[ids],end-2,side='left')
            if 0<=lo<hi<len(ids):
                dp=pc[ids[hi]]-pc[ids[lo]]
                dc=ct[ids[hi]]-ct[ids[lo]]
                if dp>=1.7 and dc>0:r.append(float(dc/dp))
    if not segments:return {'status':'NOT_AVAILABLE','segments':[]}
    longest=max(segments,key=lambda v:v['packets'])
    return {'status':'ESTIMATED_VC_RATE', 'longest_segment':longest,
            'two_second_windows_n':len(r),'two_second_windows_median':float(np.median(r)) if r else None,
            'two_second_windows_p05':float(np.percentile(r,5)) if r else None,
            'two_second_windows_p95':float(np.percentile(r,95)) if r else None,
            'segments':segments}


# Stop metrics are measured on ABB header time, not bursty PC receive time.
# 0.5 s is used for excursion/path; 1.0 s is used for settling if available.
# No additional output CSVs, plots or test scripts are generated.
STOP_WINDOW_S = 0.5
SETTLE_WINDOW_S = 1.0
SETTLE_HOLD_S = 0.08
ROT_SETTLE_TOL_DEG = 0.2
XYZ_SETTLE_TOL_MM = 0.25
MOVING_XYZ_MMS = 20.0  # exclude idle/slow releases from high-speed comparison


def _stop_events(df):
    """Use recorded stop labels; infer from the gesture/clutch edges in older logs."""
    n = len(df)
    clutch = pd.to_numeric(df.get('clutch_active', pd.Series(np.zeros(n))), errors='coerce').fillna(0).to_numpy(int)
    cmd = pd.to_numeric(df.get('rot_cmd', pd.Series(np.zeros(n))), errors='coerce').fillna(0).to_numpy(int)
    labels = df['stop_type'].fillna('').astype(str).to_numpy() if 'stop_type' in df else np.full(n, '', dtype=object)
    events = []
    for i in range(1, n):
        typ = str(labels[i]).strip()
        source = 'logged' if typ else 'inferred'
        if not typ:
            if clutch[i-1] and not clutch[i]:
                typ = 'SPACE_RELEASE_WHILE_ROTATING' if cmd[i-1] else 'SPACE_RELEASE_AFTER_STOP'
            elif clutch[i-1] and clutch[i] and cmd[i-1] and not cmd[i]:
                typ = 'GESTURE_STOP'
        if typ:
            events.append((i, typ, source))
    return events


def _event_window(i, typ, elapsed, sections, clutch, rot_cmd, duration):
    """Require uninterrupted controller-clock data and no new motion command."""
    if not np.isfinite(elapsed[i]) or sections[i] < 0:
        return None
    stop_t = elapsed[i]
    k = i
    while k + 1 < len(elapsed):
        j = k + 1
        if sections[j] != sections[i] or not np.isfinite(elapsed[j]):
            break
        if elapsed[j] > stop_t + duration + 1e-6:
            break
        if typ.startswith('SPACE_RELEASE'):
            if clutch[j]:
                break
        elif typ == 'GESTURE_STOP':
            if not clutch[j] or rot_cmd[j] != 0:
                break
        k = j
    if k == i or elapsed[k] - stop_t < duration - .008:
        return None
    return np.arange(i, k + 1, dtype=int)


def _settle_time(t_rel_s, distance_to_final, tolerance):
    """First time remaining within tolerance of t+1s pose until window ends.

    Not a servo speed measurement; report unavailable when the 1s
    window was interrupted by fresh operator input.
    """
    if t_rel_s[-1] < SETTLE_WINDOW_S - .008:
        return None
    for k in range(len(t_rel_s)):
        if t_rel_s[-1] - t_rel_s[k] < SETTLE_HOLD_S:
            break
        if np.all(distance_to_final[k:] <= tolerance):
            return round(float(t_rel_s[k] * 1000.0), 1)
    return None


def _group_statistics(events, names):
    groups = {}
    for typ in sorted(set(e['stop_type'] for e in events)):
        subset = [e for e in events if e['stop_type'] == typ]
        metrics = {}
        for field in names:
            vals = np.asarray([e.get(field) for e in subset
                               if e.get(field) is not None and np.isfinite(e[field])], float)
            metrics[field] = ({'n': int(len(vals)), 'median': float(np.median(vals)),
                               'p25': float(np.percentile(vals, 25)),
                               'p75': float(np.percentile(vals, 75)),
                               'mean': float(np.mean(vals)),
                               'max': float(np.max(vals))} if len(vals) else {'n': 0})
        groups[typ] = {'n': len(subset), 'metrics': metrics}
    return groups


def summarize_rotation_stops(df):
    """Directional forward excursion + return + angular path on ABB clock.

    Rotvec projection in the TOOL frame at stop is an excellent local axis
    measure for small stopping excursions (<~10deg). Total path uses the
    full SO(3) geodesic angle per packet, so reversal cannot be hidden.
    """
    from scipy.spatial.transform import Rotation as R
    required = {'actual_qw','actual_qx','actual_qy','actual_qz','abb_header_tm_ms','rot_cmd','clutch_active'}
    if not required.issubset(df.columns):
        return {'status':'NOT_AVAILABLE', 'reason':'Missing quaternion / ABB time / gesture columns'}
    ct, sections, pc, _, _ = controller_clock(df)
    q = df[['actual_qx','actual_qy','actual_qz','actual_qw']].to_numpy(float)
    norm = np.linalg.norm(q,axis=1)
    valid = np.isfinite(q).all(axis=1) & (norm > 0.5)
    clutch = pd.to_numeric(df.clutch_active,errors='coerce').fillna(0).to_numpy(int)
    cmd = pd.to_numeric(df.rot_cmd,errors='coerce').fillna(0).to_numpy(int)
    axis = df.selected_tool_axis.fillna('').astype(str).to_numpy() if 'selected_tool_axis' in df else np.full(len(df),'Z')
    events = []
    excluded = []
    for i, typ, source in _stop_events(df):
        if not valid[i] or not np.isfinite(ct[i]):
            continue
        ix = _event_window(i, typ, ct, sections, clutch, cmd, STOP_WINDOW_S)
        if ix is None or not np.all(valid[ix]):
            excluded.append({'type':typ, 't_pc_s':round(float(pc[i]-pc[0]),3), 'why':'incomplete 500ms or new command'})
            continue
        if typ.endswith('AFTER_STOP'):
            continue  # Not a moving stop; do not dilute the moving statistics.
        stop_axis = axis[i-1].upper()
        if stop_axis not in ('X','Y','Z'):
            excluded.append({'type':typ,'t_pc_s':round(float(pc[i]-pc[0]),3),'why':'invalid selected_tool_axis'})
            continue
        # Positive direction means continuing motion in the PRE-STOP command direction.
        direction = int(np.sign(cmd[i-1]))
        if direction == 0:
            excluded.append({'type':typ,'t_pc_s':round(float(pc[i]-pc[0]),3),'why':'no moving rot_cmd'})
            continue
        rot = R.from_quat(q[ix] / norm[ix,None])
        r0 = rot[0]
        local = (r0.inv() * rot).as_rotvec() * (180.0/np.pi)
        signed = direction * local[:, 'XYZ'.index(stop_axis)]
        peak_idx = int(np.argmax(signed))
        forward = max(0.,float(signed[peak_idx]))
        returning = max(0.,forward - float(np.min(signed[peak_idx:])))
        increments = np.degrees((rot[:-1].inv()*rot[1:]).magnitude())
        path = float(np.sum(increments))
        # To compute settling, require uninterrupted controller time to +1s.
        settled = None
        stable_ix = _event_window(i,typ,ct,sections,clutch,cmd,SETTLE_WINDOW_S)
        if stable_ix is not None and np.all(valid[stable_ix]):
            rr = R.from_quat(q[stable_ix]/norm[stable_ix,None]); last=rr[-1]
            dist=np.degrees((rr.inv()*last).magnitude())
            settled = _settle_time(ct[stable_ix]-ct[i], dist, ROT_SETTLE_TOL_DEG)
        step = float(df.at[i,'stop_ref_step_deg']) if 'stop_ref_step_deg' in df and np.isfinite(df.at[i,'stop_ref_step_deg']) else None
        lead = float(df.at[i,'stop_lead_deg']) if 'stop_lead_deg' in df and np.isfinite(df.at[i,'stop_lead_deg']) else None
        events.append({'stop_type':typ,'event_source':source,
            't_pc_s':round(float(pc[i]-pc[0]),3), 't_abb_s':round(float(ct[i]-ct[0]),3),
            'axis':'Tool '+stop_axis,'cmd_direction':direction,
            'forward_excursion_deg':round(forward,4),
            'return_from_peak_deg':round(returning,4),
            'total_rotation_path_deg':round(path,4),
            'time_to_forward_peak_ms_abb':round(float((ct[ix[peak_idx]]-ct[i])*1000),1),
            'settling_time_ms_abb':settled,
            'net_rotation_500ms_deg':round(float(np.degrees((r0.inv()*rot[-1]).magnitude())),4),
            'net_axis_signed_deg':round(float(signed[-1]),4),
            'reference_step_deg':step,'lead_deg_at_stop':lead,
            'window_basis':'ABB controller time'})
    return {'status':'MEASURED_CONTROLLER_TIME','window_ms':500,
            'settling_window_ms':1000,'settling_tolerance_deg':ROT_SETTLE_TOL_DEG,
            'events':events, 'groups':_group_statistics(events,[
                'forward_excursion_deg','return_from_peak_deg','total_rotation_path_deg',
                'time_to_forward_peak_ms_abb','settling_time_ms_abb','reference_step_deg']),
            'excluded':excluded,
            'note':'Forward excursion projects actual orientation on stop-axis and command direction; net displacement is not stopping distance.'}


def summarize_translation_stops(df):
    """Measure XY/XYZ SPACE release in the same ABB 500ms window.

    Classifies moving releases by measured PRE-STOP actual speed. Values from
    mostly-rotation runs must not be presented as 50-100mm/s stopping tests.
    """
    required = {'actual_x_m','actual_y_m','actual_z_m','ref_x_m','ref_y_m','ref_z_m','clutch_active'}
    if not required.issubset(df.columns):
        return {'status':'NOT_AVAILABLE','reason':'Missing translation / clutch columns'}
    ct, sections, pc, _, _ = controller_clock(df)
    pos=df[[f'actual_{ax}_m' for ax in 'xyz']].to_numpy(float)*1000.
    ref=df[[f'ref_{ax}_m' for ax in 'xyz']].to_numpy(float)*1000.
    clutch=pd.to_numeric(df.clutch_active,errors='coerce').fillna(0).to_numpy(int)
    cmd=pd.to_numeric(df.get('rot_cmd', pd.Series(np.zeros(len(df)))),errors='coerce').fillna(0).to_numpy(int)
    events=[];excluded=[]
    for i in range(1,len(df)):
        if not (clutch[i-1]==1 and clutch[i]==0):
            continue
        if not (np.isfinite(pos[i]).all() and np.isfinite(ref[i]).all()):
            continue
        if not np.isfinite(ct[i]) or sections[i]<0:
            continue
        ix=_event_window(i,'SPACE_RELEASE_WHILE_ROTATING',ct,sections,clutch,cmd,STOP_WINDOW_S)
        if ix is None or not (np.isfinite(pos[ix]).all()):
            excluded.append({'t_pc_s':round(float(pc[i]-pc[0]),3),'why':'incomplete 500ms or next SPACE press'})
            continue
        # Infer the pre-release translation direction using 120ms of feedback;
        # reference direction may be different while feedback is catching up.
        start=np.where((sections[:i]==sections[i]) & np.isfinite(ct[:i]) & (ct[:i]<=ct[i]-.12))[0]
        if not len(start):
            continue
        j=int(start[-1]);duration=ct[i]-ct[j]
        v_actual=(pos[i]-pos[j])/duration
        v_ref=(ref[i-1]-ref[j])/max(ct[i-1]-ct[j],1e-9)
        speed=float(np.linalg.norm(v_actual)); ref_speed=float(np.linalg.norm(v_ref))
        # Define forward along actual velocity before release; use ref if
        # actual is near zero but an input has already been requested.
        movement_dir=v_actual if speed>=1. else v_ref
        vn=float(np.linalg.norm(movement_dir))
        if vn < 1e-6:
            movement_dir=np.array([1.,0.,0.]); vn=1.
        u=movement_dir/vn
        disp=pos[ix]-pos[i]
        along=disp@u
        peak_idx=int(np.argmax(along))
        forward=max(0.,float(along[peak_idx]))
        back=max(0.,forward-float(np.min(along[peak_idx:])))
        path=float(np.linalg.norm(np.diff(pos[ix],axis=0),axis=1).sum())
        settled=None
        stable_ix=_event_window(i,'SPACE_RELEASE_WHILE_ROTATING',ct,sections,clutch,cmd,SETTLE_WINDOW_S)
        if stable_ix is not None and np.isfinite(pos[stable_ix]).all():
            distance=np.linalg.norm(pos[stable_ix]-pos[stable_ix][-1],axis=1)
            settled=_settle_time(ct[stable_ix]-ct[i],distance,XYZ_SETTLE_TOL_MM)
        status='MOVING' if speed>=MOVING_XYZ_MMS else 'LOW_SPEED' if speed>=5 else 'NEAR_IDLE'
        events.append({'stop_type':'SPACE_RELEASE_XYZ','t_pc_s':round(float(pc[i]-pc[0]),3),
             't_abb_s':round(float(ct[i]-ct[0]),3),
             'classification':status,'pre_actual_speed_mm_s':round(speed,3),
             'pre_reference_speed_mm_s':round(ref_speed,3),
             'forward_excursion_mm':round(forward,4),
             'return_from_peak_mm':round(back,4),
             'total_translation_path_mm':round(path,4),
             'time_to_forward_peak_ms_abb':round(float((ct[ix[peak_idx]]-ct[i])*1000),1),
             'settling_time_ms_abb':settled,
             'net_displacement_500ms_mm':round(float(np.linalg.norm(disp[-1])),4),
             'window_basis':'ABB controller time'})
    moving=[x for x in events if x['classification']=='MOVING']
    return {'status':'MEASURED_CONTROLLER_TIME' if np.isfinite(ct).any() else 'NOT_AVAILABLE',
            'window_ms':500,'moving_threshold_mm_s':MOVING_XYZ_MMS,
            'settling_window_ms':1000,'settling_tolerance_mm':XYZ_SETTLE_TOL_MM,
            'events':events,'eligible_moving_events':len(moving),
            'moving_groups':_group_statistics(moving,[
                'pre_actual_speed_mm_s','forward_excursion_mm','return_from_peak_mm',
                'total_translation_path_mm','time_to_forward_peak_ms_abb','settling_time_ms_abb']),
            'excluded':excluded,
            'note':'High-speed stopping conclusion requires releases at measured pre-stop actual velocity >=20mm/s, ideally 50-100mm/s.'}


def _formatted_group_stat(group, field, unit):
    s=group.get('metrics',{}).get(field,{'n':0})
    if not s.get('n'):return f'{field}: N/A'
    return (f'{field}: median={s["median"]:.2f}{unit} '
            f'IQR={s["p25"]:.2f}-{s["p75"]:.2f}{unit} (n={s["n"]})')

def analyze_session(csv_file, vision_file=None, out_dir="figs/direct_egm", make_plots=True, report_dir="logs"):
    path=Path(csv_file)
    df=pd.read_csv(path,low_memory=False)
    required=['t_mono_s','armed','event','actual_x_m','actual_y_m','actual_z_m',
              'ref_x_m','ref_y_m','ref_z_m','raw_target_x_m','raw_target_y_m','raw_target_z_m']
    missing=[c for c in required if c not in df.columns]
    if missing: raise ValueError(f"Incomplete EGM telemetry: {missing}")
    if df.empty:
        print('[EGM EVALUATION] EGM log is empty; nothing to analyze.')
        return None
    for c in df.columns:
        if c not in ('event','reason','abb_dt_source','selected_tool_axis','rotation_status','stop_type'):
            df[c]=pd.to_numeric(df[c],errors='coerce')
    df=df.sort_values('t_mono_s').reset_index(drop=True)
    # A RELEASE resets reference directly to measured TCP; it is not a motion
    # command. In old CSVs ref_speed was calculated across that discontinuity.
    # In addition, only continuous armed intervals are valid for speed metrics.
    continuous = ((df['armed']==1) & (df['armed'].shift(1)==1)
                  & df['event'].fillna('').eq('')
                  & df['event'].shift(1).fillna('').eq(''))
    if 'ref_speed_mm_s' in df:
        df.loc[~continuous,'ref_speed_mm_s']=np.nan
    if 'command_speed_mm_s' in df:
        df.loc[df['armed']!=1,'command_speed_mm_s']=np.nan
    active=df[df['armed']==1].copy()
    metrics=["perception_ms", "vision_age_ms", "egm_rx_interval_ms",
             "egm_packet_process_ms", "target_ref_gap_mm", "ref_follow_error_mm",
             "raw_target_error_mm", "actual_speed_mm_s", "ref_speed_mm_s",
             "command_speed_mm_s"]
    report={"source":str(path), "samples":len(df),"active_samples":len(active),
            "duration_s":round(float(df.t_mono_s.iloc[-1]-df.t_mono_s.iloc[0]),3),
            "active_duration_s":float(np.maximum(0,active.t_mono_s.diff().where(active.index.to_series().diff()==1,0)).sum()),
            "note":"Perception ms excludes frame wait and sensor exposure; motion correlation is apparent lag, not end-to-end latency.",
            "all":{}, "active":{}, "rmse_active_mm":{}, "apparent_motion_lag":[], "apparent_motion_lag_status":"DISABLED_UNCALIBRATED"}
    report['vc_realtime_factor']=realtime_factor(df)
    report['rotation_stop']=summarize_rotation_stops(df)
    report['translation_stop']=summarize_translation_stops(df)
    if 'angular_ref_follow_error_deg' in active.columns:
        report['angular_tracking']={'rmse_deg':rmse(active.angular_ref_follow_error_deg),
                                   'p95_deg':summarize(active.angular_ref_follow_error_deg)['p95']}
    for name,data in (("all",df),("active",active)):
        for col in metrics:
            if col in data:report[name][col]=summarize(data[col])
    for col in ("raw_target_error_mm","target_ref_gap_mm","ref_follow_error_mm"):
        report['rmse_active_mm'][col]=rmse(active[col]) if col in active else None
    for axis in 'xyz':
        for first,second,label in (("raw_target","actual","raw_actual"),
                                   ("ref","actual","ref_actual")):
            vals=(active[f'{first}_{axis}_m']-active[f'{second}_{axis}_m'])*1000
            report['rmse_active_mm'][f'{label}_{axis}']=rmse(vals)
    releases=df.index[df.event=='RELEASE']
    # Intentionally do not run raw-hand-to-TCP xcorr in the normal report.
    # The estimator is uncalibrated and can give misleading lag values;
    # even with safe bounds it is not appropriate for stopping evaluation.
    # Preserve the empty JSON key for downstream readers.
    if 'dropped_rows' in df:
        values=df.dropped_rows.dropna()
        report['dropped_rows_last']=int(values.iloc[-1]) if len(values) else 0
    if vision_file and Path(vision_file).exists():
        v=pd.read_csv(vision_file)
        if len(v):
            valid=v[[f'filt_{x}' for x in 'xyz']].notna().all(axis=1)
            t=pd.to_numeric(v.frame_timestamp_s,errors='coerce').to_numpy(dtype=float)
            diff=np.diff(t); diff=diff[np.isfinite(diff)&(diff>.001)&(diff<.5)]
            report['vision']={"file":str(vision_file),"frames":len(v),
                "valid_hand_frames":int(valid.sum()),"valid_fraction":float(valid.mean()),
                "frame_interval_ms":summarize(pd.Series(diff*1000)),
                "frame_rate_median_hz":float(1./np.median(diff)) if len(diff) else None}
    # Keep reports with telemetry under logs/; reserve figs/ for PNG only.
    report_out = Path(report_dir)
    report_out.mkdir(parents=True, exist_ok=True)
    basename=path.stem.removesuffix("_direct_met") + "_direct"
    json_path=report_out/f'{basename}_summary.json'
    txt_path=report_out/f'{basename}_summary.txt'
    lines=[f'DIRECT EGM EVALUATION: {path}',f'Samples={len(df)} active={len(active)} duration={report["duration_s"]:.2f}s',
           f'Active duration={report["active_duration_s"]:.2f}s',
           'NOTE: Apparent motion lag is NOT exposure-to-robot latency.']
    for cat in ('all','active'):
        lines.append(f'\n[{cat.upper()}]')
        for col,s in report[cat].items():
            if s['n']:
                lines.append(f'{col}: mean={s["mean"]:.2f} median={s["median"]:.2f} p95={s["p95"]:.2f} max={s["max"]:.2f}')
    # Report timing as a compact table, not an arbitrary threshold plot.
    lines.append('\n[TIMING — SPACE ACTIVE, ms]')
    lines.append(f'{"Metric":<29}{"Mean":>10}{"Median":>10}{"P95":>10}{"Max":>10}{"N":>8}')
    lines.append('-' * 77)
    timing_labels = [
        ('perception_ms', 'Perception measured span'),
        ('vision_age_ms', 'Published pose age'),
        ('egm_rx_interval_ms', 'EGM inter-arrival interval'),
        ('egm_packet_process_ms', 'EGM Python processing'),
    ]
    for key, label in timing_labels:
        st = report['active'].get(key, {})
        if st.get('n', 0):
            lines.append(f'{label:<29}{st["mean"]:>10.2f}{st["median"]:>10.2f}{st["p95"]:>10.2f}{st["max"]:>10.2f}{st["n"]:>8d}')
        else:
            lines.append(f'{label:<29} unavailable')
    lines.append('NOTE: No fixed 40/100 ms event thresholds or inferred statistical outlier flags.')
    lines.append('NOTE: Perception span does not establish full MediaPipe inference latency.')
    factor=report['vc_realtime_factor']
    lines.append('\n[VC REAL-TIME FACTOR: ABB elapsed / PC elapsed]')
    if factor['status']=='ESTIMATED_VC_RATE':
        m=factor['longest_segment']
        lines.append(f'Longest segment: {m["controller_elapsed_s"]:.3f}s ABB / {m["pc_elapsed_s"]:.3f}s PC = {m["factor"]:.3f}x')
        if factor['two_second_windows_n']:
            lines.append(f'2s PC windows: median={factor["two_second_windows_median"]:.3f}, P05={factor["two_second_windows_p05"]:.3f}, P95={factor["two_second_windows_p95"]:.3f}, n={factor["two_second_windows_n"]}')
        lines.append('This factor describes VC execution vs PC time, not physical robot servo speed.')
    else:lines.append('NOT AVAILABLE: missing EGM header timestamps')
    lines.append('\n[ROTATION STOP — ABB time; 500ms path, 1000ms settle]')
    for typ,entry in report['rotation_stop'].get('groups',{}).items():
        lines.append(f'{typ}: {entry["n"]} valid moving stops')
        for field,unit in [('forward_excursion_deg','deg'), ('return_from_peak_deg','deg'),
                           ('total_rotation_path_deg','deg'), ('time_to_forward_peak_ms_abb','ms'),
                           ('settling_time_ms_abb','ms'), ('reference_step_deg','deg')]:
            lines.append('  '+_formatted_group_stat(entry,field,unit))
    if not report['rotation_stop'].get('groups'):lines.append('No complete 500ms moving stop events')
    lines.append('Settling: within 0.2deg of 1s terminal pose, continuously for >=80ms; N/A if interrupted.')
    lines.append('Net 500ms angle is NOT used as stopping distance: it hides reverse motion.')
    lines.append('\n[TRANSLATION SPACE RELEASE — ABB time; 500ms path, 1000ms settle]')
    tx = report['translation_stop']
    counts={k:sum(e['classification']==k for e in tx.get('events',[])) for k in ('MOVING','LOW_SPEED','NEAR_IDLE')}
    lines.append('Valid release events: '+str(len(tx.get('events',[])))+
                 '; MOVING >=20mm/s: '+str(counts['MOVING'])+
                 ', LOW_SPEED 5-20mm/s: '+str(counts['LOW_SPEED'])+
                 ', NEAR_IDLE <5mm/s: '+str(counts['NEAR_IDLE']))
    for entry in tx.get('moving_groups',{}).values():
        for field,unit in [('pre_actual_speed_mm_s','mm/s'), ('forward_excursion_mm','mm'),
                           ('return_from_peak_mm','mm'), ('total_translation_path_mm','mm'),
                           ('time_to_forward_peak_ms_abb','ms'),('settling_time_ms_abb','ms')]:
            lines.append('  '+_formatted_group_stat(entry,field,unit))
    if not counts['MOVING']:
        lines.append('NOT TESTED AT SPEED: no SPACE release with pre-stop actual speed >=20mm/s.')
    lines.append('Settling: within 0.25mm of 1s terminal pose, continuously for >=80ms; N/A if interrupted.')
    if 'angular_tracking' in report:
        lines.append(f'Angular reference tracking RMSE: {report["angular_tracking"]["rmse_deg"]:.3f}deg (SPACE-active)')
    lines.append('NOTE: Do not treat uncalibrated raw-hand xcorr lag as end-to-end latency.')

    lines.append('\n[ACTIVE RMSE, mm]')
    for k,v in report['rmse_active_mm'].items():
        lines.append(f'{k}: {v:.3f}' if v is not None else f'{k}: unavailable')
    lines.append('\n[Apparent target-to-actual motion lag]')
    lines.append('DISABLED / UNCALIBRATED: raw-hand xcorr is not a validated end-to-end latency metric.')
    if 'vision' in report:
        lines.append(f'\n[Vision] {report["vision"]["valid_hand_frames"]}/{report["vision"]["frames"]} valid frames')
    txt_path.write_text('\n'.join(lines)+'\n',encoding='utf-8')
    json_path.write_text(json.dumps(report,indent=2,ensure_ascii=False),encoding='utf-8')
    print('\n'.join(lines));print('[EGM EVALUATION] Summary:',txt_path)
    if make_plots:
        try:
            import matplotlib.pyplot as plt
            plot_out = Path(out_dir)
            plot_out.mkdir(parents=True, exist_ok=True)
            t, segment_ids, t_pc, _, _ = controller_clock(df)
            if not np.isfinite(t).any():
                t=t_pc-t_pc[0]
                time_basis='PC receive time (ABB header unavailable)'
            else:
                time_basis='ABB controller time'
            t=t-t[np.where(np.isfinite(t))[0][0]]
            # Do not draw lines across header-clock discontinuities.
            breaks=np.r_[False, segment_ids[1:]!=segment_ids[:-1]]
            # One image for XYZ and angular tracking, rather than many files.
            has_orientation=('angular_ref_follow_error_deg' in df.columns and
                             pd.to_numeric(df.angular_ref_follow_error_deg,errors='coerce').notna().any())
            fig,axes=plt.subplots(4 if has_orientation else 3,1,figsize=(11,10 if has_orientation else 8),sharex=True)
            for axis,ax in zip('xyz',axes[:3]):
                for prefix,label in (("raw_target","Mapped target"),("ref","EGM reference"),("actual","Actual TCP")):
                    ax.plot(t, np.where(breaks, np.nan, df[f'{prefix}_{axis}_m'].to_numpy(float)*1000),label=label,linewidth=1)
                ax.set_ylabel(f'{axis.upper()} (mm)');ax.grid(True,alpha=.3)
            axes[0].legend(ncol=3,loc='best',fontsize=9)
            if has_orientation:
                axes[3].plot(t,np.where(breaks,np.nan,df.angular_ref_follow_error_deg.to_numpy(float)),
                             label='Ref - actual orientation',linewidth=1)
                if 'angular_target_error_deg' in df.columns:
                    axes[3].plot(t,np.where(breaks,np.nan,df.angular_target_error_deg.to_numpy(float)),
                                 label='Target - actual orientation',linewidth=1,alpha=.7)
                axes[3].set_ylabel('Error (deg)');axes[3].grid(True,alpha=.3);axes[3].legend(fontsize=9)
            axes[-1].set_xlabel('Elapsed '+time_basis+' (s)')
            fig.suptitle('Mapped target / EGM reference / actual TCP')
            fig.tight_layout();fig.savefig(plot_out/f'{basename}_tracking.png',dpi=145);plt.close(fig)
            # 2. Diagnosis: Python limiter vs robot following error.
            fig,ax=plt.subplots(figsize=(11,4.2))
            for col,label in (("target_ref_gap_mm","Target - reference (limiter)"),
                              ("ref_follow_error_mm","Reference - actual"),
                              ("raw_target_error_mm","Target - actual (total)")):
                if col in df: ax.plot(t,np.where(breaks,np.nan,df[col].to_numpy(float)),label=label,linewidth=1)
            for i in releases:
                ax.axvline(float(t[i]),alpha=.20,linestyle='--')
            ax.set(xlabel='Elapsed '+time_basis+' (s)',ylabel='Distance (mm)',title='Tracking errors (dashed = SPACE release)')
            ax.grid(True,alpha=.3);ax.legend(fontsize=9);fig.tight_layout()
            fig.savefig(plot_out/f'{basename}_errors.png',dpi=145);plt.close(fig)
            print('[EGM EVALUATION] Saved 2 focused PNG charts to',plot_out)
        except ImportError:
            print('[EGM EVALUATION] matplotlib not installed; saved text/JSON only.')
    return report


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('csv_file')
    ap.add_argument('--vision-file',default=None)
    ap.add_argument('--out-dir',default='figs/direct_egm',help='PNG figures directory')
    ap.add_argument('--report-dir',default='logs',help='TXT/JSON summary directory')
    ap.add_argument('--no-plots',action='store_true')
    args=ap.parse_args()
    analyze_session(args.csv_file,args.vision_file,args.out_dir,not args.no_plots,report_dir=args.report_dir)

if __name__=='__main__':main()
