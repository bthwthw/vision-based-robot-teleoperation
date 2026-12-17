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

# Plotting is independent of the legacy TXT/JSON statistics below.
_PLOT_SIGNALS = (
    ('target', 'Target', '#555555', '--', 1.15),
    ('ref', 'Reference', '#0072BD', '-', 1.1),
    ('actual', 'Actual', '#D95319', '-', 1.05),
)
_ERROR_SIGNALS = (
    ('target_actual', 'Target - Actual', '#D95319', '-', 1.05),
    ('ref_actual', 'Reference - Actual', '#0072BD', '-', 1.1),
    ('target_ref', 'Target − Reference', '#777777', '--', 1.05),
)


def _plot_clock(df):
    """ABB elapsed seconds; restart sections remain independent. No bridging."""
    t, sections, pc, _, _ = controller_clock(df)
    if np.isfinite(t).any():
        t = t - t[np.isfinite(t)][0]
        label = 'Time (s)'
    else:
        t = pc - pc[0]
        sections = np.zeros(len(df), dtype=int)
        label = 'PC receive time (s)'
    groups = [np.flatnonzero((sections == s) & np.isfinite(t))
              for s in np.unique(sections[sections >= 0])]
    groups = [g for g in groups if len(g)]
    return t, groups, label


def _space_regions(df, t, groups):
    """Shade only observed RELEASE -> next PRESS, independently per section."""
    if 'clutch_active' in df:
        clutch = pd.to_numeric(df.clutch_active, errors='coerce').to_numpy(float)
    else:
        # Legacy logs: use explicit edges, never assume initial SPACE state.
        clutch = np.full(len(df), np.nan)
        for g in groups:
            state = np.nan
            for i in g:
                event = df.event.iloc[i]
                if event == 'PRESS': state = 1.
                elif event == 'RELEASE': state = 0.
                clutch[i] = state
    regions = []
    for g in groups:
        start = None
        for prev, i in zip(g[:-1], g[1:]):
            if clutch[prev] == 1 and clutch[i] == 0:
                start = t[i]
            elif clutch[i] == 1 and start is not None:
                regions.append((float(start), float(t[i])))
                start = None
            elif not np.isfinite(clutch[i]) and start is not None:
                regions.append((float(start), float(t[prev])))
                start = None
        if start is not None:
            regions.append((float(start), float(t[g[-1]])))
    return regions


def _orientation_data(df):
    """Absolute roll/pitch/yaw (R = Rz Ry Rx); quaternion geodesic errors."""
    from scipy.spatial.transform import Rotation as R
    import warnings
    qs, eulers = {}, {}
    n = len(df)
    singular = False
    for key, prefix in (('target','rot_target'), ('ref','ref'), ('actual','actual')):
        cols = [f'{prefix}_q{c}' for c in 'xyzw']
        q = (df[cols].to_numpy(float) if set(cols).issubset(df.columns)
             else np.full((n,4), np.nan))
        norms = np.linalg.norm(q, axis=1)
        valid = np.isfinite(q).all(axis=1) & (norms > 1e-12)
        q[valid] /= norms[valid,None]
        q[~valid] = np.nan
        e = np.full((n,3), np.nan)
        if valid.any():
            with warnings.catch_warnings(record=True) as caught:
                warnings.simplefilter('always')
                e[valid] = R.from_quat(q[valid]).as_euler('xyz', degrees=True)
            singular |= any('Gimbal lock' in str(w.message) for w in caught)
        qs[key], eulers[key] = q, e
    errors = {}
    for a,b in (('target','actual'),('ref','actual'),('target','ref')):
        qa,qb = qs[a],qs[b]
        good = np.isfinite(qa).all(axis=1) & np.isfinite(qb).all(axis=1)
        err = np.full(n,np.nan)
        if good.any():
            err[good] = np.degrees((R.from_quat(qa[good]).inv()*R.from_quat(qb[good])).magnitude())
        errors[f'{a}_{b}'] = err
    return qs, eulers, errors, singular


def _plot_data(df):
    pos = {k: df[[f'{p}_{a}_m' for a in 'xyz']].to_numpy(float)*1000
           for k,p in (('target','raw_target'),('ref','ref'),('actual','actual'))}
    # Current logger substitutes ref for raw_target outside motion.track().
    # Mask that placeholder, not the actual/reference braking trajectory.
    valid_target = df.armed.eq(1).to_numpy()
    if 'clutch_active' in df:
        valid_target &= df.clutch_active.eq(1).to_numpy()
    if 'diag_track_called' in df:
        valid_target &= df.diag_track_called.eq(1).to_numpy()
    pos['target'][~valid_target] = np.nan
    pos_err = {f'{a}_{b}': np.linalg.norm(pos[a]-pos[b],axis=1)
               for a,b in (('target','actual'),('ref','actual'),('target','ref'))}
    qs,euler,ori_err,singular = _orientation_data(df)
    ori_valid = df.armed.eq(1).to_numpy()
    if 'clutch_active' in df:
        ori_valid &= df.clutch_active.eq(1).to_numpy()
    if 'rotation_status' in df:
        status = df.rotation_status.fillna('').astype(str)
        # HOLD ORIENTATION is a valid held target while enabled. During a
        # polynomial stop, target is overwritten with ref, so mask it.
        ori_valid &= (status.str.startswith('TOOL ') | status.eq('HOLD ORIENTATION')).to_numpy()
    euler['target'][~ori_valid] = np.nan
    qs['target'][~ori_valid] = np.nan
    for k in ('target_actual','target_ref'):
        ori_err[k][~ori_valid] = np.nan
    return pos,pos_err,qs,euler,ori_err,singular


def _unwrap_euler_for_plot(eulers, groups):
    """Unwrap absolute RPY within each clock section, not across missing data.

    Start Actual on its principal branch. Align Reference to Actual and
    Target to Reference at the beginning of each valid run, using only
    equivalent 360-degree offsets. No rotation or metric is changed.
    This removes +/-180 wraps, not the Euler singularity at pitch +/-90.
    """
    result = {key: np.full_like(value, np.nan) for key, value in eulers.items()}
    for g in groups:
        for key, anchor in (('actual', None), ('ref', 'actual'), ('target', 'ref')):
            valid = np.isfinite(eulers[key][g]).all(axis=1)
            ids = np.flatnonzero(valid)
            for run in np.split(ids, np.flatnonzero(np.diff(ids) != 1)+1):
                if not len(run): continue
                ix = g[run]
                vals = np.rad2deg(np.unwrap(np.deg2rad(eulers[key][ix]), axis=0))
                if anchor is not None:
                    a = result[anchor][ix]
                    overlap = np.flatnonzero(np.isfinite(a).all(axis=1))
                    if len(overlap):
                        k = overlap[0]
                        vals += 360. * np.round((a[k]-vals[k])/360.)
                result[key][ix] = vals
    return result


def _plot_line(ax, t, values, groups, color, linestyle, lw):
    for g in groups:
        ax.plot(t[g], values[g], color=color, ls=linestyle, lw=lw,
                solid_capstyle='round', zorder=4 if linestyle=='--' else 3)


def _decorate_axis(ax, regions, breaks, ylabel, *, error=False):
    from matplotlib.ticker import MaxNLocator, ScalarFormatter
    for a,b in regions:
        if b>a: ax.axvspan(a,b,color='#9299a2',alpha=.17,lw=0,zorder=0)
    for b in breaks:
        ax.axvline(b,color='#555555',lw=.85,ls=':',alpha=.8,zorder=4)
    ax.set_ylabel(ylabel)
    ax.grid(True,alpha=.22,lw=.6)
    ax.set_axisbelow(True)
    for spine in ax.spines.values():
        spine.set_linewidth(.65)
        spine.set_color('#333333')
    ax.yaxis.set_major_locator(MaxNLocator(nbins=4))
    fmt=ScalarFormatter(useOffset=False)
    fmt.set_scientific(False)
    ax.yaxis.set_major_formatter(fmt)
    ax.tick_params(labelsize=9, direction='in', top=True, right=True, width=.65)
    if error: ax.set_ylim(bottom=0)


def _figure_legend(ax, styles, breaks, loc='upper right'):
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    handles=[Line2D([0],[0],color=c,ls=ls,lw=lw+0.3,label=label)
             for _,label,c,ls,lw in styles]
    handles.append(Patch(facecolor='#9299a2',alpha=.17,label='SPACE released'))
    if breaks:
        handles.append(Line2D([0],[0],color='#555555',ls=':',label='Clock break'))
    ax.legend(handles=handles, loc=loc, frameon=True, fancybox=False,
              framealpha=1, edgecolor='#444444', fontsize=7, handlelength=1.7,
              borderpad=.35, labelspacing=.25)


def _save_figure(fig, path):
    fig.savefig(path.with_suffix('.png'), dpi=300)
    fig.savefig(path.with_suffix('.pdf'))


def plot_session(df, basename, out_dir, *, stop_plots=False, report=None):
    import matplotlib.pyplot as plt
    plot_out=Path(out_dir); plot_out.mkdir(parents=True,exist_ok=True)
    t,groups,time_label=_plot_clock(df)
    if not groups: raise ValueError('No usable time samples for plotting')
    regions=_space_regions(df,t,groups)
    breaks=[float((t[a[-1]]+t[b[0]])/2) for a,b in zip(groups[:-1],groups[1:])]
    pos,pos_err,qs,euler,ori_err,singular=_plot_data(df)
    euler = _unwrap_euler_for_plot(euler, groups)
    if singular:
        print('[EGM PLOTS] Euler gimbal lock present; quaternion errors remain valid.')
    with plt.rc_context({'font.size':10,'axes.titlesize':10,'axes.labelsize':10,
                         'axes.titleweight':'normal','legend.fontsize':8,
                         'figure.facecolor':'white','axes.facecolor':'white'}):
        # Figure A: absolute Cartesian position and unwrapped absolute RPY angles.
        fig=plt.figure(figsize=(7.2,7.0))
        outer=fig.add_gridspec(2,1,left=.13,right=.98,top=.96,
                               bottom=.075,hspace=.34)
        axes=[]
        for group in range(2):
            inner=outer[group].subgridspec(3,1,hspace=.15)
            first=None
            for row in range(3):
                ax=fig.add_subplot(inner[row],sharex=first)
                if first is None: first=ax
                ax.tick_params(labelbottom=(row==2))
                axes.append(ax)
        for j,ax in enumerate(axes):
            is_ori=j>=3; axis=j%3
            data=euler if is_ori else pos
            for key,_,color,ls,lw in _PLOT_SIGNALS:
                _plot_line(ax,t,data[key][:,axis],groups,color,ls,lw)
            ylabel=(('Roll','Pitch','Yaw')[axis]+' (°)' if is_ori else 'XYZ'[axis]+' (mm)')
            _decorate_axis(ax,regions,breaks,ylabel)
            # Avoid visually exaggerating sub-millidegree drift in translation-only runs.
            # Absolute Euler values are untouched; only the axis display range changes.
            if is_ori and any(np.isfinite(v[:,axis]).any() for v in data.values()):
                lo,hi=ax.get_ylim()
                if hi-lo<1.:
                    mid=(lo+hi)/2
                    ax.set_ylim(mid-.5,mid+.5)
            if not any(np.isfinite(v[:,axis]).any() for v in data.values()):
                ax.text(.5,.5,'Data unavailable',transform=ax.transAxes,ha='center',color='#666666')
        axes[0].set_title('(a) Translation tracking',loc='left',pad=6)
        axes[3].set_title('(b) Orientation tracking (RPY)',loc='left',pad=6)
        _figure_legend(axes[0],_PLOT_SIGNALS,breaks,loc='upper left')
        for ax in (axes[2],axes[5]):
            ax.set_xlabel(time_label)
            ax.set_xlim(float(t[groups[0][0]]),float(t[groups[-1][-1]]) if len(df)>1 else 1.)
        _save_figure(fig,plot_out/f'{basename}_tracking');plt.close(fig)

        # Figure B: Euclidean position errors and geodesic orientation errors.
        fig,axes=plt.subplots(2,1,figsize=(7.2,3.8),sharex=True)
        for ax,data,label,title in zip(axes,(pos_err,ori_err),('Error (mm)','Error (°)'),
                                        ('(a) Position error','(b) Orientation error')):
            for key,_,color,ls,lw in _ERROR_SIGNALS:
                _plot_line(ax,t,data[key],groups,color,ls,lw)
            _decorate_axis(ax,regions,breaks,label,error=True)
            ax.set_title(title,loc='left',pad=6)
            if not any(np.isfinite(v).any() for v in data.values()):
                ax.text(.5,.5,'Data unavailable',transform=ax.transAxes,ha='center',color='#666666')
        for ax in axes:
            ax.set_xlim(float(t[groups[0][0]]),float(t[groups[-1][-1]]) if len(df)>1 else 1.)
        _figure_legend(axes[0],_ERROR_SIGNALS,breaks)
        axes[-1].set_xlabel(time_label)
        fig.subplots_adjust(left=.13,right=.98,top=.92,bottom=.13,hspace=.36)
        _save_figure(fig,plot_out/f'{basename}_errors');plt.close(fig)
        if stop_plots:
            _plot_stop_response(df,report or {},t,groups,regions,pos,qs,pos_err,ori_err,plot_out,basename)
    print('[EGM EVALUATION] Saved tracking and error PNG/PDF to',plot_out)


def _plot_stop_response(df, report, t, groups, regions, pos, qs, pos_err, ori_err, out, basename):
    """Optional C: one representative moving release per available modality.

    Selection uses actual pre-stop speed, not just a commanded gesture.
    For orientation the signed local excursion is relative to the release pose
    (a stop-distance diagnostic, NOT the absolute Euler tracking in Figure A).
    """
    import matplotlib.pyplot as plt
    from scipy.spatial.transform import Rotation as R
    from matplotlib.lines import Line2D
    pc=df.t_mono_s.to_numpy(float); pc=pc-pc[0]
    group_of=np.full(len(df),-1,int)
    for n,g in enumerate(groups): group_of[g]=n
    choices=[]
    for mode,events in [('translation',report.get('translation_stop',{}).get('events',[])),
                        ('orientation',report.get('rotation_stop',{}).get('events',[]))]:
        candidates=[]
        for ev in events:
            if mode=='translation' and ev.get('classification')!='MOVING': continue
            if mode=='orientation' and ev.get('stop_type') not in ('GESTURE_STOP','SPACE_RELEASE_WHILE_ROTATING'): continue
            i=int(np.argmin(abs(pc-ev['t_pc_s'])))
            if abs(pc[i]-ev['t_pc_s'])>.01 or group_of[i]<0: continue
            g=groups[group_of[i]]
            before=g[(t[g]<=t[i]-.12)]
            if not len(before): continue
            j=before[-1]
            if mode=='translation':
                speed=ev['pre_actual_speed_mm_s']
                direction=pos['actual'][i]-pos['actual'][j]
                if np.linalg.norm(direction)<1e-9: continue
                direction/=np.linalg.norm(direction)
            else:
                q=qs['actual'][[j,i]]
                if not np.isfinite(q).all(): continue
                rr=R.from_quat(q)
                speed=np.degrees((rr[0].inv()*rr[1]).magnitude())/(t[i]-t[j])
                if speed<1.: continue # only for representative event selection
                direction=np.eye(3)['XYZ'.index(ev['axis'][-1])]*ev['cmd_direction']
            candidates.append((speed,i,direction,ev))
        if candidates:
            median=np.median([x[0] for x in candidates])
            choices.append((mode,min(candidates,key=lambda x:abs(x[0]-median))))
    if not choices:
        print('[EGM PLOTS] No eligible moving events for optional stop response.');return
    fig,axes=plt.subplots(3,len(choices),figsize=(6.5,5.7),squeeze=False,sharex='col')
    handles=[Line2D([0],[0],color=c,lw=1.4,label=k) for k,c in [('Reference','#2166ac'),('Actual','#d95f02')]]
    for col,(mode,(speed,i,direction,ev)) in enumerate(choices):
        g=groups[group_of[i]]
        # Do not mix the next motion command into the selected stop response.
        end=t[i]+1.
        after=g[g>i]
        if 'clutch_active' in df:
            clutch=df.clutch_active.to_numpy(float)
            if ev['stop_type'].startswith('SPACE_RELEASE'):
                new=after[clutch[after]==1]
            else:
                cmd=df.rot_cmd.to_numpy(float)
                new=after[(clutch[after]!=1)|(cmd[after]!=0)]
            if len(new): end=min(end,t[new[0]]-1e-9)
        ix=g[(t[g]>=t[i]-.35)&(t[g]<=end)]
        x=t[ix]-t[i]
        data={}; rates={}
        for key in ('ref','actual'):
            if mode=='translation':
                p=pos[key][ix]; data[key]=(p-pos['actual'][i])@direction
                diff=np.linalg.norm(np.diff(p,axis=0),axis=1)
            else:
                q=qs[key][ix]; base=R.from_quat(qs['actual'][i]); rr=R.from_quat(q)
                data[key]=np.degrees((base.inv()*rr).as_rotvec())@direction
                diff=np.degrees((rr[:-1].inv()*rr[1:]).magnitude())
            dt=np.diff(x); rates[key]=np.r_[np.nan,np.divide(diff,dt,out=np.full_like(diff,np.nan),where=dt>0)]
        for key,c in [('ref','#2166ac'),('actual','#d95f02')]:
            axes[0,col].plot(x,data[key],color=c,lw=1.3)
            axes[1,col].plot(x,rates[key],color=c,lw=1.3)
        error=(pos_err if mode=='translation' else ori_err)['ref_actual']
        axes[2,col].plot(x,error[ix],color='#2166ac',lw=1.3)
        unit='mm' if mode=='translation' else '°'
        stop_label='SPACE release' if ev['stop_type'].startswith('SPACE_RELEASE') else 'Gesture stop'
        axes[0,col].set_title(f'({chr(97+col)}) {mode.title()} — {stop_label}' if len(choices)==1
                              else f'({chr(97+col)}) {mode.title()}\n{stop_label}',loc='left',pad=6)
        axes[0,col].legend(handles=handles,loc='upper left',frameon=True,fancybox=False,
                           framealpha=1,edgecolor='#444444',fontsize=8)
        local_regions=[(max(a-t[i],x[0]),min(b-t[i],x[-1])) for a,b in regions if b>=t[ix[0]] and a<=t[ix[-1]]]
        for row,label in enumerate((f'Excursion ({unit})',f'Speed ({unit}/s)',f'Error ({unit})')):
            ax=axes[row,col];_decorate_axis(ax,local_regions,[],label,error=row>0)
            ax.axvline(0,color='#444444',ls=':',lw=1)
        axes[-1,col].set_xlabel('Time from stop command (s)')
        axes[-1,col].set_xlim(x[0],x[-1])
    fig.subplots_adjust(top=.88 if len(choices)==1 else .83,bottom=.11,left=.16,right=.98,hspace=.22,wspace=.55)
    _save_figure(fig,out/f'{basename}_stop_response');plt.close(fig)


def plot_report_details(df, vision_file, basename, out_dir, selection):
    """Opt-in thesis plots, selected from the existing telemetry; no resampling."""
    import matplotlib.pyplot as plt
    out=Path(out_dir); out.mkdir(parents=True,exist_ok=True)
    t,groups,label=_plot_clock(df)
    if not groups: return
    regions=_space_regions(df,t,groups)
    breaks=[float((t[a[-1]]+t[b[0]])/2) for a,b in zip(groups[:-1],groups[1:])]
    with plt.rc_context({'font.size':10,'axes.labelsize':10,'axes.titlesize':10,
                         'figure.facecolor':'white','axes.facecolor':'white'}):
        if 'filter' in selection and vision_file and Path(vision_file).exists():
            v=pd.read_csv(vision_file)
            cols=[f'{prefix}_{axis}' for prefix in ('raw','filt') for axis in 'xyz']
            if len(v) and all(c in v for c in cols+['frame_timestamp_s']):
                tv=pd.to_numeric(v.frame_timestamp_s,errors='coerce').to_numpy(float)
                if np.isfinite(tv).any() and v[cols].notna().any().any():
                    tv-=tv[np.isfinite(tv)][0]
                    fig,axes=plt.subplots(3,1,figsize=(7.2,4.5),sharex=True)
                    for ax,axis in zip(axes,'xyz'):
                        for prefix,name,color in [('raw','Raw','#999999'),('filt','Filtered','#0072BD')]:
                            ax.plot(tv,pd.to_numeric(v[f'{prefix}_{axis}'],errors='coerce')*1000,
                                    color=color,lw=1,label=name)
                        _decorate_axis(ax,[],[],f'{axis.upper()} (mm)')
                    axes[0].legend(loc='upper right',fancybox=False,framealpha=1,edgecolor='#444444',fontsize=8)
                    axes[-1].set_xlabel('Camera elapsed time (s)')
                    fig.tight_layout(pad=.8); _save_figure(fig,out/f'{basename}_filter'); plt.close(fig)
        if 'dynamics' in selection:
            sets=[('ref_speed_mm_s','linear_ref_accel_mm_s2','linear_ref_jerk_mm_s3'),
                  ('angular_ref_speed_deg_s','angular_ref_accel_deg_s2','angular_ref_jerk_deg_s3')]
            if any(c in df and df[c].notna().any() for col in sets for c in col):
                fig,axes=plt.subplots(3,2,figsize=(7.2,4.8),sharex=True)
                for col,keys in enumerate(sets):
                    unit='mm' if col==0 else 'deg'
                    axes[0,col].set_title('Translation' if col==0 else 'Rotation')
                    for row,(key,quantity,power) in enumerate(zip(keys,('Speed','Accel.','Jerk'),('','²','³'))):
                        ax=axes[row,col]
                        if key in df and df[key].notna().any():
                            _plot_line(ax,t,df[key].to_numpy(float),groups,'#0072BD','-',1.05)
                        else: ax.text(.5,.5,'Unavailable',transform=ax.transAxes,ha='center')
                        _decorate_axis(ax,regions,breaks,f'{quantity} ({unit}/s{power})',error=True)
                    axes[-1,col].set_xlabel(label)
                fig.tight_layout(pad=.8); _save_figure(fig,out/f'{basename}_dynamics'); plt.close(fig)
        if 'singularity' in selection and 'sigma_min_ref' in df and df.sigma_min_ref.notna().any():
            fig,ax=plt.subplots(figsize=(7.2,2.8))
            _plot_line(ax,t,df.sigma_min_ref.to_numpy(float),groups,'#0072BD','-',1.05)
            guard=df.guard_status.fillna('').astype(str) if 'guard_status' in df else pd.Series('',index=df.index)
            blocked=guard.str.startswith('GUARD:').to_numpy() & np.isfinite(t) & df.sigma_min_ref.notna().to_numpy()
            if blocked.any():
                ax.scatter(t[blocked],df.sigma_min_ref.to_numpy()[blocked],s=8,c='#D95319',label='Guard braking (any cause)')
                ax.legend(loc='upper right',fancybox=False,framealpha=1,edgecolor='#444444',fontsize=8)
            _decorate_axis(ax,regions,breaks,'Reference $\\sigma_{min}$',error=True)
            ax.set_xlabel(label); fig.tight_layout(pad=.8)
            _save_figure(fig,out/f'{basename}_singularity'); plt.close(fig)


def analyze_session(csv_file, vision_file=None, out_dir="figs/direct_egm", make_plots=True, report_dir="logs", stop_plots=False, report_plots=()):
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
        if c not in ('event','reason','guard_status','abb_dt_source','selected_tool_axis','rotation_status','translation_status','stop_type'):
            df[c]=pd.to_numeric(df[c],errors='coerce')
    df=df.sort_values('t_mono_s').reset_index(drop=True)
    detail_df=df.copy() if report_plots else None
    # Preserve the legacy summary speed mask for comparability. The optional
    # stop plot computes speed from continuous controller-clock poses instead.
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
    import re
    basename=re.sub(r"\(\d+\)$", "", path.stem).rstrip().removesuffix("_direct_met") + "_direct"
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
        angular_rmse=report['angular_tracking']['rmse_deg']
        lines.append(f'Angular reference tracking RMSE: {angular_rmse:.3f}deg (SPACE-active)' if angular_rmse is not None else 'Angular reference tracking RMSE: unavailable (no active samples)')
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
            plot_session(df, basename, out_dir, stop_plots=stop_plots, report=report)
            if report_plots:
                plot_report_details(detail_df, vision_file, basename, out_dir, report_plots)
        except ImportError as exc:
            print('[EGM EVALUATION] Plot dependency unavailable; saved text/JSON only:', exc)
    return report


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('csv_file')
    ap.add_argument('--vision-file',default=None)
    ap.add_argument('--out-dir',default='figs/direct_egm',help='PNG figures directory')
    ap.add_argument('--report-dir',default='logs',help='TXT/JSON summary directory')
    ap.add_argument('--no-plots',action='store_true')
    ap.add_argument('--stop-plots',action='store_true',help='Also save representative moving stop response (Figure C)')
    ap.add_argument('--report-plots',nargs='+',choices=['filter','dynamics','singularity'],default=[],
                    help='Select additional thesis plots only when relevant')
    args=ap.parse_args()
    analyze_session(args.csv_file,args.vision_file,args.out_dir,not args.no_plots,report_dir=args.report_dir,stop_plots=args.stop_plots,report_plots=args.report_plots)

if __name__=='__main__':main()
