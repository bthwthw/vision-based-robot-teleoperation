"""One Direct EGM session analyzer: tracking, timing, motion lag, two plots.

Outputs one *_direct_summary.txt, one *_direct_summary.json and two PNGs.
No other summary files are produced. RobotStudio VC diagnostics only.
"""
import argparse
import json
from pathlib import Path
import numpy as np
import pandas as pd
from scipy.signal import butter, correlate, sosfiltfilt


def summarize(series):
    a = pd.to_numeric(series, errors='coerce').to_numpy(dtype=float)
    a = a[np.isfinite(a)]
    if not len(a): return {'n':0,'mean':None,'median':None,'p95':None,'max':None}
    return {'n':int(len(a)),'mean':float(a.mean()),'median':float(np.median(a)),'p95':float(np.percentile(a,95)),'max':float(a.max())}


def rmse(series):
    a = pd.to_numeric(series, errors='coerce').to_numpy(dtype=float)
    a = a[np.isfinite(a)]
    return float(np.sqrt(np.mean(a*a))) if len(a) else None


def timing_stats(series):
    a = pd.to_numeric(series, errors='coerce').to_numpy(dtype=float)
    a = a[np.isfinite(a) & (a >= 0)]
    return {'n':int(len(a)),'mean_ms':round(float(np.mean(a)),3) if len(a) else None,'std_ms':round(float(np.std(a,ddof=1)),3) if len(a)>1 else (0.0 if len(a) else None)}


def interp3(t, pos, grid):
    return np.column_stack([np.interp(grid,t,pos[:,i]) for i in range(3)])


def ncc_lag(x, y, step=.01, max_lag=1.0):
    """Overlap-normalized 3D position correlation for nonnegative lags."""
    n = len(x)
    if n < 40: return None
    cross = sum(correlate(y[:,i],x[:,i],mode='full',method='fft') for i in range(3))
    ks = np.arange(min(round(max_lag/step),n//3)+1,dtype=int)
    scores = np.full(len(ks),-np.inf)
    for k in ks:
        a,b = x[:n-k],y[k:]
        am,bm = a.mean(axis=0),b.mean(axis=0)
        aa,bb = np.sum((a-am)**2),np.sum((b-bm)**2)
        if aa>1e-12 and bb>1e-12: scores[k] = (cross[n-1+k]-(n-k)*np.dot(am,bm))/np.sqrt(aa*bb)
    if not np.isfinite(scores).any(): return None
    k = int(np.argmax(scores))
    near = np.flatnonzero(scores >= scores[k]-.002)
    return {'lag_ms':round(k*step*1000,1),'corr':round(float(scores[k]),4),'peak_width_ms':round(float((near[-1]-near[0])*step*1000),1),'boundary':bool(k in (0,len(scores)-1))}


def lag_segment(seg, vision, gain, step, lowpass, max_lag):
    t0,t1 = float(seg.t_mono_s.iloc[0]),float(seg.t_mono_s.iloc[-1])
    out = {'duration_s':round(t1-t0,2),'status':'SKIPPED'}
    if t1-t0<3: return {**out,'reason':'Segment shorter than 3 seconds'}
    cols = ['hand_x_m','hand_y_m','hand_z_m','raw_target_x_m','raw_target_y_m','raw_target_z_m','vision_mp_timestamp_ms']
    if not set(cols).issubset(seg.columns): return {**out,'reason':'Missing hand/target/MediaPipe columns'}
    cal = seg.dropna(subset=cols).drop_duplicates('vision_mp_timestamp_ms')
    if len(cal)<25: return {**out,'reason':'Not enough hand-to-target calibration pairs'}
    hand = cal[[f'hand_{a}_m' for a in 'xyz']].to_numpy(dtype=float)
    target = cal[[f'raw_target_{a}_m' for a in 'xyz']].to_numpy(dtype=float)
    keep = np.linalg.norm(target-target[0],axis=1)<.065
    hand,target = hand[keep],target[keep]
    if len(hand)<25 or np.linalg.norm(np.ptp(target,axis=0))<.008: return {**out,'reason':'Insufficient unsaturated motion'}
    u,_,vt = np.linalg.svd((hand-hand.mean(0)).T @ (target-target.mean(0)))
    rot = u @ np.diag([1,1,np.linalg.det(u@vt)]) @ vt
    fitted = gain*(hand-hand.mean(0))@rot+target.mean(0)
    out['mapping_rmse_mm'] = round(float(np.sqrt(np.mean(np.sum((fitted-target)**2,axis=1)))*1000),3)
    if out['mapping_rmse_mm']>1: return {**out,'reason':'Coordinate mapping mismatch; verify gain and clipping'}
    vis = vision[(vision.t_frame>=t0)&(vision.t_frame<=t1)].dropna(subset=['t_frame','raw_x','raw_y','raw_z']).sort_values('t_frame').drop_duplicates('t_frame')
    if len(vis)<35: return {**out,'reason':'Insufficient raw hand frames'}
    tv = vis.t_frame.to_numpy(dtype=float)
    p_raw = gain*vis[[f'raw_{a}' for a in 'xyz']].to_numpy(dtype=float)@rot
    ta = seg.t_mono_s.to_numpy(dtype=float)
    actual_pos = seg[[f'actual_{a}_m' for a in 'xyz']].to_numpy(dtype=float)
    grid = np.arange(max(t0+.2,tv[0]+.03),min(t1-.2,tv[-1]-.03),step)
    if len(grid)<250 or np.linalg.norm(np.ptp(p_raw,axis=0))<.008: return {**out,'reason':'Insufficient shared time or hand motion'}
    raw,actual = interp3(tv,p_raw,grid),interp3(ta,actual_pos,grid)
    if lowpass>0:
        sos = butter(2,lowpass,fs=1/step,output='sos')
        raw,actual = sosfiltfilt(sos,raw,axis=0),sosfiltfilt(sos,actual,axis=0)
    base = ncc_lag(raw,actual,step,max_lag)
    if base is None: return {**out,'reason':'Undefined cross-correlation'}
    # Test estimator consistency with an artificial +100 ms delay, in analysis only.
    delayed_actual = interp3(grid+.1,actual,grid)
    delayed = ncc_lag(raw,delayed_actual,step,max_lag)
    recovered = None if delayed is None else round(delayed['lag_ms']-base['lag_ms'],1)
    out.update(base)
    out.update({'frames':len(vis),'max_frame_gap_ms':round(float(np.max(np.diff(tv))*1000),1),'injected_100ms_recovers_ms':recovered})
    ok = base['corr']>=.85 and not base['boundary'] and recovered is not None and abs(recovered-100)<=30
    out['status'] = 'ESTIMATE' if ok and base['peak_width_ms']<120 and out['max_frame_gap_ms']<250 else 'LOW_CONFIDENCE'
    return out


def analyze_raw_motion_lag(egm, vision, gain=1.5, step_ms=10, lowpass_hz=3, max_lag_ms=1000):
    """Return diagnostic dictionary only; do not write files."""
    if vision is None or vision.empty: return {'status':'NOT MEASURED','reason':'No vision log','segments':[]}
    v = vision.copy()
    if 'frame_received_mono_s' in v: v['t_frame'] = pd.to_numeric(v.frame_received_mono_s,errors='coerce')
    else: v['t_frame'] = np.nan
    timestamp_source = 'frame_received_mono_s' if v.t_frame.notna().any() else 'mp_submit_mono_s (proxy)'
    if 'mp_submit_mono_s' in v: v['t_frame'] = v.t_frame.fillna(pd.to_numeric(v.mp_submit_mono_s,errors='coerce'))
    if not v.t_frame.notna().any(): return {'status':'NOT MEASURED','reason':'Missing PC-monotonic vision timestamps','segments':[]}
    required = {'armed','clutch_active','reason','t_mono_s'}
    if not required.issubset(egm.columns): return {'status':'NOT MEASURED','reason':'Missing EGM active-state columns','segments':[]}
    active = egm.armed.eq(1) & egm.clutch_active.eq(1) & egm.reason.eq('ACTIVE: DIRECT EGM')
    blocks = active.ne(active.shift(fill_value=False)).cumsum()
    results = [lag_segment(seg,v,gain,step_ms/1000,lowpass_hz,max_lag_ms/1000) for _,seg in egm[active].groupby(blocks[active])]
    accepted = [r['lag_ms'] for r in results if r['status']=='ESTIMATE']
    candidates = [r['lag_ms'] for r in results if 'lag_ms' in r]
    # Without a true frame-receipt timestamp, this is preliminary even if correlation is high.
    status = 'ESTIMATED' if accepted and timestamp_source == 'frame_received_mono_s' else ('PRELIMINARY' if candidates else 'NOT MEASURED')
    return {'status':status,
            'accepted_mean_ms':round(float(np.mean(accepted)),1) if accepted else None,
            'candidate_mean_ms':round(float(np.mean(candidates)),1) if candidates else None,
            'n_accepted':len(accepted),'n_candidates':len(candidates),'timestamp_source':timestamp_source,
            'segments':results,'settings':{'gain':gain,'step_ms':step_ms,'zero_phase_lowpass_hz':lowpass_hz,'max_lag_ms':max_lag_ms},
            'note':'Estimated effective motion lag; not direct exposure-to-actuation latency.'}


def analyze_timing(egm, vision, camera, lag):
    """Return one four-metric profiling table; do not write files."""
    empty = pd.Series(dtype=float)
    cam = camera['frame_interval_ms'] if camera is not None and 'frame_interval_ms' in camera else empty
    if vision is not None and 'vision_processing_ms' in vision:
        vact = vision[vision.teleop_active.eq(1)] if 'teleop_active' in vision else vision
        vis = vact['vision_processing_ms']
    else: vis = empty
    if 'egm_packet_process_ms' in egm:
        eact = egm[egm.armed.eq(1) & egm.clutch_active.eq(1)] if 'clutch_active' in egm else egm[egm.armed.eq(1)]
        packet = eact['egm_packet_process_ms']
    else: packet = empty
    lag_mean = lag.get('accepted_mean_ms') if lag.get('accepted_mean_ms') is not None else lag.get('candidate_mean_ms')
    motion = {'n':lag.get('n_accepted',0) if lag.get('n_accepted',0) else lag.get('n_candidates',0), 'mean_ms':lag_mean, 'std_ms':None, 'status':lag.get('status','NOT MEASURED')}
    metrics = {'camera_frame_interval_ms':timing_stats(cam),'vision_processing_ms':timing_stats(vis),
               'egm_python_processing_ms':timing_stats(packet),'raw_hand_to_tcp_motion_lag_ms':motion}
    frame_mean = metrics['camera_frame_interval_ms']['mean_ms']
    return {'metrics':metrics,'camera_delivery_fps':round(1000/frame_mean,2) if frame_mean and frame_mean>0 else None,
            'note':'Processing times are not additive; motion lag is xcorr-derived and may be low confidence.'}


def analyze_session(csv_file, vision_file=None, out_dir='figs/direct_egm', make_plots=True, gain=1.5):
    path = Path(csv_file)
    egm = pd.read_csv(path)
    required = {'t_mono_s','armed','event'} | {f'{prefix}_{axis}_m' for prefix in ('actual','ref','raw_target') for axis in 'xyz'}
    if not required.issubset(egm.columns): raise ValueError(f'Incomplete EGM telemetry: {sorted(required-set(egm.columns))}')
    if egm.empty: print('[EGM EVALUATION] Empty EGM log'); return None
    for col in egm.columns:
        if col not in ('event','reason','rotation_status','selected_tool_axis'): egm[col] = pd.to_numeric(egm[col],errors='coerce')
    egm = egm.sort_values('t_mono_s').reset_index(drop=True)
    active = egm[egm.armed.eq(1)].copy()
    continuous = egm.armed.eq(1) & egm.armed.shift(1).eq(1) & egm.event.fillna('').eq('') & egm.event.shift(1).fillna('').eq('')
    if 'ref_speed_mm_s' in egm: egm.loc[~continuous,'ref_speed_mm_s'] = np.nan
    if 'command_speed_mm_s' in egm: egm.loc[egm.armed.ne(1),'command_speed_mm_s'] = np.nan
    metrics = ['perception_ms','vision_age_ms','egm_rx_interval_ms','egm_packet_process_ms','target_ref_gap_mm','ref_follow_error_mm',
               'raw_target_error_mm','actual_speed_mm_s','ref_speed_mm_s','command_speed_mm_s']
    report = {'source':str(path),'samples':len(egm),'active_samples':len(active),
              'duration_s':round(float(egm.t_mono_s.iloc[-1]-egm.t_mono_s.iloc[0]),3),
              'active_duration_s':float(np.maximum(0,active.t_mono_s.diff().where(active.index.to_series().diff()==1,0)).sum()),
              'all':{},'active':{},'rmse_active_mm':{},'release_events':[]}
    for label,data in [('all',egm),('active',active)]:
        for name in metrics:
            if name in data: report[label][name] = summarize(data[name])
    for name in ['raw_target_error_mm','target_ref_gap_mm','ref_follow_error_mm']:
        report['rmse_active_mm'][name] = rmse(active[name]) if name in active else None
    for axis in 'xyz':
        for prefix,label in [('raw_target','raw_actual'),('ref','ref_actual')]:
            report['rmse_active_mm'][f'{label}_{axis}'] = rmse((active[f'{prefix}_{axis}_m']-active[f'actual_{axis}_m'])*1000)
    # Extra rotational diagnostics in the SAME summary files; older XYZ-only
    # sessions remain fully readable (all rotation fields are optional).
    rot_fields = ['angular_target_error_deg','angular_ref_follow_error_deg','angular_ref_speed_deg_s']
    if all(col in active.columns for col in rot_fields):
        moving = active[active.rot_cmd.ne(0)] if 'rot_cmd' in active else active.iloc[0:0]
        blocked = (moving.rotation_status.astype(str).str.startswith('BLOCKED').sum()
                   if 'rotation_status' in moving else 0)
        report['rotation'] = {
            'gesture_samples':int(len(moving)), 'blocked_samples':int(blocked),
            'selected_tool_axis_samples':({str(k):int(v) for k,v in
                                     active.selected_tool_axis.dropna().value_counts().items()}
                                     if 'selected_tool_axis' in active else {}),
            'active':{col:summarize(active[col]) for col in rot_fields},
            'rmse_ref_follow_deg':rmse(active.angular_ref_follow_error_deg),
        }
    releases = egm.index[egm.event.eq('RELEASE')]
    for idx in releases:
        t0 = float(egm.at[idx,'t_mono_s'])
        window = egm[(egm.t_mono_s>=t0)&(egm.t_mono_s<=t0+.5)]
        if window.empty: continue
        pos = window[[f'actual_{a}_m' for a in 'xyz']].to_numpy(dtype=float)
        d = np.linalg.norm(pos-pos[0],axis=1)*1000
        report['release_events'].append({'t_s':round(t0,3),'net_displacement_500ms_mm':round(float(d[-1]),3),
            'max_displacement_500ms_mm':round(float(np.max(d)),3),
            'path_length_500ms_mm':round(float(np.linalg.norm(np.diff(pos,axis=0),axis=1).sum()*1000),3),
            'coverage_ms':round(float((window.t_mono_s.iloc[-1]-t0)*1000),1)})
    vision_path = Path(vision_file) if vision_file else path.with_name(path.stem.removesuffix('_direct_met')+'_direct_vision.csv')
    camera_path = path.with_name(path.stem.removesuffix('_direct_met')+'_camera_timing.csv')
    vision = pd.read_csv(vision_path) if vision_path.is_file() else None
    camera = pd.read_csv(camera_path) if camera_path.is_file() else None
    if vision is not None and not vision.empty:
        valid = vision[[f'filt_{a}' for a in 'xyz']].notna().all(axis=1)
        t = pd.to_numeric(vision.frame_timestamp_s,errors='coerce').to_numpy(dtype=float)
        diff = np.diff(t)
        diff = diff[np.isfinite(diff)&(diff>.001)&(diff<.5)]
        report['vision'] = {'file':str(vision_path),'frames':len(vision),'valid_hand_frames':int(valid.sum()),
                            'valid_fraction':float(valid.mean()),'frame_interval_ms':summarize(pd.Series(diff*1000)),
                            'frame_rate_median_hz':float(1/np.median(diff)) if len(diff) else None}
    lag = analyze_raw_motion_lag(egm,vision,gain=gain)
    report['raw_hand_motion_lag'] = lag
    report['timing'] = analyze_timing(egm,vision,camera,lag)
    report['missing_input_files'] = [str(p) for p in [vision_path,camera_path] if not p.is_file()]
    if 'dropped_rows' in egm and egm.dropped_rows.notna().any(): report['dropped_rows_last'] = int(egm.dropped_rows.dropna().iloc[-1])
    out = Path(out_dir)
    out.mkdir(parents=True,exist_ok=True)
    basename = path.stem.removesuffix('_direct_met')+'_direct'
    txt_path,json_path = out/f'{basename}_summary.txt',out/f'{basename}_summary.json'
    lines = [f'DIRECT EGM EVALUATION: {path}',f'Samples={len(egm)} active={len(active)} duration={report["duration_s"]:.2f}s']
    lines += ['\n[TIMING / PROFILING]','Metric                            Mean (ms)     Std (ms)       N','-'*66]
    table = [('camera_frame_interval_ms','Camera frame interval'),('vision_processing_ms','Vision processing time'),
             ('egm_python_processing_ms','EGM Python processing'),('raw_hand_to_tcp_motion_lag_ms','Raw hand -> TCP motion lag')]
    for key,label in table:
        item = report['timing']['metrics'][key]
        mean = 'N/A' if item['mean_ms'] is None else f'{item["mean_ms"]:.2f}'
        std = 'N/A' if item['std_ms'] is None else f'{item["std_ms"]:.2f}'
        if 'status' in item: mean += '*' if item['status']=='PRELIMINARY' else (' [LOW CONF]' if item['status']=='NOT MEASURED' and item['mean_ms'] is not None else '')
        lines.append(f'{label:30s} {mean:>12s} {std:>12s} {item["n"]:>7d}')
    fps = report['timing']['camera_delivery_fps']
    lines.append(f'Effective camera delivery rate: {fps if fps is not None else "N/A"} FPS')
    lines.append('NOTE: Raw-hand motion lag is an xcorr estimate (not true exposure-to-robot latency); * means preliminary.')
    lines.append('NOTE: Processing times are not additive. EGM Python time excludes controller response.')
    lines.append('\n[RAW HAND MOTION LAG — DIAGNOSTICS]')
    lines.append(f'Status={lag["status"]}; timestamp={lag.get("timestamp_source")}; accepted={lag.get("n_accepted",0)}')
    for i,item in enumerate(lag.get('segments',[]),1):
        lines.append(f'Segment {i}: lag={item.get("lag_ms")} ms corr={item.get("corr")} peak_width={item.get("peak_width_ms")} ms injection={item.get("injected_100ms_recovers_ms")} ms status={item["status"]}')
    lines.append('\n[ACTIVE RMSE, mm]')
    for key,value in report['rmse_active_mm'].items(): lines.append(f'{key}: {value:.3f}' if value is not None else f'{key}: N/A')
    if 'rotation' in report:
        rr = report['rotation']
        lines.append('\n[ROTATION — EGM POSE]')
        lines.append(f'Gesture-active samples: {rr["gesture_samples"]}; blocked: {rr["blocked_samples"]}; tool axis samples: {rr["selected_tool_axis_samples"]}')
        for key,metric in rr['active'].items():
            lines.append(f'{key}: mean={metric["mean"]:.3f} p95={metric["p95"]:.3f} max={metric["max"]:.3f}' if metric['n'] else f'{key}: N/A')
        lines.append('NOTE: Rotation commands use the current TCP-local X/Y/Z frame; ABB EGM Pose determines joint motion.')
    lines.append(f'\n[SPACE RELEASE] {len(report["release_events"])} events')
    for item in report['release_events']:
        lines.append(f't={item["t_s"]:.3f}, net={item["net_displacement_500ms_mm"]:.2f} mm, max={item["max_displacement_500ms_mm"]:.2f} mm, path={item["path_length_500ms_mm"]:.2f} mm')
    if report['missing_input_files']: lines.append('Missing input CSVs: '+', '.join(report['missing_input_files']))
    txt_path.write_text('\n'.join(lines)+'\n',encoding='utf-8')
    json_path.write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
    print('\n'.join(lines))
    print('[EGM EVALUATION] Saved:',txt_path,'and',json_path)
    if make_plots:
        try:
            import matplotlib.pyplot as plt
            t = egm.t_mono_s.to_numpy(dtype=float)-egm.t_mono_s.iloc[0]
            fig,axes = plt.subplots(3,1,figsize=(11,8),sharex=True)
            for axis,ax in zip('xyz',axes):
                for prefix,label in [('raw_target','Mapped target'),('ref','EGM reference'),('actual','Actual TCP')]:
                    ax.plot(t,egm[f'{prefix}_{axis}_m']*1000,label=label,linewidth=1)
                ax.set_ylabel(axis.upper()+' (mm)'); ax.grid(True,alpha=.3)
            axes[0].legend(ncol=3,loc='best',fontsize=9)
            axes[-1].set_xlabel('Elapsed PC time (s)')
            fig.suptitle('Mapped target / EGM reference / actual TCP')
            fig.tight_layout(); fig.savefig(out/f'{basename}_tracking.png',dpi=145); plt.close(fig)
            fig,ax = plt.subplots(figsize=(11,4.2))
            for key,label in [('target_ref_gap_mm','Target - reference (limiter)'),('ref_follow_error_mm','Reference - actual'),('raw_target_error_mm','Target - actual (total)')]:
                if key in egm: ax.plot(t,egm[key],label=label,linewidth=1)
            for idx in releases: ax.axvline(float(egm.at[idx,'t_mono_s']-egm.t_mono_s.iloc[0]),alpha=.20,linestyle='--')
            ax.set(xlabel='Elapsed PC time (s)',ylabel='Distance (mm)',title='Tracking errors (dashed = SPACE release)')
            ax.grid(True,alpha=.3); ax.legend(fontsize=9)
            fig.tight_layout(); fig.savefig(out/f'{basename}_errors.png',dpi=145); plt.close(fig)
        except ImportError:
            print('[EGM EVALUATION] matplotlib unavailable, skipped plots')
    return report


def main():
    ap = argparse.ArgumentParser(description='Single Direct EGM analyzer')
    ap.add_argument('csv_file')
    ap.add_argument('--vision-file',default=None)
    ap.add_argument('--out-dir',default='figs/direct_egm')
    ap.add_argument('--gain',type=float,default=1.5)
    ap.add_argument('--no-plots',action='store_true')
    cfg = ap.parse_args()
    analyze_session(cfg.csv_file,cfg.vision_file,cfg.out_dir,not cfg.no_plots,gain=cfg.gain)


if __name__=='__main__': main()
