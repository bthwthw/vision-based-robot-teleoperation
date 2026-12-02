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
    for lag in range(0,int(max_lag_s/.02)+1):
        x=va[:len(va)-lag] if lag else va
        y=vb[lag:] if lag else vb
        if len(x)<15 or np.std(x)<1e-9 or np.std(y)<1e-9:continue
        corr=float(np.corrcoef(x,y)[0,1])
        if not np.isfinite(corr): continue
        if best is None or corr>best["corr"]:
            best={"lag_ms":round(lag*20.,1),"corr":round(corr,3),"axis":"XYZ"[axis]}
    return best


def analyze_session(csv_file, vision_file=None, out_dir="figs/direct_egm", make_plots=True):
    path=Path(csv_file)
    df=pd.read_csv(path)
    required=['t_mono_s','armed','event','actual_x_m','actual_y_m','actual_z_m',
              'ref_x_m','ref_y_m','ref_z_m','raw_target_x_m','raw_target_y_m','raw_target_z_m']
    missing=[c for c in required if c not in df.columns]
    if missing: raise ValueError(f"Incomplete EGM telemetry: {missing}")
    if df.empty:
        print('[EGM EVALUATION] EGM log is empty; nothing to analyze.')
        return None
    for c in df.columns:
        if c not in ('event','reason'):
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
            "all":{}, "active":{}, "rmse_active_mm":{}, "release_events":[], "apparent_motion_lag":[]}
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
    for idx in releases:
        t0=float(df.at[idx,'t_mono_s'])
        frame=df[(df.t_mono_s>=t0)&(df.t_mono_s<=t0+.5)]
        if not len(frame):continue
        pos=frame[[f'actual_{x}_m' for x in 'xyz']].to_numpy(dtype=float)
        displacement=np.linalg.norm(pos-pos[0],axis=1)*1000
        path_length=float(np.linalg.norm(np.diff(pos,axis=0),axis=1).sum()*1000)
        report['release_events'].append({"t_s":round(t0,3),
               "net_displacement_500ms_mm":round(float(displacement[-1]),3),
               "max_displacement_500ms_mm":round(float(np.max(displacement)),3),
               "path_length_500ms_mm":round(path_length,3),
               "coverage_ms":round(float(frame.t_mono_s.iloc[-1]-t0)*1000,1)})
    groups=(df.armed.ne(df.armed.shift())).cumsum()
    for _,seg in df[df.armed==1].groupby(groups):
        if len(seg)<60: continue
        lag=estimate_lag(seg.t_mono_s,
            seg[[f'raw_target_{x}_m' for x in 'xyz']],
            seg[[f'actual_{x}_m' for x in 'xyz']])
        if lag is not None and lag['corr']>=.25:
            report['apparent_motion_lag'].append({"samples":len(seg),**lag})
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
    out=Path(out_dir);out.mkdir(parents=True,exist_ok=True)
    basename=path.stem.removesuffix("_direct_met") + "_direct"
    json_path=out/f'{basename}_summary.json'
    txt_path=out/f'{basename}_summary.txt'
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
    lines.append('\n[ACTIVE RMSE, mm]')
    for k,v in report['rmse_active_mm'].items():
        lines.append(f'{k}: {v:.3f}' if v is not None else f'{k}: unavailable')
    lines.append(f'\n[SPACE release] {len(report["release_events"])} events; displacement window 500ms')
    for row in report['release_events']:
        lines.append(f't={row["t_s"]:.3f}, net={row["net_displacement_500ms_mm"]:.2f}mm path={row["path_length_500ms_mm"]:.2f}mm coverage={row["coverage_ms"]:.0f}ms')
    lines.append('\n[Apparent target-to-actual motion lag]')
    for row in report['apparent_motion_lag']:
        lines.append(f'{row["lag_ms"]:.0f} ms, corr={row["corr"]:.2f}, dominant axis={row["axis"]}')
    if not report['apparent_motion_lag']:lines.append('Insufficient distinct movement / correlation')
    if 'vision' in report:
        lines.append(f'\n[Vision] {report["vision"]["valid_hand_frames"]}/{report["vision"]["frames"]} valid frames')
    txt_path.write_text('\n'.join(lines)+'\n',encoding='utf-8')
    json_path.write_text(json.dumps(report,indent=2,ensure_ascii=False),encoding='utf-8')
    print('\n'.join(lines));print('[EGM EVALUATION] Summary:',txt_path)
    if make_plots:
        try:
            import matplotlib.pyplot as plt
            t=df.t_mono_s.to_numpy(float);t=t-t[0]
            # 1. One three-axis trajectory image, instead of three separate files.
            fig,axes=plt.subplots(3,1,figsize=(11,8),sharex=True)
            for axis,ax in zip('xyz',axes):
                for prefix,label in (("raw_target","Mapped target"),("ref","EGM reference"),("actual","Actual TCP")):
                    ax.plot(t,df[f'{prefix}_{axis}_m']*1000,label=label,linewidth=1)
                ax.set_ylabel(f'{axis.upper()} (mm)');ax.grid(True,alpha=.3)
            axes[0].legend(ncol=3,loc='best',fontsize=9)
            axes[-1].set_xlabel('Elapsed PC time (s)')
            fig.suptitle('Mapped target / EGM reference / actual TCP')
            fig.tight_layout();fig.savefig(out/f'{basename}_tracking.png',dpi=145);plt.close(fig)
            # 2. Diagnosis: Python limiter vs robot following error.
            fig,ax=plt.subplots(figsize=(11,4.2))
            for col,label in (("target_ref_gap_mm","Target - reference (limiter)"),
                              ("ref_follow_error_mm","Reference - actual"),
                              ("raw_target_error_mm","Target - actual (total)")):
                if col in df: ax.plot(t,df[col],label=label,linewidth=1)
            for i in releases:
                ax.axvline(float(df.at[i,'t_mono_s']-df.t_mono_s.iloc[0]),alpha=.20,linestyle='--')
            ax.set(xlabel='Elapsed PC time (s)',ylabel='Distance (mm)',title='Tracking errors (dashed = SPACE release)')
            ax.grid(True,alpha=.3);ax.legend(fontsize=9);fig.tight_layout()
            fig.savefig(out/f'{basename}_errors.png',dpi=145);plt.close(fig)
            print('[EGM EVALUATION] Saved 2 focused charts to',out)
        except ImportError:
            print('[EGM EVALUATION] matplotlib not installed; saved text/JSON only.')
    return report


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('csv_file')
    ap.add_argument('--vision-file',default=None)
    ap.add_argument('--out-dir',default='figs/direct_egm')
    ap.add_argument('--no-plots',action='store_true')
    args=ap.parse_args()
    analyze_session(args.csv_file,args.vision_file,args.out_dir,not args.no_plots)

if __name__=='__main__':main()
