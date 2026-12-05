"""Analyze RobotStudio VC constant-X EGM probe log; no network access.

Usage:
  python tools/analyze_egm_constant_probe.py logs/VC_CONST_X_YYYYMMDD_HHMMSS.csv
"""
import argparse
import csv
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from scipy.signal import savgol_filter


def numeric(rows, key):
    return np.array([float(r[key]) if r.get(key) not in ('', None) else np.nan for r in rows], dtype=float)


def pct(x, q):
    x=np.asarray(x,dtype=float)
    x=x[np.isfinite(x)]
    return float(np.percentile(x,q)) if len(x) else float('nan')


def velocity(t, position, window=41):
    """Diagnostic speed estimated from pose; NOT servo velocity feedback.

    Different contiguous finite ABB-clock segments are treated separately;
    missing ABB Planned samples during startup must not blank the whole curve.
    """
    result=np.full_like(t,np.nan)
    if len(t)<8:
        return result
    valid=np.isfinite(t)&np.isfinite(position)
    good=np.flatnonzero(valid)
    if len(good)<8:
        return result
    cut=np.r_[0,np.flatnonzero((np.diff(good)!=1)|
                             (np.diff(t[good])<=0)|
                             (np.diff(t[good])>0.041))+1,len(good)]
    for a,b in zip(cut[:-1],cut[1:]):
        ids=good[a:b]
        n=len(ids)
        if n<7: continue
        w=min(window,n if n%2 else n-1)
        if w<7: continue
        smooth=savgol_filter(position[ids], w, 3, mode='interp')
        result[ids]=np.gradient(smooth,t[ids])
    return result


def analyze(path):
    with path.open(newline='',encoding='utf-8') as f:
        rows=list(csv.DictReader(f))
    if not rows or 'abb_header_tm_ms' not in rows[0]:
        raise SystemExit('Requires a LIVE VC_CONST_X CSV (not --simulate CSV).')
    abb=numeric(rows,'abb_header_tm_ms')
    valid=np.isfinite(abb)
    if valid.sum()<100: raise SystemExit('No valid ABB header timestamps.')
    # Align with header.tm and unwrap uint32 for a single continuous controller session.
    abst=abb.copy()
    for i in range(1,len(abb)):
        if np.isfinite(abb[i]) and np.isfinite(abb[i-1]):
            jump=abb[i]-abb[i-1]
            if jump<-1e9: abst[i:]+=2**32
    t=(abst-abst[np.isfinite(abst)][0])/1000.
    ref=numeric(rows,'ref_x_mm')
    actual=numeric(rows,'actual_x_mm')
    planned=numeric(rows,'abb_planned_x_mm')
    ref_velocity=numeric(rows,'command_v_x_mm_s')
    dv_ref=velocity(t,ref)
    dv_plan=velocity(t,planned)
    dv_actual=velocity(t,actual)
    phase=np.array([r.get('phase','') for r in rows])
    stage=np.array([r.get('stage','') for r in rows])
    plateau=np.char.find(phase.astype(str),'PLATEAU')>=0
    plateau &= (stage=='MOVING')
    # Exclude the first/last 80ms of each plateau to avoid SG boundary bleed.
    for flag in np.unique(phase[plateau]):
        indices=np.flatnonzero(phase==flag)
        if len(indices):
            groupbreak=np.r_[0,np.flatnonzero(np.diff(indices)>1)+1,len(indices)]
            for a,b in zip(groupbreak[:-1],groupbreak[1:]):
                ids=indices[a:b]
                if len(ids)<12: continue
                plateau[ids[(t[ids]-t[ids[0]]<.08)|(t[ids[-1]]-t[ids]<.08)]]=False
    sign=np.sign(ref_velocity)
    sign=np.where(sign==0,1.,sign)
    commanded=np.abs(ref_velocity[plateau])
    planned_signed=(dv_plan*sign)[plateau]
    actual_signed=(dv_actual*sign)[plateau]
    ref_signed=(dv_ref*sign)[plateau]
    rx=numeric(rows,'rx_interval_ms')
    tx=numeric(rows,'tx_interval_ms')
    pr=numeric(rows,'python_processing_ms')
    abb_dt=numeric(rows,'abb_dt_ms')
    host_t=numeric(rows,'t_rx_mono_s')
    in_motion = (stage=='MOVING')
    moving_idx=np.flatnonzero(in_motion & np.isfinite(host_t) & np.isfinite(t))
    rate_factor=((t[moving_idx[-1]]-t[moving_idx[0]]) /
                 (host_t[moving_idx[-1]]-host_t[moving_idx[0]])) if len(moving_idx)>1 and host_t[moving_idx[-1]]>host_t[moving_idx[0]] else float('nan')
    summary=[
        f'FILE: {path}',
        f'Samples total: {len(rows)}, plateau interior samples: {plateau.sum()}',
        'Velocities of ABB Planned/Actual are DERIVED from Cartesian position,',
        'using 41-sample Savitzky-Golay position smoothing then gradient.',
        'ABB Planned timestamps may be ahead of Actual timestamps; sample curves are NOT time-aligned to remove that horizon.',
        '',
        f'Constant plateau command P10/P50/P90: {pct(commanded,10):.1f} / {pct(commanded,50):.1f} / {pct(commanded,90):.1f} mm/s',
        f'Python ref DERIVED speed P10/P50/P90: {pct(ref_signed,10):.1f} / {pct(ref_signed,50):.1f} / {pct(ref_signed,90):.1f} mm/s',
        f'ABB Planned DERIVED speed P10/P50/P90: {pct(planned_signed,10):.1f} / {pct(planned_signed,50):.1f} / {pct(planned_signed,90):.1f} mm/s',
        f'ABB Actual DERIVED speed P10/P50/P90: {pct(actual_signed,10):.1f} / {pct(actual_signed,50):.1f} / {pct(actual_signed,90):.1f} mm/s',
        f'Actual speed P90-P10: {pct(actual_signed,90)-pct(actual_signed,10):.1f} mm/s',
        '',
        f'VC execution factor (ABB time / PC time, moving): {rate_factor:.3f}x',
        f'EGM recv gaps PC P50/P95/max (moving): {pct(rx[in_motion],50):.2f} / {pct(rx[in_motion],95):.2f} / {pct(rx[in_motion],100):.2f} ms',
        f'EGM send gaps PC P50/P95/max (moving): {pct(tx[in_motion],50):.2f} / {pct(tx[in_motion],95):.2f} / {pct(tx[in_motion],100):.2f} ms',
        f'EGM send gaps > 15ms among moving: {np.nanmean(tx[in_motion]>15)*100:.1f}%',
        f'Python send-loop processing P50/P95/max (moving): {pct(pr[in_motion],50):.2f} / {pct(pr[in_motion],95):.2f} / {pct(pr[in_motion],100):.2f} ms',
        f'ABB controller dt P50/P95/max (moving): {pct(abb_dt[in_motion],50):.2f} / {pct(abb_dt[in_motion],95):.2f} / {pct(abb_dt[in_motion],100):.2f} ms',
        '',
        'Interpretation: variation with an identical deterministic reference supports',
        'investigating EGM transport/VC dynamics; it does NOT isolate which one causes it.'
    ]
    out=path.with_name(path.stem+'_analysis.txt')
    out.write_text('\n'.join(summary)+'\n',encoding='utf-8')
    fig,axes=plt.subplots(3,1,figsize=(13,10),sharex=True,constrained_layout=True)
    baseline=lambda arr: arr[np.flatnonzero(np.isfinite(arr))[0]] if np.isfinite(arr).any() else 0.
    axes[0].plot(t,ref-baseline(ref), label='Python sent reference X',lw=1.9)
    axes[0].plot(t,planned-baseline(planned),label='ABB planned X',lw=1.2,alpha=.8)
    axes[0].plot(t,actual-baseline(actual),label='ABB actual X',lw=1.4,alpha=.9)
    axes[0].set_ylabel('X displacement (mm)')
    axes[0].legend(loc='upper right')
    axes[0].grid(alpha=.22)
    axes[1].plot(t,ref_velocity, label='Commanded signed X speed',lw=2.1)
    axes[1].plot(t,dv_ref, label='Python reference speed (derived)',lw=1.2,alpha=.8)
    axes[1].plot(t,dv_plan,label='ABB planned speed (derived)',lw=1.3,alpha=.8)
    axes[1].plot(t,dv_actual,label='ABB actual speed (derived)',lw=1.3,alpha=.85)
    axes[1].set_ylabel('Signed velocity X (mm/s)')
    axes[1].legend(loc='upper right',ncol=2,fontsize=8)
    axes[1].grid(alpha=.22)
    axes[2].plot(t,rx,label='RX gap on PC',lw=.75,alpha=.7)
    axes[2].plot(t,tx,label='TX gap on PC',lw=.8,alpha=.7)
    axes[2].set_ylabel('PC gap (ms)')
    axes[2].set_xlabel('ABB header elapsed time (s)')
    axes[2].legend()
    axes[2].grid(alpha=.22)
    axes[2].set_ylim(0,max(45.,min(200.,pct(tx,99.8)*1.05)))
    fig.suptitle('VC constant-X reference diagnostic | ABB timestamps for X-axis')
    png=path.with_name(path.stem+'_diagnostic.png')
    fig.savefig(png,dpi=155)
    plt.close(fig)
    print('\n'.join(summary))
    print('Saved:',out, '\nSaved:',png)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('csv',type=Path)
    args=parser.parse_args()
    analyze(args.csv)

if __name__=='__main__':
    main()
