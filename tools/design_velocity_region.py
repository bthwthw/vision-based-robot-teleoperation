#!/usr/bin/env python3
"""Problem 1: sampled kinematic velocity region, ABB IRB1200-5/0.9.
Offline calculation only. No CSV telemetry, hardware connection or motion commands.
No chosen V, W, design derating, acceleration, jerk or stopping times.
Edit CONFIG, or run --demo to see a clearly labeled synthetic example.
Requires numpy, scipy; matplotlib is optional for the plot.
"""
import argparse
import csv
import itertools
import json
import math
from pathlib import Path
import warnings
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from scipy.optimize import minimize_scalar

# .venv/Scripts/python.exe tools/design_velocity_region.py --config tools/velocity_task_config.json --task
# .venv/Scripts/python.exe tools/design_velocity_region.py --config tools/velocity_task_config.json --task --probe
CONFIG = dict(
    tradeoff=None,
    zone_grids={},
    measured={}, zones={}, paths=[], path_intervals=100, candidates=[], probe_angles_deg=[],
    angular_mode='any_direction',
    workspace_xyz_mm=None,      # [[xmin,xmax],[ymin,ymax],[zmin,zmax]] in Base
    orientation_mode=None,      # 'home_local_xyz' or 'absolute_rpy_xyz'
    # R = R_home @ Rz(dz) @ Ry(dy) @ Rx(dx), or absolute Rz @ Ry @ Rx.
    orientation_xyz_deg=None,   # [[rxmin,rxmax],[rymin,rymax],[rzmin,rzmax]]
    xyz_samples=None,           # [nx,ny,nz], >=2 on every nonzero interval
    orientation_samples=None,   # [nrx,nry,nrz]
    supply_phases=1,            # 1 or 3; select actual supply per ABB p.60
    ik_policy=None,             # 'home_branch' or 'all_branches'
    # Optional actual controller joint ranges; None uses stated existing limits.
    joint_limits_deg=None,      # [[min,max], ...] for J1..J6
)

# DEMO only: synthetic region, NOT measured or approved for motion.
DEMO=dict(workspace_xyz_mm=[[421.843,461.843],[-0.4431,39.5569],[222.052,262.052]],
          orientation_mode='home_local_xyz', orientation_xyz_deg=[[-5,5]]*3,
          xyz_samples=[3]*3, orientation_samples=[3]*3, supply_phases=1,
          ik_policy='home_branch')
# ==================== KNOWN ROBOT DATA ====================
HOME_Q_DEG=np.array([1.01033,5.51008,24.737,1.57038,58.8404,-0.826919])
HOME_TCP_MM=np.array([441.843,19.5569,242.052])
HOME_Q_WXYZ=np.array([.00794363,-.00903417,.999858,.0117955])
TOOL_NAME="teleVaccum"
TOOL_OFFSET_MM=np.array([18.2853,2.10624,330.])
TOOL_Q_WXYZ=np.array([1.,0.,0.,0.])
# Standard DH, m/rad. Nominal geometry checked against supplied home pose.
# Source: ROS-Industrial abb_irb1200_support/urdf/irb1200_5_90_macro.xacro
# https://github.com/ros-industrial/abb/blob/45f4769d826cf3ac62a65495f2db67b78b0c81df/abb_irb1200_support/urdf/irb1200_5_90_macro.xacro
D=np.array([.3991,0,0,.451,0,.082]); A=np.array([0,.448,.042,0,0,0])
ALPHA=np.deg2rad([-90,0,-90,90,-90,0]); OFFSET=np.deg2rad([0,-90,0,0,0,180])
# J6 +/-360 deg is the existing teleoperation software limit, not ABB nominal +/-400.
# Confirm configured joint limits. Optional overrides in CONFIG.
QMIN=np.deg2rad([-170,-100,-200,-270,-130,-360])
QMAX=np.deg2rad([170,130,70,270,130,360])
SPEED_DEG_S={1:np.array([288,240,297,376,399,600]),3:np.array([288,240,297,400,405,600])}
TOOL_R=Rotation.from_quat(TOOL_Q_WXYZ[[1,2,3,0]]).as_matrix()
HOME=np.deg2rad(HOME_Q_DEG)

def dh(t,d,a,alpha):
    c,s=np.cos(t),np.sin(t); C,S=np.cos(alpha),np.sin(alpha)
    return np.array([[c,-s*C,s*S,a*c],[s,c*C,-c*S,a*s],[0,S,C,d],[0,0,0,1.]])

def chain(q,n=6):
    T=np.eye(4)
    for i in range(n): T=T@dh(q[i]+OFFSET[i],D[i],A[i],ALPHA[i])
    return T

def fk_jac(q):
    # Same DH transforms as dh()/chain(); batch trigonometry and avoid repeated
    # np.cross dispatch because the shared model is also used at EGM rate.
    c,s=np.cos(q+OFFSET),np.sin(q+OFFSET); C,S=np.cos(ALPHA),np.sin(ALPHA)
    M=np.zeros((6,4,4))
    M[:,0,0]=c; M[:,0,1]=-s*C; M[:,0,2]=s*S; M[:,0,3]=A*c
    M[:,1,0]=s; M[:,1,1]=c*C; M[:,1,2]=-c*S; M[:,1,3]=A*s
    M[:,2,1]=S; M[:,2,2]=C; M[:,2,3]=D; M[:,3,3]=1.
    T=np.eye(4); o=np.empty((6,3)); z=np.empty((6,3))
    for i in range(6):
        o[i]=T[:3,3]; z[i]=T[:3,2]; T=T@M[i]
    R=T[:3,:3]@TOOL_R
    p=T[:3,3]+T[:3,:3]@(TOOL_OFFSET_MM/1000)
    d=p-o; J=np.empty((6,6))
    J[0]=z[:,1]*d[:,2]-z[:,2]*d[:,1]
    J[1]=z[:,2]*d[:,0]-z[:,0]*d[:,2]
    J[2]=z[:,0]*d[:,1]-z[:,1]*d[:,0]
    J[3:]=z.T
    return p,R,J

def branch_of(q):
    # wrist center from frame 4, before d6 and tool.
    wc=chain(q,4)[:3,3]
    radial=wc[0]*np.cos(q[0])+wc[1]*np.sin(q[0])
    beta=np.arctan2(D[3],A[2])
    return (int(np.sign(radial)),int(np.sign(np.sin(q[2]+beta))),int(np.sign(np.sin(q[4]))))

def wraps(x,lo,hi):
    return [x+2*np.pi*k for k in range(math.ceil((lo-x-1e-10)/(2*np.pi)),math.floor((hi-x+1e-10)/(2*np.pi))+1)]

def ik(p,R,lo,hi):
    """Analytical spherical-wrist IK, all discrete branches within joint box.
    Singular shoulder/wrist solutions have a continuum; explicitly flagged,
    not replaced by a fabricated inverse. FK validates every returned branch.
    """
    R6=R@TOOL_R.T
    flange=p-R6@(TOOL_OFFSET_MM/1000)
    wc=flange-D[5]*R6[:,2]
    rho=np.hypot(wc[0],wc[1]); h=wc[2]-D[0]
    if rho<1e-9: return [],True
    L=np.hypot(A[2],D[3]); beta=np.arctan2(D[3],A[2]); sols=[]; singular=False
    for shoulder in (1,-1):
        q1=np.arctan2(wc[1],wc[0])+(0 if shoulder==1 else np.pi)
        x=shoulder*rho; y=-h
        c=(x*x+y*y-A[1]**2-L**2)/(2*A[1]*L)
        if abs(c)>1+1e-10: continue
        c=np.clip(c,-1,1)
        for elbow in (1,-1):
            phi=elbow*np.arccos(c)
            if abs(np.sin(phi))<1e-8: singular=True; continue
            q2=np.arctan2(y,x)-np.arctan2(L*np.sin(phi),A[1]+L*np.cos(phi))+np.pi/2
            q3=phi-beta
            R36=chain(np.array([q1,q2,q3,0,0,0]),3)[:3,:3].T@R6
            if np.hypot(R36[0,2],R36[1,2])<1e-8:
                singular=True; continue
            with warnings.catch_warnings():
                warnings.simplefilter('ignore')
                u,b,w=Rotation.from_matrix(R36).as_euler('ZYZ')
            for q4,q5,q6 in ((u,-b,w-np.pi),(u+np.pi,b,w)):
                opts=[wraps(a,l,h) for a,l,h in zip([q1,q2,q3,q4,q5,q6],lo,hi)]
                for qq in itertools.product(*opts):
                    q=np.array(qq); pp,rr,_=fk_jac(q)
                    if np.linalg.norm(pp-p)<1e-7 and Rotation.from_matrix(rr.T@R).magnitude()<1e-7:
                        if not any(np.linalg.norm(q-old)<1e-7 for old in sols): sols.append(q)
    return sols,singular

def coeff(q,c):
    _,r,j=fk_jac(q)
    # Normalize translation by nominal reach for numerical diagnostics only.
    jn=j.copy(); jn[:3]/=0.9
    s=np.linalg.svd(jn,compute_uv=False); sigma=float(s[-1])
    # Numerical rank test, NOT a chosen operating singularity margin.
    if sigma <= 6*np.finfo(float).eps*s[0]: return None,sigma
    try: b=np.linalg.solve(j,np.eye(6))
    except np.linalg.LinAlgError: return None,sigma
    kv=b[:,:3]*(180/np.pi/1000) # joint deg/s / TCP mm/s
    kw=b[:,3:]@r # joint deg/s / tool deg/s
    # Support of the union of three signed Tool-axis segments.
    order=np.inf if c.get('angular_mode')=='single_tool_axis' else 2
    return (np.linalg.norm(kv,axis=1),np.linalg.norm(kw,ord=order,axis=1)),sigma

def grid(bounds,counts):
    axes=[]
    for (l,h),n in zip(bounds,counts):
        if not np.isfinite([l,h]).all() or l>h or int(n)!=n or n<1 or (l<h and n<2):
            raise ValueError('Invalid grid: nonzero interval needs >=2 points, min <= max.')
        axes.append(np.linspace(l,h,int(n)) if h>l else np.array([l]))
    return list(itertools.product(*axes))


def validate(c):
    if c.get('angular_mode','any_direction') not in ('single_tool_axis','any_direction'):
        raise ValueError('Invalid angular_mode')
    required=['workspace_xyz_mm','orientation_mode','orientation_xyz_deg','xyz_samples','orientation_samples','supply_phases','ik_policy']
    missing=[x for x in required if c[x] is None]
    if missing: raise ValueError('Fill CONFIG first: '+', '.join(missing)+' (or run --demo)')
    if c['supply_phases'] not in (1,3): raise ValueError('supply_phases must be 1 or 3')
    if c['ik_policy'] not in ('home_branch','all_branches'): raise ValueError('Invalid IK policy')
    if c['orientation_mode'] not in ('home_local_xyz','absolute_rpy_xyz'): raise ValueError('Invalid orientation_mode')
    for name in ('workspace_xyz_mm','orientation_xyz_deg'):
        if np.asarray(c[name]).shape != (3,2): raise ValueError(name+' must be 3 x 2')
    for name in ('xyz_samples','orientation_samples'):
        if np.asarray(c[name]).shape != (3,): raise ValueError(name+' must have 3 entries')
    limits=np.column_stack((QMIN,QMAX)) if c['joint_limits_deg'] is None else np.deg2rad(np.asarray(c['joint_limits_deg'],float))
    if limits.shape!=(6,2) or not np.isfinite(limits).all() or np.any(limits[:,0]>=limits[:,1]): raise ValueError('Invalid joint limits')
    # Do not allow user-supplied ranges beyond the nominal ABB limits.
    nominal=np.deg2rad([[-170,170],[-100,130],[-200,70],[-270,270],[-130,130],[-400,400]])
    if np.any(limits[:,0]<nominal[:,0]-1e-12) or np.any(limits[:,1]>nominal[:,1]+1e-12): raise ValueError('Joint limits exceed nominal ABB range')
    return limits[:,0],limits[:,1]

def write_csv(path, header, rows):
    with path.open('w',newline='',encoding='utf-8') as f:
        w=csv.writer(f); w.writerow(header); w.writerows(rows)

def clip_polygon(poly,a,b):
    # Normalized coordinates X=V/Vpure, Y=W/Wpure; aX+bY<=1.
    if not poly: return []
    out=[]
    for p,q in zip(poly,poly[1:]+poly[:1]):
        fp=a*p[0]+b*p[1]-1; fq=a*q[0]+b*q[1]-1
        pin=fp<=1e-12; qin=fq<=1e-12
        if pin: out.append(p)
        if pin!=qin:
            t=fp/(fp-fq); out.append(tuple(np.asarray(p)+t*(np.asarray(q)-p)))
    return out

def task_samples(c,probe=False):
    """Named measured poses and ordered illustrative paths, in Base."""
    if c['ik_policy'] != 'home_branch' or c['orientation_mode'] != 'home_local_xyz':
        raise ValueError('Task mode requires home_branch and home_local_xyz')
    measured = c['measured']
    names = [name for group in c['zones'].values() for name in group]
    if not measured or sorted(names) != sorted(measured):
        raise ValueError('Assign every measured pose to exactly one zone')
    n = c['path_intervals']
    if not isinstance(n,int) or n < 2:
        raise ValueError('path_intervals must be an integer >= 2')
    offsets=np.asarray(c['probe_angles_deg'],float)
    if probe and (offsets.ndim!=1 or not offsets.size or not np.isfinite(offsets).all()):
        raise ValueError('Provide a finite list of probe_angles_deg')
    points = {}
    for zone, group in c['zones'].items():
        for name in group:
            p,wxyz,deg = (np.asarray(x,float) for x in measured[name])
            if (p.shape,wxyz.shape,deg.shape) != ((3,),(4,),(6,)) or not np.isfinite(np.r_[p,wxyz,deg]).all():
                raise ValueError(f'Invalid pose {name}')
            rot = Rotation.from_quat(wxyz[[1,2,3,0]])
            points[name] = p,rot,np.deg2rad(deg)
            yield name,zone,*points[name],False
            if probe:
                for axis in 'XYZ':
                    for angle in offsets:
                        delta=Rotation.from_euler(axis,angle,degrees=True)
                        yield f'{name}:Tool{axis}{angle:+g}',zone+' probe',p,rot*delta,None,False
    home_rot=Rotation.from_matrix(fk_jac(HOME)[1])
    for zone,spec in c['zone_grids'].items():
        if zone not in c['zones'] or set(spec)!={'workspace_xyz_mm','orientation_xyz_deg','xyz_samples','orientation_samples'}:
            raise ValueError(f'Expected four grid fields for a known zone: {zone}')
        validate({**c,**spec})
        positions=grid(spec['workspace_xyz_mm'],spec['xyz_samples'])
        orientations=grid(spec['orientation_xyz_deg'],spec['orientation_samples'])
        for j,(pos,angles) in enumerate(itertools.product(positions,orientations),1):
            rotation=home_rot*Rotation.from_euler('xyz',angles,degrees=True)
            yield f'{zone}#{j}',zone+' grid',np.asarray(pos),rotation,None,False
    for index,path in enumerate(c['paths'],1):
        if len(path)<2 or any(name not in points for name in path):
            raise ValueError(f'Invalid path {index}')
        for segment,(start,end) in enumerate(zip(path,path[1:])):
            p0,r0,q0 = points[start]
            p1,r1,q1 = points[end]
            interp = Slerp([0,1],Rotation.concatenate([r0,r1]))
            for j in range(0 if segment==0 else 1,n+1):
                t = j/n
                anchor = q0 if j==0 else q1 if j==n else None
                yield f'{start}-{end}@{j}/{n}',f'path{index}',p0+t*(p1-p0),interp(t),anchor,segment+j>0


def time_tradeoff(c, vertices, normalized_constraints):
    """Minimize worst joint speed use for each ideal motion-time budget."""
    spec=c['tradeoff']
    path_index=spec['path_index']
    if type(path_index) is not int or not 1<=path_index<=len(c['paths']):
        raise ValueError('tradeoff.path_index must identify a configured path (1-based)')
    budgets=np.asarray(spec['budgets_s'],float)
    selected=float(spec['selected_s'])
    if budgets.ndim!=1 or not budgets.size or not np.isfinite(budgets).all() or np.any(budgets<=0) or selected not in budgets:
        raise ValueError('Tradeoff budgets must be positive finite seconds and include selected_s')
    path=c['paths'][path_index-1]
    positions,quaternions,_=zip(*(c['measured'][name] for name in path))
    rotations=Rotation.from_quat(np.asarray(quaternions)[:,[1,2,3,0]])
    distances=np.linalg.norm(np.diff(positions,axis=0),axis=1)
    angles=np.degrees((rotations[:-1].inv()*rotations[1:]).magnitude())
    demands=np.column_stack((distances,angles))
    if not np.any(demands>0):
        raise ValueError('Tradeoff path must contain motion')

    def segment_times(pair):
        times=np.where(demands>0,np.inf,0.)
        np.divide(demands,pair,out=times,where=np.asarray(pair)>0)
        return times.max(axis=1)

    # A positive motion demand reaches its fastest time on the polygon boundary.
    # Along an edge, max of reciprocal affine speeds is convex.
    polygon=np.asarray(vertices)
    pairs=list(polygon)
    for start,end in zip(polygon,np.roll(polygon,-1,axis=0)):
        if np.any((start==0)&(end==0)&np.any(demands>0,axis=0)):
            continue
        result=minimize_scalar(lambda t: segment_times(start+t*(end-start)).sum(),
                               bounds=(0.,1.),method='bounded',options={'xatol':1e-12})
        if result.success:
            pairs.append(start+result.x*(end-start))
    # Prefer lower unused speed when multiple points attain the same time.
    best=min(pairs,key=lambda pair:(segment_times(pair).sum(),pair.sum()))
    fastest=float(segment_times(best).sum())
    if not np.isfinite(fastest):
        raise ValueError('No finite time on sampled polygon for selected path')

    def row(budget):
        # Homogeneity scales the solution and its joint usage by the same factor.
        pair=best*(fastest/budget)
        peak=float(np.max(normalized_constraints@pair))
        return dict(time_s=float(budget),V_mm_s=float(pair[0]),W_deg_s=float(pair[1]),
                    peak_ratio=peak,within_samples=peak<=1+1e-9,
                    segment_times_s=segment_times(pair).tolist())

    return dict(path=path,scope='Ideal motion time on sampled kinematic constraints',
                segments=[dict(start=s,end=e,distance_mm=float(d),rotation_deg=float(a))
                          for s,e,d,a in zip(path,path[1:],distances,angles)],
                fastest=row(fastest),selected=row(selected),rows=[row(t) for t in sorted(set(budgets))])


def solve(c,out,demo=False,task=False,details=False,probe=False):
    lo,hi=validate(c)
    out.mkdir(parents=True,exist_ok=True)
    hp,hr,hj=fk_jac(HOME)
    home_err=float(np.linalg.norm(hp*1000-HOME_TCP_MM)); home_angle=float(np.degrees((Rotation.from_matrix(hr).inv()*Rotation.from_quat(HOME_Q_WXYZ[[1,2,3,0]])).magnitude()))
    print(f'Home FK discrepancy: {home_err:.6f} mm, {home_angle:.6f} deg')
    branch=branch_of(HOME); budget=SPEED_DEG_S[c['supply_phases']].astype(float)
    if task:
        samples = list(task_samples(c,probe))
    else:
        pts=grid(c['workspace_xyz_mm'],c['xyz_samples'])
        oris=grid(c['orientation_xyz_deg'],c['orientation_samples'])
        samples = itertools.product(pts,oris)
    total = len(samples) if task else len(pts)*len(oris)
    poses=[]; constraints=[]; meta=[]; bad=0
    groups={}; rejected=[]; previous=None
    candidates=np.asarray(c['candidates'],float)
    if candidates.size and (candidates.ndim!=2 or candidates.shape[1]!=2 or not np.isfinite(candidates).all() or np.any(candidates<0)):
        raise ValueError('Expected nonnegative [V_mm_s,W_deg_s] pairs')
    print(f'{"DEMO (synthetic inputs)" if demo else "User-defined inputs"}: {total} sampled poses')
    for n,sample in enumerate(samples,1):
        label,zone,anchor,follow=n,'box',None,False
        if task:
            label,zone,pos,rot,anchor,follow=sample
            r=rot.as_matrix()
            angles=Rotation.from_matrix(hr.T@r).as_euler('xyz',degrees=True)
        else:
            pos,angles=sample
            r=Rotation.from_euler('xyz',angles,degrees=True).as_matrix()
            if c['orientation_mode']=='home_local_xyz': r=hr@r
        group=groups.setdefault(zone,dict(count=0,rejected=0,max_step_deg=0.,min_sigma=None))
        group['count']+=1
        p=np.asarray(pos)/1000
        qs,singular=ik(p,r,lo,hi)
        has_ik=bool(qs)
        if c['ik_policy']=='home_branch':
            qs=[q for q in qs if branch_of(q)==branch]
            seed=previous if follow and previous is not None else anchor
            if seed is None: seed=HOME
            if qs: qs=[min(qs,key=lambda q:np.linalg.norm(q-seed))]
        reasons=[]; accepted=[]
        if not qs:
            wc=p-r@TOOL_R.T@(TOOL_OFFSET_MM/1000+[0,0,D[5]])
            distance=np.linalg.norm(wc-[0,0,D[0]])
            length=np.hypot(A[2],D[3])
            if distance>A[1]+length or distance<abs(A[1]-length):
                reasons.append('wrist center outside geometric reach')
            elif has_ik:
                reasons.append('no IK on Home branch')
            else:
                reasons.append('no validated discrete IK within joint limits')
        if singular: reasons.append('singular IK family not enumerated; branch unresolved')
        for q in qs:
            if anchor is not None:
                if np.any(anchor<=lo) or np.any(anchor>=hi) or branch_of(anchor)!=branch:
                    reasons.append('measured joints outside selected branch or limits')
                # Reject mismatched measurements beyond the printed RAPID precision.
                error=float(np.max(abs(np.degrees(q-anchor))))
                group['max_ik_error_deg']=max(group.get('max_ik_error_deg',0.),error)
                if error>0.001:
                    reasons.append('IK differs from recorded joints or turn by >0.001 deg')
            if follow and previous is not None:
                step=float(np.max(abs(np.degrees(q-previous))))
                group['max_step_deg']=max(group['max_step_deg'],step)
                if step>=180:
                    reasons.append('ambiguous turn or discontinuity between samples')
            co,sigma=coeff(q,c)
            if co is None: reasons.append('numerically singular Jacobian'); continue
            if np.any(q<=lo) or np.any(q>=hi):
                reasons.append('joint boundary requires directional velocity check'); continue
            accepted.append((q,co,sigma))
        ok=bool(accepted) and not reasons; bad+=int(not ok)
        previous=accepted[0][0] if ok else None
        if not ok:
            group['rejected']+=1
            rejected.append(dict(pose=label,reasons=sorted(set(reasons))))
        n=label
        if not ok: poses.append([n,*pos,*angles,'REJECTED: '+'; '.join(sorted(set(reasons))),*([None]*7)])
        for q,(kv,kw),sigma in accepted:
            if group['min_sigma'] is None or sigma<group['min_sigma']:
                group.update(min_sigma=sigma,min_sigma_pose=label)
            qdeg=np.degrees(q).tolist(); poses.append([n,*pos,*angles,'accepted' if ok else 'partial',*qdeg,sigma])
            for i in range(6):
                constraints.append([float(kv[i]),float(kw[i]),float(budget[i])])
                meta.append([n,i+1,*pos,*angles,*qdeg])
        if not task and n%5000==0: print(f'  processed {n}/{total}',flush=True)
    if details:
        write_csv(out/'pose_grid.csv',['pose_id','x_mm','y_mm','z_mm','rx_deg','ry_deg','rz_deg','status',*[f'q{i}_deg' for i in range(1,7)],'normalized_sigma_min'],poses)
    fields=['pose_id','joint','x_mm','y_mm','z_mm','rx_deg','ry_deg','rz_deg',*[f'q{i}_deg' for i in range(1,7)]]
    if details:
        write_csv(out/'constraints.csv',fields+['kv_deg_per_mm','kw_dimensionless','joint_limit_deg_s'],[m+k for m,k in zip(meta,constraints)])
    report=dict(status='INCOMPLETE' if bad else 'SAMPLED_KINEMATIC_ONLY',demo=demo,config=c,tool_name=TOOL_NAME,tool_offset_mm=TOOL_OFFSET_MM.tolist(),tool_quat_wxyz=TOOL_Q_WXYZ.tolist(),home_joints_deg=HOME_Q_DEG.tolist(),home_tcp_mm=HOME_TCP_MM.tolist(),home_quat_wxyz=HOME_Q_WXYZ.tolist(),home_fk_error_mm=home_err,home_orientation_error_deg=home_angle,sampled_poses=total,rejected_poses=bad,covered_poses=total-bad,joint_limits_deg=np.degrees(np.column_stack((lo,hi))).tolist(),joint_speed_limits_deg_s=budget.tolist(),limitations=['Finite grid; no bound between sampled poses or guarantee of continuous IK branch.','No collision, dynamics, acceleration, jerk, stopping, EGM or servo feasibility analysis.','No operational safety claim; no V/W selected.','Home branch is an IK branch selection, not a continuous path proof.'])
    report.update(mode='probe' if probe else 'task' if task else 'box',groups=groups,rejections=rejected)
    if probe:
        violations=[]
        for v,w in candidates:
            for row,(kv,kw,limit) in zip(meta,constraints):
                ratio=(kv*v+kw*w)/limit
                if ratio>1:
                    violations.append(dict(pose=row[0],joint=row[1],V_mm_s=v,W_deg_s=w,ratio=ratio))
        report['violations_on_solved_samples']=violations
    front_header=['V_mm_s','W_max_deg_s','limiting_pose_id','limiting_joint']
    if bad or not constraints:
        if details:
            write_csv(out/'velocity_region.csv',front_header,[]);write_csv(out/'region_vertices.csv',['V_mm_s','W_deg_s'],[])
        (out/'velocity_region.png').unlink(missing_ok=True)
        (out/'design_report.json').write_text(json.dumps(report,indent=2,allow_nan=False),encoding='utf-8')
        print(f'INCOMPLETE: {bad}/{total} rejected. See design_report.json.'); return 2
    k=np.asarray(constraints); a,b,cmax=k.T
    vr=np.divide(cmax,a,out=np.full_like(a,np.inf),where=a>0);wr=np.divide(cmax,b,out=np.full_like(b,np.inf),where=b>0)
    iv,iw=int(np.argmin(vr)),int(np.argmin(wr)); V,W=float(vr[iv]),float(wr[iw])
    def limiting(i): return dict(zip(fields+['kv_deg_per_mm','kw_dimensionless','joint_limit_deg_s'],meta[i]+constraints[i]))
    # Exact polygon for finite sampled constraints (up to floating point).
    poly=[(0.,0.),(1.,0.),(1.,1.),(0.,1.)]
    for aa,bb in zip(a*V/cmax,b*W/cmax): poly=clip_polygon(poly,aa,bb)
    vertices=[]
    for x,y in poly:
        p=[float(np.clip(x,0,1)*V),float(np.clip(y,0,1)*W)]
        if not vertices or np.linalg.norm(np.array(p)-vertices[-1])>1e-8: vertices.append(p)
    if len(vertices)>1 and np.linalg.norm(np.array(vertices[0])-vertices[-1])<1e-8:vertices.pop()
    for v,w in vertices:
        if np.max((a*v+b*w)/cmax)>1+1e-8:raise ArithmeticError('Polygon failed constraint validation')
    def frontier(v):
        ratio=np.divide(cmax-a*v,b,out=np.full_like(b,np.inf),where=b>0)
        i=int(np.argmin(ratio)); return [float(v),max(0.,float(ratio[i])),meta[i][0],meta[i][1]]
    rows=[frontier(v) for v in np.linspace(0,V,201)]
    if details:
        write_csv(out/'velocity_region.csv',front_header,rows);write_csv(out/'region_vertices.csv',['V_mm_s','W_deg_s'],vertices)
    report.update(pure_translation_bound_mm_s=V,pure_rotation_bound_deg_s=W,limiting_translation=limiting(iv),limiting_rotation=limiting(iw),region_vertices=vertices,number_of_constraints=len(k),acceleration_jerk_stopping='NOT CALCULATED: separate design problems')
    report['candidate_checks']=[]
    for v,w in candidates:
        usage=(a*v+b*w)/cmax
        idx=int(np.argmax(usage))
        check=dict(V_mm_s=v,W_deg_s=w,peak_ratio=float(usage[idx]),within_samples=bool(usage[idx]<=1),
                   limiting=limiting(idx),violated_constraints=int(np.sum(usage>1)))
        report['candidate_checks'].append(check)
        print(f'{v:g} mm/s, {w:g} deg/s: peak {usage[idx]:.4%} at {meta[idx][0]} J{meta[idx][1]}')
    if task and c['tradeoff'] is not None:
        tradeoff=time_tradeoff(c,vertices,np.column_stack((a/cmax,b/cmax)))
        report['time_tradeoff']=tradeoff
        print('Ideal time (s) | V (mm/s) | W (deg/s) | Peak joint use | Sample check')
        for index,row in enumerate([tradeoff['fastest'],*tradeoff['rows']]):
            status='PASS' if row['within_samples'] else 'EXCEEDS'
            selected=' (selected time)' if index and row['time_s']==tradeoff['selected']['time_s'] else ''
            print(f"{row['time_s']:>14.3f} | {row['V_mm_s']:>8.2f} | {row['W_deg_s']:>9.2f} |"
                  f" {row['peak_ratio']:>13.2%} | {status}{selected}")
    (out/'velocity_region.png').unlink(missing_ok=True)
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig,(ax,diag)=plt.subplots(1,2,figsize=(11,4.5))
        p=np.asarray(vertices)
        for v,w in candidates:
            ax.scatter(v,w,label=f'{v:g} mm/s, {w:g} deg/s',zorder=4)
        diag.bar(list(groups),[g['min_sigma'] for g in groups.values()],color='#196b77')
        diag.set(ylabel='Minimum normalized singular value',title='Jacobian by sample group')
        diag.tick_params(axis='x',labelrotation=20)
        ax.set_title('Task samples with local rotations' if probe else 'Task samples' if task else 'Sampled grid')
        ax.fill(p[:,0],p[:,1],alpha=.2,label='Sampled feasible region');ax.plot(*np.vstack((p,p[0])).T,lw=1.5)
        ax.set(xlabel='V (mm/s)',ylabel='W (deg/s)',xlim=(0,max([V]+[x[0] for x in candidates])*1.08),
               ylim=(0,max([W]+[x[1] for x in candidates])*1.12))
        ax.grid(alpha=.25)
        ax.legend()
        fig.tight_layout()
        fig.savefig(out/'velocity_region.png',dpi=220)
        plt.close(fig)
    except ImportError: print('Matplotlib not installed; CSV polygon still saved.')
    (out/'design_report.json').write_text(json.dumps(report,indent=2,allow_nan=False),encoding='utf-8')
    print(f'Coverage: {total}/{total} poses; {len(k)} constraints')
    print(f'V <= {V:.3f} mm/s when W=0 (pose {meta[iv][0]}, J{meta[iv][1]})')
    print(f'W <= {W:.3f} deg/s when V=0 (pose {meta[iw][0]}, J{meta[iw][1]})')
    print('Simultaneous V,W: see polygon. Separate intercepts cannot generally be used together.')
    print('No operating pair selected; no acceleration, jerk or stopping limits inferred.')
    print(f'Outputs: {out.resolve()}'); return 0

def check_home():
    """Offline check at measured Home; no task region or speed budget inferred."""
    p,r,j=fk_jac(HOME)
    measured_r=Rotation.from_quat(HOME_Q_WXYZ[[1,2,3,0]]).as_matrix()
    measured_solutions,sing=ik(HOME_TCP_MM/1000,measured_r,QMIN,QMAX)
    nearest=min(measured_solutions,key=lambda q: np.linalg.norm(q-HOME)) if measured_solutions else None
    roundtrip,_=ik(p,r,QMIN,QMAX)
    rt=min(roundtrip,key=lambda q: np.linalg.norm(q-HOME)) if roundtrip else None
    h=1e-6 # numerical finite-difference step in rad, not an operating parameter
    jfd=np.zeros((6,6))
    for i in range(6):
        dq=np.zeros(6);dq[i]=h
        pp,rp,_=fk_jac(HOME+dq);pm,rm,_=fk_jac(HOME-dq)
        jfd[:3,i]=(pp-pm)/(2*h)
        jfd[3:,i]=Rotation.from_matrix(rp@rm.T).as_rotvec()/(2*h)
    qxyzw=Rotation.from_matrix(r).as_quat(); qwxyz=qxyzw[[3,0,1,2]]
    if np.dot(qwxyz,HOME_Q_WXYZ)<0: qwxyz=-qwxyz
    report=dict(tool=TOOL_NAME,tool_offset_mm=TOOL_OFFSET_MM.tolist(),home_joints_deg=HOME_Q_DEG.tolist(),measured_tcp_mm=HOME_TCP_MM.tolist(),fk_tcp_mm=(p*1000).tolist(),measured_quat_wxyz=HOME_Q_WXYZ.tolist(),fk_quat_wxyz=qwxyz.tolist(),fk_position_error_mm=float(np.linalg.norm(p*1000-HOME_TCP_MM)),fk_orientation_error_deg=float(np.degrees(Rotation.from_matrix(r.T@measured_r).magnitude())),ik_measured_solution_count=len(measured_solutions),ik_measured_singular_family=bool(sing),ik_nearest_joints_deg=None if nearest is None else np.degrees(nearest).tolist(),ik_nearest_max_joint_error_deg=None if nearest is None else float(np.max(np.abs(np.degrees(nearest-HOME)))),ik_fk_roundtrip_max_joint_error_deg=None if rt is None else float(np.max(np.abs(np.degrees(rt-HOME)))),jacobian_rank=int(np.linalg.matrix_rank(j)),jacobian_fd_linear_max_abs_m_per_rad=float(np.max(np.abs(j[:3]-jfd[:3]))),jacobian_fd_angular_max_abs=float(np.max(np.abs(j[3:]-jfd[3:]))),note="Home only; nominal DH and existing software joint range. No operational tolerance, task workspace, speed region or safety certification.")
    print(json.dumps(report,indent=2,allow_nan=False))
    return 0 if rt is not None and nearest is not None and np.linalg.matrix_rank(j)==6 else 2


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--demo',action='store_true');ap.add_argument('--check-home',action='store_true',help='FK/IK/Jacobian diagnostic at measured Home only');ap.add_argument('--out-dir',type=Path);ap.add_argument('--config',type=Path,help='Optional JSON overrides of CONFIG')
    ap.add_argument('--task',action='store_true',help='Use measured zones and ordered paths instead of the box')
    ap.add_argument('--probe',action='store_true',help='Additionally test local tool rotations at each measured XYZ')
    ap.add_argument('--csv',action='store_true',help='Also export detailed CSV tables')
    args=ap.parse_args(); c=CONFIG.copy()
    if args.probe and not args.task:
        ap.error('--probe requires --task')
    if args.task and (not args.config or args.demo or args.check_home):
        ap.error('--task requires --config and cannot be combined with demo or Home check')
    if args.check_home:
        if args.demo or args.config or args.out_dir: ap.error('--check-home must be used alone')
        return check_home()
    if args.demo: c.update(DEMO)
    if args.config:
        if args.demo: ap.error('--demo and --config cannot be combined')
        overrides=json.loads(args.config.read_text(encoding='utf-8')); unknown=set(overrides)-set(c)
        if unknown:ap.error(f'Unknown config keys: {unknown}')
        c.update(overrides)
    default_dir=Path('velocity_design_demo' if args.demo else 'velocity_design_results')
    if args.task:
        default_dir=default_dir/('probe' if args.probe else 'task')
    try:return solve(c,args.out_dir or default_dir,args.demo,args.task,args.csv,args.probe)
    except ValueError as e: ap.error(str(e))

if __name__=='__main__':raise SystemExit(main())
