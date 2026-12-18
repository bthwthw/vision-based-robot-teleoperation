"""Offline/VC Cartesian stop-envelope geometry. Not a safety-rated monitor."""
import numpy as np

def stop_box(position, profile):
    """Exact coordinate extrema for quartic position in normalized stop time."""
    p=np.asarray(position,dtype=float)
    if profile.T == 0:
        return p.copy(),p.copy()
    v=profile.v0*profile.T
    a=profile.a0*profile.T**2
    # p(s)-p0 = v*(s-s^3+.5*s^4)+a*(.5*s^2-2/3*s^3+.25*s^4)
    # v(s)=(1-s)^2*(v0*(1+2s)+a0*T*s), so at most one interior root per coordinate.
    denominator = 2*v+a
    roots = np.divide(-v, denominator, out=np.zeros(3), where=denominator!=0)
    roots = np.clip(roots,0.,1.)
    end = p + .5*v + a/12
    mid = p+v*(roots-roots**3+.5*roots**4)+a*(.5*roots**2-2*roots**3/3+.25*roots**4)
    return np.minimum(np.minimum(p,end),mid), np.maximum(np.maximum(p,end),mid)

def inside_workspace(position, profile, bounds):
    """Bounds must be explicitly supplied; no default RC clearance."""
    box=np.asarray(bounds,dtype=float)
    if box.shape!=(3,2) or not np.isfinite(box).all() or np.any(box[:,0]>=box[:,1]):
        raise ValueError('invalid workspace bounds')
    lo,hi=stop_box(position,profile)
    return bool(np.all(lo>=box[:,0]) and np.all(hi<=box[:,1]))

# Provisional VC demo policy, not certified limits. Workspace is the measured
# P1-P13 TCP bounding box from tools/velocity_task_config.json, not a collision map.
from pathlib import Path
import json
import math
from scipy.spatial.transform import Rotation
from src.motion_profile import PolynomialStop3D, LINEAR_LEAD_LIMIT_M
from src.orientation_control import STOP_DECEL, STOP_ANG_JERK, MAX_REF_SPEED
from tools.design_velocity_region import A, D, TOOL_OFFSET_MM, TOOL_R, fk_jac, SPEED_DEG_S, HOME

DEMO_CONFIG = json.loads((Path(__file__).resolve().parents[1] /
    'tools/velocity_task_config.json').read_text(encoding='utf-8'))
WORKSPACE = np.asarray(DEMO_CONFIG['workspace_xyz_mm']) / 1000
JOINT_LIMITS = np.deg2rad([[-170,170],[-100,130],[-200,70],[-270,270],[-130,130],[-360,360]])
JOINT_MARGIN = math.radians(5)
SHOULDER_MARGIN = .010  # VC provisional, wrist-centre radius
ANGULAR_STOP_BUDGET = math.radians(5)
# Normalization identical to BT1. VC threshold separates the observed ABB
# fault-side actual sigma (0.06487) from the task/probe minimum (0.09070).
SIGMA_LENGTH_M = .9
SIGMA_STOP = .078
SIGMA_WARN = .091
BETA = math.atan2(D[3], A[2])
LINK = math.hypot(A[2], D[3])
WRIST_OFFSET = TOOL_OFFSET_MM/1000 + np.array([0.,0.,D[5]])
NAMES = ('WORKSPACE', 'LINEAR FOLLOW ERROR', 'ANGULAR STOP LEAD', 'SHOULDER',
         'ELBOW', 'WRIST', 'JOINT LIMIT', 'UNREACHABLE', 'SVD SINGULARITY')
JOINT_SPEED = np.deg2rad(SPEED_DEG_S[1])
RC_HOME_P, _rc_home_r, _ = fk_jac(HOME)
RC_HOME_R = Rotation.from_matrix(_rc_home_r)
# RC survey 2026-12-18, separate from the historical BT1/VC design domain.
# Bounds from C1, C2, P1, P2 and A; 25 mm outside clearance confirmed by operator
# except below Zmin and towards the conveyor. Pending RC stop validation.
RC_DEMO_WORKSPACE = np.array([
    [245.042, 744.541],  # X min, max (mm)
    [-266.342, 286.499], # Y min, max (mm)
    [16.5072, 390]    # Z min, max (mm)
]) / 1000
RC_CONVEYOR_POINTS = np.array([[245.042,-104.736,234.687],
                              [732.945,-266.342,234.677],
                              [732.913,-68.2954,234.722]])/1000
RC_MARGIN_M = .025
RC_WORKSPACE = RC_DEMO_WORKSPACE + np.array([[-RC_MARGIN_M,RC_MARGIN_M],
                                             [-RC_MARGIN_M,RC_MARGIN_M],
                                             [0.,RC_MARGIN_M]])
RC_REF_WORKSPACE = RC_DEMO_WORKSPACE.copy()
RC_REF_WORKSPACE[2,0] += RC_MARGIN_M  # no verified reserve below the floor
RC_CONVEYOR_Z = float(np.max(RC_CONVEYOR_POINTS[:,2]))


def rc_conveyor_y(x):
    c1,_,c3 = RC_CONVEYOR_POINTS
    return c1[1] + (max(float(x),c1[0])-c1[0])*(c3[1]-c1[1])/(c3[0]-c1[0])


def rc_translation_within(low, high, *, reference=False):
    """Conservative TCP containment of an entire stop box; not collision proof."""
    box = RC_REF_WORKSPACE if reference else RC_WORKSPACE
    low, high = np.asarray(low), np.asarray(high)
    margin = RC_MARGIN_M if reference else 0.
    return bool(np.all(low>=box[:,0]-1e-9) and np.all(high<=box[:,1]+1e-9)
                and (low[2]>=RC_CONVEYOR_Z+margin-1e-9
                     or low[1]>=rc_conveyor_y(high[0])+margin-1e-9))
# BT1 convention: R = R_home @ Rz(yaw) @ Ry(pitch) @ Rx(roll).
# Symmetric roll/pitch, full principal yaw; joint limits still constrain turns.
_angles=np.asarray(DEMO_CONFIG['orientation_xyz_deg'],dtype=float)
if DEMO_CONFIG['orientation_mode']!='home_local_xyz' or not np.allclose(_angles[:,0],-_angles[:,1]) or not np.isclose(_angles[2,1],180.):
    raise ValueError('RC demo guard requires symmetric home-local roll/pitch and full yaw')
RC_TILT_LIMIT_RAD = np.deg2rad(_angles[:2,1])
RC_REF_TILT_LIMIT_RAD = RC_TILT_LIMIT_RAD-math.radians(2)


def rc_orientation_within(rotation, *, reference=False, radius=0.):
    """Contain a geodesic ball in BT1's home-local roll/pitch domain.

    For Rz Ry Rx the third row is [-sin(pitch), cos(pitch)sin(roll),
    cos(pitch)cos(roll)]. A rotation ball moves this unit vector by at most
    radius. Roll is two spherical halfspaces; pitch is a latitude band.
    No Euler-angle branch cut at yaw +/-180.
    """
    roll,pitch=RC_REF_TILT_LIMIT_RAD if reference else RC_TILT_LIMIT_RAD
    gx,gy,gz=(RC_HOME_R.inv()*rotation).as_matrix()[2]
    if radius>=math.pi/2 or abs(math.asin(float(np.clip(gx,-1.,1.))))+radius>pitch+1e-10:
        return False
    return math.sin(roll)*gz-math.cos(roll)*abs(gy)>=math.sin(radius)-1e-10


def rc_pose_within(position, rotation, *, reference=False):
    return (rc_translation_within(position,position,reference=reference)
            and rc_orientation_within(rotation,reference=reference))


def branch_joints(position, rotation, actual_q):
    """Single continuous analytical IK branch from the measured joints (rad).
    Same geometry and branch equations as tools/design_velocity_region.py.
    Never substitute another elbow/shoulder/wrist branch to bypass a limit.
    """
    r = rotation.as_matrix() @ TOOL_R.T
    wc = position - r @ WRIST_OFFSET
    rho = math.hypot(wc[0],wc[1]); h = wc[2]-D[0]
    radial = A[1]*math.sin(actual_q[1])+LINK*math.sin(actual_q[1]+actual_q[2]+BETA)
    shoulder = 1 if radial >= 0 else -1
    x = shoulder*rho; y = -h
    c = (x*x+y*y-A[1]**2-LINK**2)/(2*A[1]*LINK)
    # Continuous branch is undefined at the singular family itself.
    if abs(c) >= 1 or rho < 1e-9:
        return None, rho, c
    phi = math.copysign(math.acos(c), math.sin(actual_q[2]+BETA))
    q1 = math.atan2(wc[1],wc[0]) + (math.pi if shoulder<0 else 0)
    q2 = math.atan2(y,x)-math.atan2(LINK*math.sin(phi),A[1]+LINK*c)+math.pi/2
    q3 = phi-BETA
    # R03 = Rz(q1) Rx(-pi/2) Rz(q2+q3-pi/2) Rx(-pi/2).
    c1,s1 = math.cos(q1),math.sin(q1)
    ct,st = math.cos(q2+q3-math.pi/2),math.sin(q2+q3-math.pi/2)
    r03 = np.array([[c1*ct,s1,-c1*st],[s1*ct,-c1,-s1*st],[-st,0.,-ct]])
    r36 = r03.T @ r
    sin5 = math.hypot(r36[0,2],r36[1,2])
    if sin5 < 1e-9:
        return None, rho, c
    # Equivalent to ZYZ extraction in offline IK; choose actual wrist branch.
    u = math.atan2(r36[1,2],r36[0,2]); b = math.atan2(sin5,r36[2,2])
    w = math.atan2(r36[2,1],-r36[2,0])
    wrist = (u,-b,w-math.pi) if math.sin(actual_q[4])<0 else (u+math.pi,b,w)
    q = np.array([q1,q2,q3,*wrist])
    q = actual_q + (q-actual_q+math.pi)%(2*math.pi)-math.pi
    return q,rho,c


def normalized_jacobian(q):
    _,_,J = fk_jac(q)
    J[:3] /= SIGMA_LENGTH_M
    return J


def normalized_sigma_min(q):
    """Minimum singular value of [Jv/L; Jw], using BT1's nominal TCP geometry."""
    return 0. if q is None else float(np.linalg.svd(normalized_jacobian(q),compute_uv=False)[-1])


def pose_risk(position, rotation, actual_q, solution=None, sigma=None, *, commissioning=False):
    q,rho,c = branch_joints(position,rotation,actual_q) if solution is None else solution
    bounds = RC_REF_WORKSPACE if commissioning else WORKSPACE
    box = max(0.,float(np.max(bounds[:,0]-position)),float(np.max(position-bounds[:,1])))
    shoulder = max(0.,SHOULDER_MARGIN-rho)
    phi = math.acos(max(-1.,min(1.,c)))
    elbow = max(0.,JOINT_MARGIN-min(phi,math.pi-phi))
    if q is None:
        return np.array([box,0.,0.,shoulder,elbow, math.pi, math.pi, 1.,SIGMA_STOP])
    wrist = max(0., JOINT_MARGIN-abs(math.asin(math.sin(q[4]))))
    joint = max(0.,float(np.max(JOINT_LIMITS[:,0]+JOINT_MARGIN-q)),
                       float(np.max(q-JOINT_LIMITS[:,1]+JOINT_MARGIN)))
    svd_risk = max(0., SIGMA_STOP-(normalized_sigma_min(q) if sigma is None else sigma))
    return np.array([box,0.,0.,shoulder,elbow,wrist,joint,0.,svd_risk])


def pose_warning(position, rotation, actual_q, solution=None, sigma=None, *, commissioning=False):
    q,rho,c = branch_joints(position,rotation,actual_q) if solution is None else solution
    if q is None: return 'NEAR / UNREACHABLE IK'
    if min(math.acos(max(-1.,min(1.,c))),math.pi-math.acos(max(-1.,min(1.,c)))) < 2*JOINT_MARGIN:
        return 'NEAR ELBOW SINGULARITY'
    if abs(math.asin(math.sin(q[4]))) < 2*JOINT_MARGIN: return 'NEAR WRIST SINGULARITY'
    if rho < 2*SHOULDER_MARGIN: return 'NEAR SHOULDER SINGULARITY'
    if (normalized_sigma_min(q) if sigma is None else sigma) < SIGMA_WARN: return 'NEAR SVD SINGULARITY'
    if np.min(np.minimum(q-JOINT_LIMITS[:,0],JOINT_LIMITS[:,1]-q)) < 2*JOINT_MARGIN: return 'NEAR JOINT LIMIT'
    bounds = RC_REF_WORKSPACE if commissioning else WORKSPACE
    if np.min(np.minimum(position-bounds[:,0],bounds[:,1]-position)) < .020: return 'NEAR WORKSPACE BOUNDARY'
    if commissioning and max(position[2]-RC_CONVEYOR_Z,
                             position[1]-rc_conveyor_y(position[0])) < RC_MARGIN_M+.020:
        return 'NEAR CONVEYOR BOUNDARY'
    return ''


def _remaining(profile, origin, time_s):
    # Evaluate polynomial without mutating the live profile.
    if profile.T == 0: return origin
    s = min(1.,(profile.elapsed+time_s)/profile.T); T=profile.T
    return origin + profile.v0*T*(s-s**3+.5*s**4) + profile.a0*T*T*(.5*s*s-2*s**3/3+.25*s**4)


def _speed_ok(profile, ceiling):
    # Cheap sufficient bound; evaluate exact norm only near the cap.
    vmax = np.linalg.norm(profile.v0)+(4/27)*np.linalg.norm(profile.a0)*profile.T
    return vmax <= ceiling*(1+1e-8) or profile.peak_speed <= ceiling*(1+1e-8)


def check_candidate(motion, rotation, actual, actual_rot, joints, baseline, dt=.004, commissioning=False):
    """Preview combined pose, remaining stop and lead. Return rejection reason.
    Exact translation box for newly generated stops, sampled continuous IK and
    orientation sweep: VC research guard, not a continuous collision proof.
    """
    q = np.deg2rad(joints)
    p0,r0 = baseline
    previous_solution = branch_joints(p0,r0,q)
    allowed = pose_risk(p0,r0,q,previous_solution,commissioning=commissioning)
    # Reference itself must not worsen an already violated margin.
    prev_q = previous_solution[0]
    next_solution = branch_joints(motion.position, rotation.ref, q)
    next_q = next_solution[0]
    if prev_q is not None and next_q is not None and dt>0 and np.any(np.abs(next_q-prev_q)>JOINT_SPEED*dt+1e-8):
        return 'JOINT SPEED'
    next_sigma = 0.
    if next_q is not None:
        Jn = normalized_jacobian(next_q)
        next_sigma = float(np.linalg.svd(Jn,compute_uv=False)[-1])
        # Instantaneous inverse velocity demand at the unsent candidate.
        if next_sigma > 1e-10:
            dq = np.linalg.solve(Jn,np.r_[motion.velocity/SIGMA_LENGTH_M,rotation.omega_world])
            if np.any(np.abs(dq)>JOINT_SPEED+1e-8):
                return 'JOINT SPEED (JACOBIAN)'

    # No worsening an already violated bound: permits retreat, not branch flips.
    allowed[1] = max(0.,np.linalg.norm(p0-actual)-LINEAR_LEAD_LIMIT_M)
    actual_inv = actual_rot.inv()
    allowed[2] = max(0.,(r0*actual_inv).magnitude()-ANGULAR_STOP_BUDGET)
    lp = motion.stop_profile if motion.braking else PolynomialStop3D(motion.velocity,motion.acceleration,motion.stop_acc,motion.stop_jerk)
    lo = motion.stop_origin if motion.braking else motion.position
    ap = rotation.stop_profile if rotation.braking else PolynomialStop3D(rotation.omega_world,rotation.alpha_world,STOP_DECEL,STOP_ANG_JERK)
    ar = rotation.stop_start_ref if rotation.braking else rotation.ref
    if not _speed_ok(lp,motion.max_speed) or not _speed_ok(ap,rotation.max_ref_speed):
        return 'STOP SPEED'
    if commissioning:
        # Full polynomial coordinate extrema and directional angular bound.
        low,high = stop_box(lo,lp)
        if not rc_translation_within(low,high,reference=True):
            return 'RC COMMISSIONING WORKSPACE'
        # Enclose the full angular polynomial in a rotation-vector box; Exp
        # is non-expansive, hence this center/radius contains the SO(3) path.
        al,ah=stop_box(np.zeros(3),ap)
        center=(al+ah)*.5
        radius=float(np.linalg.norm((ah-al)*.5))
        if not rc_orientation_within(Rotation.from_rotvec(center)*ar,reference=True,radius=radius):
            return 'RC COMMISSIONING ORIENTATION'
    if not motion.braking and not commissioning:
        low,high = stop_box(lo,lp)
        if max(float(np.max(WORKSPACE[:,0]-low)),float(np.max(high-WORKSPACE[:,1]))) > allowed[0]+1e-8:
            return 'WORKSPACE'
    horizon = max(lp.T-lp.elapsed,ap.T-ap.elapsed)
    # ponytail: sampled IK sweep, not an interval proof; 5 samples plus actual
    # candidate and exact Cartesian extrema. RC stays locked until validation.
    prev_q = None
    prev_t = 0.
    times = np.linspace(0.,horizon,5) if horizon>0 else (0.,)
    rotations = Rotation.from_rotvec([_remaining(ap,np.zeros(3),t) for t in times])*ar
    angles = (rotations*actual_inv).magnitude()
    for i,t in enumerate(times):
        p = _remaining(lp,lo,t)
        rot = rotations[i]
        solution = next_solution if t==0 else branch_joints(p,rot,q)
        sample_q = solution[0]
        if prev_q is not None and sample_q is not None and t>prev_t and np.any(np.abs(sample_q-prev_q)>JOINT_SPEED*(t-prev_t)+1e-8):
            return 'STOP JOINT SPEED'
        prev_q, prev_t = sample_q, t
        risk = pose_risk(p,rot,q,solution,next_sigma if t==0 else None,commissioning=commissioning)
        # Linear following error is a present-reference condition, not a
        # global budget on the future braking trajectory. Geometry still checks
        # the full stop, and angular stop budget remains unchanged.
        if t == 0:
            risk[1] = max(0.,np.linalg.norm(p-actual)-LINEAR_LEAD_LIMIT_M)
        risk[2] = max(0.,angles[i]-ANGULAR_STOP_BUDGET)
        bad = np.flatnonzero(risk > allowed+1e-8)
        if bad.size: return NAMES[bad[0]]
    return ''


def model_discrepancy(position,rotation,joints):
    p,r,_ = fk_jac(np.deg2rad(joints))
    return float(np.linalg.norm(p-position)), float((Rotation.from_matrix(r)*rotation.inv()).magnitude())


def model_matches(position,rotation,joints):
    linear,angular = model_discrepancy(position,rotation,joints)
    return linear<=.002 and angular<=math.radians(1.)
