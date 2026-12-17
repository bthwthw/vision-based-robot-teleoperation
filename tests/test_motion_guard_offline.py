from src.motion_guard import stop_box, inside_workspace
from src.motion_profile import PolynomialStop3D
import numpy as np

def main():
    box=np.array([[0.,1.],[0.,1.],[0.,1.]])
    outward=PolynomialStop3D([.2,0,0],[0,0,0],3,102.17)
    inward=PolynomialStop3D([-.2,0,0],[0,0,0],3,102.17)
    assert not inside_workspace([.999,.5,.5],outward,box)
    assert inside_workspace([.999,.5,.5],inward,box)
    rng=np.random.default_rng(42)
    for _ in range(100):
        v=rng.normal(size=3)*.1;a=rng.normal(size=3)*.2
        p=PolynomialStop3D(v,a,3,102.17)
        origin=rng.random(3);lo,hi=stop_box(origin,p)
        s=np.linspace(0,1,10001)[:,None]
        path=origin+v*p.T*(s-s**3+.5*s**4)+a*p.T**2*(.5*s**2-2*s**3/3+.25*s**4)
        assert np.all(path>=lo-1e-10) and np.all(path<=hi+1e-10)
    print('PASS stop-envelope extrema and reverse direction')
    from src.motion_guard import (branch_joints, check_candidate, WORKSPACE, pose_risk,
                                  model_matches, pose_warning)
    from src.motion_profile import OnlineTranslation, LINEAR_LEAD_LIMIT_M, LINEAR_CMD_MAX_MPS
    from src.orientation_control import ToolRotation
    from tools.design_velocity_region import HOME, QMIN, QMAX, fk_jac
    from scipy.spatial.transform import Rotation
    # All branches against independent FK, including negative wrist and elbow.
    for q in rng.uniform(QMIN+.1,QMAX-.1,(200,6)):
        p,r,_=fk_jac(q)
        found,_,_=branch_joints(p,Rotation.from_matrix(r),q)
        assert found is not None and np.max(np.abs(found-q))<1e-8
    pos,rmat,_=fk_jac(HOME); rot=Rotation.from_matrix(rmat)
    joints=np.degrees(HOME)
    assert model_matches(pos,rot,joints)
    assert not model_matches(pos+np.array([.05,0,0]),rot,joints)
    motion=OnlineTranslation(.26221,.84556,8.82731,3,102.17)
    rotation=ToolRotation(); rotation.cancel(rot,'TEST')
    motion.reset(pos)
    motion.track(pos+np.array([.1,0,0]),.004)
    assert not check_candidate(motion,rotation,pos,rot,joints,(pos,rot))
    # In the interior, a 23 mm current lead + braking can exceed 25 mm
    # without rejecting the step. Only the current lead is monitored here.
    motion.reset(pos+np.array([LINEAR_LEAD_LIMIT_M-.002,0,0])); motion.velocity[0]=.1
    baseline=motion.position.copy()
    assert not check_candidate(motion,rotation,pos,rot,joints,(baseline,rot))
    motion.position[0]=pos[0]+LINEAR_LEAD_LIMIT_M+.001
    assert check_candidate(motion,rotation,pos,rot,joints,(baseline,rot),.04)=='LINEAR FOLLOW ERROR'
    # From an existing violation, retreat is allowed without a branch flip.
    baseline=motion.position.copy(); motion.position[0]-=.001; motion.velocity[0]=-.1
    assert not check_candidate(motion,rotation,pos,rot,joints,(baseline,rot),.04)
    # First-order lag is a synthetic test, not an ABB servo model. A held
    # 180 mm/s hand ramp must smoothly regulate lead instead of hard braking.
    for tau in (.10,.15,.20,.25,.35,.45):
        peak=[]
        for soft in (False,True):
            motion.reset(np.zeros(3)); feedback=np.zeros(3); leads=[]
            for k in range(1500):
                old_a=motion.acceleration.copy()
                p=motion.track([(k+1)*.004*.18,0,0],.004,feedback=feedback if soft else None)
                assert np.linalg.norm(motion.acceleration)<=motion.max_acc+1e-9
                assert np.linalg.norm(motion.acceleration-old_a)<=motion.max_jerk*.004+1e-9
                assert np.linalg.norm(motion.velocity)<=LINEAR_CMD_MAX_MPS+1e-9
                leads.append(np.linalg.norm(p-feedback))
                feedback+=(p-feedback)*.004/tau
            peak.append(max(leads))
        assert peak[1]<peak[0] and peak[1]<LINEAR_LEAD_LIMIT_M,(tau,peak)
    # Only the outward component is reduced; reverse demand isn't clipped.
    motion.reset([.02,0,0]); motion.track([.2,0,0],.004,feedback=np.zeros(3)); forward=motion.debug_desired_v[0]
    motion.reset([.02,0,0]); motion.track([-.2,0,0],.004,feedback=np.zeros(3))
    assert 0<forward<abs(motion.debug_desired_v[0]) and motion.debug_desired_v[0]<0
    # Adaptive cap is a ceiling, not a forced minimum speed or a hard stop.
    for lead,cap in [(0,.15),(.010,.15),(.015,.085),(.020,.020),(.024,.020)]:
        motion.reset([lead,0,0]); motion.track([.2,0,0],.004,feedback=np.zeros(3))
        assert abs(motion.debug_desired_v[0]-cap)<1e-9,(lead,motion.debug_desired_v)
    motion.reset([.024,0,0]); motion.track([.024,0,0],.004,feedback=np.zeros(3))
    assert not np.any(motion.debug_desired_v) and motion.settled
    motion.reset([.024,0,0]); motion.track([.0241,0,0],.004,feedback=np.zeros(3))
    assert 0<motion.debug_desired_v[0]<.02
    # Measured box: outward braking rejected, inward movement accepted at edge.
    boundary=pos.copy(); boundary[0]=WORKSPACE[0,1]-.001
    bq,_,_=branch_joints(boundary,rot,HOME); assert bq is not None
    motion.reset(boundary); motion.velocity[0]=.1
    assert check_candidate(motion,rotation,boundary,rot,np.degrees(bq),(boundary,rot))=='WORKSPACE'
    motion.velocity[0]=-.1
    assert not check_candidate(motion,rotation,boundary,rot,np.degrees(bq),(boundary,rot))
    # Directional wrist escape from within the guard margin: no near-limit latch.
    q=HOME.copy(); q[4]=np.deg2rad(3.0)
    p,r,_=fk_jac(q); r=Rotation.from_matrix(r)
    assert pose_risk(p,r,q)[5]>0
    qout=q.copy(); qout[4]-=np.deg2rad(.05)
    qin=q.copy(); qin[4]+=np.deg2rad(.05)
    for target_q,accept in [(qout,False),(qin,True)]:
        target_p,target_r,_=fk_jac(target_q)
        motion.reset(target_p); rotation.cancel(Rotation.from_matrix(target_r),'TEST')
        result=check_candidate(motion,rotation,p,r,np.degrees(q),(p,r))
        assert (not result)==accept, (result,accept)
    # Elbow extension and shoulder/wrist derived via same branch model.
    q=HOME.copy(); q[2]=-np.arctan2(.451,.042)+np.deg2rad(3)
    p,r,_=fk_jac(q); r=Rotation.from_matrix(r)
    assert pose_risk(p,r,q)[4]>0 and 'ELBOW' in pose_warning(p,r,q)
    # Failure-side measured q of session 124816: geometric margins were clear,
    # but normalized SVD is already below the calibrated VC threshold.
    from src.motion_guard import SIGMA_STOP, normalized_sigma_min
    q=np.deg2rad([17.8673458,65.5320587,-64.86592865,-19.6468792,106.4593277,40.1311798])
    p,rmat,_=fk_jac(q); r=Rotation.from_matrix(rmat)
    assert normalized_sigma_min(q)<SIGMA_STOP and pose_risk(p,r,q)[8]>0 and pose_risk(p,r,q)[4]==0
    for direction,accept in [(-1,False),(1,True)]:
        target=q.copy(); target[2]+=np.deg2rad(direction*.05)
        pp,rr,_=fk_jac(target)
        motion.reset(pp); rotation.cancel(Rotation.from_matrix(rr),'TEST')
        reason=check_candidate(motion,rotation,p,r,np.degrees(q),(p,r))
        assert (not reason)==accept,(direction,reason)
        if not accept: assert reason=='SVD SINGULARITY',reason
    # Start above threshold but stop path approaches below it: reject before
    # sending a step even though its initial pose is admissible.
    q[2]+=np.deg2rad(5)
    p,rmat,_=fk_jac(q); r=Rotation.from_matrix(rmat)
    assert normalized_sigma_min(q)>SIGMA_STOP
    motion.reset(p); rotation.cancel(r,'TEST')
    # radial direction outward from shoulder to wrist centre, with fixed tool.
    from src.motion_guard import WRIST_OFFSET,D
    radial=p-rmat@WRIST_OFFSET-np.array([0.,0.,D[0]])
    motion.velocity=radial/np.linalg.norm(radial)*.15
    reason=check_candidate(motion,rotation,p,r,np.degrees(q),(p,r))
    assert reason=='SVD SINGULARITY',reason
    motion.reset(pos); rotation.cancel(rot,'TEST'); motion.velocity[0]=motion.max_speed
    motion.acceleration[0]=motion.max_acc
    assert check_candidate(motion,rotation,pos,rot,joints,(pos,rot))=='STOP SPEED'
    print('PASS branch IK, model mismatch, soft lead and interior braking, workspace, wrist retreat, elbow, SVD direction and stop preview, stop-speed viability')
if __name__=='__main__':main()
