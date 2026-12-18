"""RC-mode logic over synthetic localhost only; no physical robot or CSV."""
import socket
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import time
from types import SimpleNamespace
import numpy as np
from scipy.spatial.transform import Rotation
from src import egm_pb2, worker_direct_egm as worker
from src.motion_guard import (branch_joints, rc_pose_within, check_candidate, rc_orientation_within, stop_box,
                              RC_HOME_P, RC_HOME_R, RC_WORKSPACE, RC_REF_WORKSPACE,
                              RC_TILT_LIMIT_RAD, RC_REF_TILT_LIMIT_RAD, RC_CONVEYOR_Z,
                              RC_MARGIN_M, rc_conveyor_y, rc_translation_within)
from src.motion_profile import OnlineTranslation, PolynomialStop3D
from src.orientation_control import ToolRotation, STOP_DECEL, STOP_ANG_JERK
from src.orientation_control import rotation_to_wxyz, wxyz_to_rotation
from tools.design_velocity_region import HOME


def run_mode(mode, outside=False, fault_kind='sequence'):
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as reserve:
        reserve.bind(('127.0.0.1',0)); port=reserve.getsockname()[1]
    endpoint=('127.0.0.1','127.0.0.1',port)
    worker.RC_ENDPOINT=endpoint  # tests only, never use network RC address
    state=SimpleNamespace(is_running=True,log_prefix='synthetic',egm_endpoint=endpoint,
                          robot_mode=mode,pressed=False,hand=np.zeros(3),status={},rot_cmd=0)
    state.shared_pose=SimpleNamespace(read=lambda: ({'position':state.hand.copy(),'rot_cmd':state.rot_cmd},time.perf_counter()))
    state.shared_egm=SimpleNamespace(write_status=lambda value: setattr(state,'status',value))
    state.control_snapshot=lambda: (state.pressed,'Z',True,state.pressed)
    errors=[]
    def work():
        try: worker.DirectEgmWorker(state).run()
        except BaseException as e: errors.append(e)
    th=threading.Thread(target=work,daemon=True); th.start()
    try:
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as fake:
            fake.settimeout(.5); time.sleep(.05)
            seq=0
            p=RC_HOME_P+np.array([.010,0.,-.025])
            if outside: p[2]=RC_REF_WORKSPACE[2,0]-.002
            r=Rotation.from_rotvec([0.,0.,np.deg2rad(3.)])*RC_HOME_R
            q,_,_=branch_joints(p,r,HOME); assert q is not None
            start_p,start_r=p.copy(),r
            def step(gap=1, reply=True, timestamp_offset=0, position_error=0.):
                nonlocal seq,p,r,q
                seq+=gap
                msg=egm_pb2.EgmRobot(); msg.header.seqno=seq; msg.header.tm=worker.RC_SAMPLE_MS*seq+timestamp_offset
                msg.mciState.state=egm_pb2.EgmMCIState.MCI_RUNNING
                msg.rapidExecState.state=egm_pb2.EgmRapidCtrlExecState.RAPID_RUNNING
                msg.motorState.state=egm_pb2.EgmMotorState.MOTORS_ON
                fb=msg.feedBack; fb.joints.joints.extend(np.degrees(q))
                fb.cartesian.pos.x,fb.cartesian.pos.y,fb.cartesian.pos.z=(p+np.array([position_error,0,0]))*1000
                fb.cartesian.orient.u0,fb.cartesian.orient.u1,fb.cartesian.orient.u2,fb.cartesian.orient.u3=rotation_to_wxyz(r)
                fake.sendto(msg.SerializeToString(),('127.0.0.1',port))
                if not reply:
                    try: fake.recvfrom(4096)
                    except socket.timeout: return
                    raise AssertionError('reference sent after RC fault')
                raw,_=fake.recvfrom(4096); out=egm_pb2.EgmSensor(); out.ParseFromString(raw)
                c=out.planned.cartesian; pp=np.array([c.pos.x,c.pos.y,c.pos.z])/1000
                rr=wxyz_to_rotation([c.orient.u0,c.orient.u1,c.orient.u2,c.orient.u3])
                assert rc_pose_within(pp,rr,reference=True)
                assert np.linalg.norm(pp-p)<=worker.RC_SPEED_MPS*worker.RC_SAMPLE_MS/1000+1e-7
                assert (rr*r.inv()).magnitude()<=worker.RC_ANGULAR_SPEED*worker.RC_SAMPLE_MS/1000+1e-7
                if mode=='RC_HOLD':
                    assert np.linalg.norm(pp-start_p)<1e-9 and (rr*start_r.inv()).magnitude()<1e-9
                p,r=pp,rr; q,_,_=branch_joints(p,r,q); assert q is not None
            if outside:
                step(reply=False)
                th.join(1)
                assert not th.is_alive() and errors and 'start outside reference region' in str(errors[0]),errors
                return
            for _ in range(5): step()
            assert np.linalg.norm(p-start_p)<1e-9 and (r*start_r.inv()).magnitude()<1e-9
            if fault_kind in ('timestamp','model','multi','inconsistent','wrong_rate'):
                gap=3 if fault_kind=='multi' else 2 if fault_kind=='inconsistent' else 1
                step(gap=gap,reply=False,timestamp_offset=2 if fault_kind=='timestamp' else 3 if fault_kind=='inconsistent' else -4 if fault_kind=='wrong_rate' else 0,
                     position_error=.003 if fault_kind=='model' else 0.)
                th.join(1)
                expected={'timestamp':'TIMESTAMP_INTERVAL','model':'MODEL_MISMATCH',
                          'multi':'SEQUENCE_GAP','inconsistent':'SEQUENCE_GAP','wrong_rate':'TIMESTAMP_INTERVAL'}[fault_kind]
                assert not th.is_alive() and errors and expected in str(errors[0]),errors
                return
            if fault_kind=='backlog':
                time.sleep(.060); step()
                time.sleep(.060); step(reply=False)
                th.join(1)
                assert not th.is_alive() and errors and 'RX_DELAY_GROWTH' in str(errors[0]),errors
                return
            state.pressed=True
            for _ in range(5): step()
            state.hand[2]=-.04; state.rot_cmd=1
            for _ in range(325 if mode=='RC' else 50): step()
            if mode=='RC':
                assert np.linalg.norm(p-start_p)>.005
                assert (r*start_r.inv()).magnitude()>np.deg2rad(1.)
            # Three spaced single losses per second are tolerated without a larger step.
            count=1 if fault_kind=='too_close' else worker.RC_SINGLE_GAP_MAX_PER_SECOND
            for _ in range(count):
                step(gap=2)
                if fault_kind!='too_close':
                    for _ in range(3): step()
            # A too-close or fourth loss still aborts.
            step(gap=2,reply=False)
            th.join(1)
            assert not th.is_alive() and errors and 'SEQUENCE_GAP' in str(errors[0]),errors
    finally:
        state.is_running=False; th.join(2)


def check_boundaries():
    # Feedback can enter the reserve but neither reference nor its stopping
    # envelope may use it. Actual outside the hard limit remains a fault.
    for axis in range(3):
        for idx,sign in enumerate((-1,1)):
            base=RC_HOME_P.copy()
            if axis==1 and idx==0: base[2]=.29  # above the conveyor reserve
            p=base.copy(); p[axis]=RC_REF_WORKSPACE[axis,idx]+sign*.002
            assert rc_pose_within(p,RC_HOME_R) and not rc_pose_within(p,RC_HOME_R,reference=True)
            p[axis]=RC_WORKSPACE[axis,idx]+sign*.001
            assert not rc_pose_within(p,RC_HOME_R)
            edge=base.copy(); edge[axis]=RC_REF_WORKSPACE[axis,idx]-sign*.00001
            q,_,_=branch_joints(edge,RC_HOME_R,HOME); assert q is not None
            m=OnlineTranslation(worker.RC_SPEED_MPS,.84556,8.82731,3,102.17); m.reset(edge)
            rot=ToolRotation(); rot.cancel(RC_HOME_R,'TEST')
            m.velocity[axis]=sign*.01
            assert check_candidate(m,rot,edge,RC_HOME_R,np.degrees(q),(edge,RC_HOME_R),commissioning=True)=='RC COMMISSIONING WORKSPACE'
            m.velocity[axis]=-sign*.01
            result=check_candidate(m,rot,edge,RC_HOME_R,np.degrees(q),(edge,RC_HOME_R),commissioning=True)
            assert not result,result
    # Conveyor lower region: check the sloped edge, vertical top and full braking box.
    x=.5
    y=rc_conveyor_y(x)
    z=RC_CONVEYOR_Z
    p=np.array([x,y+.001,z-.04])
    assert rc_pose_within(p,RC_HOME_R) and not rc_pose_within(p,RC_HOME_R,reference=True)
    p[1]=y-.001
    assert not rc_pose_within(p,RC_HOME_R)
    p[2]=z+RC_MARGIN_M+.001
    assert rc_pose_within(p,RC_HOME_R,reference=True)
    p[2]=z+RC_MARGIN_M-.001
    assert not rc_pose_within(p,RC_HOME_R,reference=True)
    # Each endpoint separately inside, but bounding box crosses the sloped edge.
    low=np.array([.3,rc_conveyor_y(.3)+RC_MARGIN_M+.001,z-.04])
    high=np.array([.7,rc_conveyor_y(.7)+RC_MARGIN_M+.001,z-.04])
    assert rc_pose_within(low,RC_HOME_R,reference=True)
    assert rc_pose_within(high,RC_HOME_R,reference=True)
    assert not rc_translation_within(low,high,reference=True)
    # Predict a stop moving into the conveyor from the permitted side.
    edge=np.array([x,y+RC_MARGIN_M+.00001,z-.04])
    q,_,_=branch_joints(edge,RC_HOME_R,HOME); assert q is not None
    m=OnlineTranslation(worker.RC_SPEED_MPS,.84556,8.82731,3,102.17); m.reset(edge)
    rot=ToolRotation(); rot.cancel(RC_HOME_R,'TEST')
    m.velocity[1]=-.01
    assert check_candidate(m,rot,edge,RC_HOME_R,np.degrees(q),(edge,RC_HOME_R),commissioning=True)=='RC COMMISSIONING WORKSPACE'
    m.velocity[1]=.01
    assert not check_candidate(m,rot,edge,RC_HOME_R,np.degrees(q),(edge,RC_HOME_R),commissioning=True)
    # Full principal yaw is allowed, independent of orientation wrap at +/-180.
    for yaw in (-180,-179,0,179,180):
        r=RC_HOME_R*Rotation.from_euler('xyz',[20.,-20.,yaw],degrees=True)
        assert rc_pose_within(RC_HOME_P,r,reference=True)
    # Check both tilt axes and both signs, including retreat near the inner limit.
    dt=worker.RC_SAMPLE_MS/1000
    p=RC_HOME_P.copy()
    for i,axis in enumerate(('X','Y')):
        for sign in (-1,1):
            r=RC_HOME_R*Rotation.from_euler(axis.lower(),sign*(RC_REF_TILT_LIMIT_RAD[i]+.01))
            assert rc_pose_within(p,r) and not rc_pose_within(p,r,reference=True)
            r=RC_HOME_R*Rotation.from_euler(axis.lower(),sign*(RC_TILT_LIMIT_RAD[i]+.01))
            assert not rc_pose_within(p,r)
            r=RC_HOME_R*Rotation.from_euler(axis.lower(),sign*(RC_REF_TILT_LIMIT_RAD[i]-np.deg2rad(.005)))
            q,_,_=branch_joints(p,r,HOME); assert q is not None
            for direction in (sign,-sign):
                m=OnlineTranslation(worker.RC_SPEED_MPS,.84556,8.82731,3,102.17); m.reset(p)
                rot=ToolRotation(worker.RC_ANGULAR_SPEED,worker.RC_ANGULAR_SPEED,True)
                rot.cancel(r,'TEST'); rot.update(r,axis,0,dt,True)
                actual=r; jq=q.copy()
                for _ in range(1 if direction==sign else 60):
                    previous=rot.ref
                    rot.update(actual,axis,direction,dt,True)
                    result=check_candidate(m,rot,p,actual,np.degrees(jq),(p,previous),dt,commissioning=True)
                    if direction==sign: assert result=='RC COMMISSIONING ORIENTATION',result
                    else:
                        assert not result,result
                        actual=rot.ref; jq,_,_=branch_joints(p,actual,jq); assert jq is not None
                if direction!=sign: assert (actual*RC_HOME_R.inv()).magnitude()<RC_REF_TILT_LIMIT_RAD[i]-np.deg2rad(.5)
    # A numerical regression for the analytic bound, including non-collinear
    # initial velocity and acceleration. This is not a hardware safety proof.
    rng=np.random.default_rng(42)
    s=np.linspace(0,1,501)[:,None]
    for _ in range(50):
        origin=RC_HOME_R*Rotation.from_euler('xyz',rng.uniform([-39,-39,-180],[39,39,180]),degrees=True)
        profile=PolynomialStop3D(rng.normal(size=3)*.03,rng.normal(size=3)*.2,STOP_DECEL,STOP_ANG_JERK)
        T=profile.T
        path=profile.v0*T*(s-s**3+.5*s**4)+profile.a0*T*T*(.5*s*s-2*s**3/3+.25*s**4)
        low,high=stop_box(np.zeros(3),profile); center=(low+high)*.5; radius=np.linalg.norm((high-low)*.5)
        if rc_orientation_within(Rotation.from_rotvec(center)*origin,reference=True,radius=radius):
            assert all(rc_orientation_within(r,reference=True) for r in Rotation.from_rotvec(path)*origin)


def main():
    check_boundaries()
    class Metrics:
        path='synthetic-no-file'; dropped=0
        rows=[]
        def __init__(self,**kw): pass
        def push(self,row): self.rows.append(row)
        def close(self): pass
    original,endpoint=worker.EgmMetricsLogger,worker.RC_ENDPOINT
    worker.EgmMetricsLogger=Metrics
    try:
        with TemporaryDirectory() as tmp:
            Metrics.path=str(Path(tmp)/'synthetic_direct_met.csv')
            fault_path=Path(tmp)/'synthetic_direct_fault.json'
            for mode,outside,kind,expected in [
                ('RC_HOLD',False,'sequence','SEQUENCE_GAP'),
                ('RC',False,'sequence','SEQUENCE_GAP'),
                ('RC',True,'sequence','start outside reference region'),
                ('RC',False,'timestamp','TIMESTAMP_INTERVAL'),
                ('RC',False,'model','MODEL_MISMATCH'),
                ('RC',False,'multi','SEQUENCE_GAP'),
                ('RC',False,'inconsistent','SEQUENCE_GAP'),
                ('RC',False,'too_close','SEQUENCE_GAP'),
                ('RC',False,'wrong_rate','TIMESTAMP_INTERVAL'),
                ('RC_HOLD',False,'backlog','RX_DELAY_GROWTH')]:
                Metrics.rows.clear()
                run_mode(mode,outside,fault_kind=kind)
                record=json.loads(fault_path.read_text(encoding='utf-8'))
                assert expected in record['reason'],record
                packet=record['latest_decoded_packet']
                if expected=='SEQUENCE_GAP': assert packet['sequence_step']==(3 if kind=='multi' else 2)
                if kind=='sequence' and not outside:
                    accepted=[row for row in Metrics.rows if row['rc_gap_tolerated']]
                    assert len(accepted)==3 and all(row['abb_dt_ms']==16 and row['motion_dt_ms']==8 for row in accepted),accepted
                if kind=='timestamp': assert packet['raw_timestamp_delta_ms']==10
                if kind=='wrong_rate': assert packet['raw_timestamp_delta_ms']==4
                if kind=='backlog': assert record['rc_relative_rx_delay_ms']>100
                if kind=='model': assert packet['fk_position_error_mm']>2
                fault_path.unlink()
    finally:
        worker.EgmMetricsLogger=original; worker.RC_ENDPOINT=endpoint
    print('PASS synthetic RC HOLD, low speed/local region, sequence fault no reply/restart')


if __name__=='__main__': main()
