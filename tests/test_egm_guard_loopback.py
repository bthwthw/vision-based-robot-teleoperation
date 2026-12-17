"""Synthetic loopback EGM integration test. No RobotStudio/RC, no CSV writes."""
import socket
import threading
import time
from types import SimpleNamespace
import numpy as np
from scipy.spatial.transform import Rotation
from src import egm_pb2, worker_direct_egm as worker
from src.motion_guard import branch_joints, WORKSPACE
from src.orientation_control import rotation_to_wxyz, wxyz_to_rotation
from tools.design_velocity_region import HOME, fk_jac


def main():
    # Use a temporary loopback port, never the configured VC port 6510.
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as reserve:
        reserve.bind(('127.0.0.1',0)); port=reserve.getsockname()[1]
    pos,rmat,_=fk_jac(HOME); rot=Rotation.from_matrix(rmat)
    pos[0]=WORKSPACE[0,1]-.008
    q,_,_=branch_joints(pos,rot,HOME)
    assert q is not None
    state=SimpleNamespace(is_running=True, log_prefix='synthetic',
        egm_endpoint=('127.0.0.1','127.0.0.1',port), system_ready=False,
        pressed=False, focused=True, pose_valid=True, hand=np.zeros(3), status={}, history=[], rot_cmd=0, freeze_rot=False, lag_tau=0., rows=[])
    def read():
        return ({'position':state.hand.copy(),'rot_cmd':state.rot_cmd},time.perf_counter()) if state.pose_valid else (None,None)
    def status(value): state.status=value; state.history.append(value)
    state.shared_pose=SimpleNamespace(read=read)
    state.shared_egm=SimpleNamespace(write_status=status)
    state.control_snapshot=lambda: (state.pressed and state.focused,'Z',True,state.pressed)
    class Metrics:
        path='synthetic-no-file'; dropped=0
        def __init__(self,**kw): pass
        def push(self,row): state.rows.append(row)
        def close(self): pass
    original=worker.EgmMetricsLogger; worker.EgmMetricsLogger=Metrics
    errors=[]
    def run():
        try: worker.DirectEgmWorker(state).run()
        except BaseException as e: errors.append(e)
    th=threading.Thread(target=run,daemon=True); th.start()
    try:
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as fake:
            fake.settimeout(.5); time.sleep(.05); seq=0; last_ref=pos.copy()
            def step():
                nonlocal pos,rot,q,seq,last_ref
                previous=last_ref.copy()
                seq+=1
                msg=egm_pb2.EgmRobot(); msg.header.seqno=seq; msg.header.tm=4*seq
                msg.header.mtype=egm_pb2.EgmHeader.MSGTYPE_DATA
                msg.mciState.state=egm_pb2.EgmMCIState.MCI_RUNNING
                msg.rapidExecState.state=egm_pb2.EgmRapidCtrlExecState.RAPID_RUNNING
                msg.motorState.state=egm_pb2.EgmMotorState.MOTORS_ON
                fb=msg.feedBack; fb.joints.joints.extend(np.degrees(q))
                fb.cartesian.pos.x,fb.cartesian.pos.y,fb.cartesian.pos.z=pos*1000
                fb.cartesian.orient.u0,fb.cartesian.orient.u1,fb.cartesian.orient.u2,fb.cartesian.orient.u3=rotation_to_wxyz(rot)
                fake.sendto(msg.SerializeToString(),('127.0.0.1',port))
                raw,_=fake.recvfrom(4096); reply=egm_pb2.EgmSensor(); reply.ParseFromString(raw)
                c=reply.planned.cartesian; last_ref=np.array([c.pos.x,c.pos.y,c.pos.z])/1000
                if state.lag_tau:
                    pos+=(last_ref-pos)*.004/state.lag_tau
                else:
                    pos=last_ref.copy()
                out_rot=wxyz_to_rotation([c.orient.u0,c.orient.u1,c.orient.u2,c.orient.u3])
                if not state.freeze_rot:
                    rot=out_rot
                else:
                    assert (out_rot*rot.inv()).magnitude()<=np.deg2rad(5.0001)
                qq,_,_=branch_joints(pos,rot,q); assert qq is not None; q=qq
                assert last_ref[0] <= WORKSPACE[0,1]+1e-8, last_ref
                assert np.linalg.norm(last_ref-previous)<=worker.MAX_V_MPS*.004+1e-7, (last_ref,previous)
            for _ in range(5): step()
            state.pressed=True
            for _ in range(5): step()
            state.hand[2]=-.04
            for _ in range(200): step()
            assert any('GUARD' in v.get('guard_status','') for v in state.history),state.status
            peak=pos[0]
            # Reverse after block without releasing SPACE.
            state.hand[2]=0.
            for _ in range(200): step()
            assert pos[0]<peak-.005, (pos,peak,state.status)
            # Loss of tracking must stop and latch, even after valid hand returns.
            state.hand[2]=.03
            for _ in range(20): step()
            state.pose_valid=False
            for _ in range(80): step()
            assert state.status['needs_release'] and not state.status['armed']
            frozen=pos.copy(); state.pose_valid=True
            for _ in range(20): step()
            assert np.linalg.norm(pos-frozen)<1e-8 and not state.status['armed']
            state.pressed=False
            for _ in range(5): step()
            state.pressed=True
            for _ in range(5): step()
            assert state.status['armed']
            # Focus loss while physical SPACE held also requires a real release.
            state.focused=False
            for _ in range(30): step()
            state.focused=True
            for _ in range(5): step()
            assert state.status['needs_release'] and not state.status['armed']
            state.pressed=False
            for _ in range(5): step()
            state.pressed=True
            for _ in range(5): step()
            assert state.status['armed']
            # Malformed datagrams cannot keep the valid-feedback watchdog alive.
            for _ in range(8):
                fake.sendto(b'invalid protobuf',('127.0.0.1',port)); time.sleep(.1)
            assert not state.status.get('linked',True) and not state.status['armed']
            for _ in range(5): step()
            assert state.status['needs_release'] and not state.status['armed']
            state.pressed=False
            for _ in range(5): step()
            state.pressed=True
            for _ in range(5): step()
            assert state.status['armed']
            # Angular soft lead: hold feedback rotation, reduce demand before
            # a hard stop, and reverse WHILE SPACE stays held.
            start=len(state.history)
            state.freeze_rot=True; state.rot_cmd=1
            for _ in range(240): step()
            assert any('ANGULAR LEAD LIMITED' in v.get('rotation_status','') for v in state.history[start:]),state.status
            assert not any('ANGULAR STOP LEAD' in v.get('guard_status','') for v in state.history[start:]),state.status
            state.freeze_rot=False; state.rot_cmd=-1
            for _ in range(150): step()
            assert state.status['rotation_status']=='TOOL Z -',state.status
            state.rot_cmd=0
            for _ in range(50): step()
            # Synthetic delayed Cartesian feedback, moving inward in the box.
            # The worker must use the soft lead tracker, not hard stop at 25 mm
            # including braking. No change to angular or geometry guards.
            start=len(state.history); state.lag_tau=.15
            for _ in range(240):
                state.hand[2]+=.18*.004
                step()
            for _ in range(150): step()
            assert any(v.get('translation_status')=='TRACKING (LEAD LIMITED)' for v in state.history[start:]),state.status
            assert not any('LINEAR FOLLOW ERROR' in v.get('guard_status','') for v in state.history[start:]),state.status
            # Shutdown while feedback still lags; pose tolerance alone is not enough.
            state.hand[2]+=.03
            for _ in range(30): step()
            state.is_running=False
            for _ in range(500):
                if not th.is_alive(): break
                try: step()
                except (TimeoutError,OSError): break
            th.join(2)
            assert not th.is_alive() and not errors, errors
            assert state.rows[-1]['shutdown_state']=='FEEDBACK_SETTLED',state.rows[-1]
            dwell=round(worker.SHUTDOWN_DWELL_S/.004)
            assert all(r['actual_speed_mm_s']<=worker.SHUTDOWN_LINEAR_MM_S and
                       r['actual_angular_speed_deg_s']<=worker.SHUTDOWN_ANGULAR_DEG_S and
                       r['actual_joint_speed_max_deg_s']<=worker.SHUTDOWN_JOINT_DEG_S
                       for r in state.rows[-dwell:])
    finally:
        state.is_running=False; th.join(2); worker.EgmMetricsLogger=original
    print('PASS synthetic EGM worker: outward guard, same-SPACE translation/rotation retreat, delayed feedback soft lead, tracking/focus/UDP latch, bounded reference step, graceful shutdown')

if __name__=='__main__': main()
