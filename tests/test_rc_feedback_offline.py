"""Synthetic feedback-only commissioning test (localhost, no controller)."""
import socket
import subprocess
import sys
import numpy as np
from scipy.spatial.transform import Rotation
from src import egm_pb2
from tools.design_velocity_region import HOME, fk_jac
from RobotStudio.test_egm_feedback import decode, timing_consistent


def main():
    assert timing_consistent(np.array([15,16,17,16]),np.ones(4),16)
    assert not timing_consistent(np.array([14,16,18,16]),np.ones(4),16)
    assert not timing_consistent(np.array([16,16,16,16]),np.array([1,1,2,1]),16)
    p,r,_=fk_jac(HOME)
    msg=egm_pb2.EgmRobot()
    fb=msg.feedBack
    fb.joints.joints.extend(np.degrees(HOME))
    fb.cartesian.pos.x,fb.cartesian.pos.y,fb.cartesian.pos.z=p*1000
    x,y,z,w=Rotation.from_matrix(r).as_quat()
    fb.cartesian.orient.u0,fb.cartesian.orient.u1,fb.cartesian.orient.u2,fb.cartesian.orient.u3=w,x,y,z
    msg.header.tm=16; msg.header.seqno=1
    assert max(decode(msg.SerializeToString())[-2:])<1e-6
    fb.cartesian.pos.x+=50
    assert decode(msg.SerializeToString())[-2]>49
    fb.cartesian.pos.x-=50
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as reserve:
        reserve.bind(('127.0.0.1',0)); port=reserve.getsockname()[1]
    process=subprocess.Popen([sys.executable,'-m','RobotStudio.test_egm_feedback',
                              '--port',str(port),'--samples','5','--timeout','5'],
                             stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
    try:
        assert 'RECEIVE ONLY' in process.stdout.readline()
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as fake:
            for i in range(5):
                msg.header.seqno=i+1; msg.header.tm=(16,31,47,64,80)[i]
                fake.sendto(msg.SerializeToString(),('127.0.0.1',port))
            output,_=process.communicate(timeout=10)
            assert process.returncode==0 and 'PASS feedback/model consistency' in output,output
            fake.settimeout(.1)
            try:
                fake.recvfrom(4096)
            except socket.timeout:
                pass
            else:
                raise AssertionError('Receiver unexpectedly transmitted a packet')
    finally:
        if process.poll() is None:
            process.kill(); process.wait()
    print('PASS synthetic RC feedback model/timing, mismatch detection, no transmitted packets')


if __name__=='__main__': main()
