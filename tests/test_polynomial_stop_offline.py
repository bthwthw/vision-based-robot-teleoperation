"""Offline-only regression of the VC braking candidate."""
import math
import numpy as np
from src.motion_profile import PolynomialStop3D
from src.orientation_control import STOP_DECEL, STOP_ANG_JERK, MAX_REF_SPEED, MAX_REF_ACC, CMD_SPEED, ToolRotation

def check(v,a,A,J):
    p=PolynomialStop3D(v,a,A,J)
    v=np.array(v); a=np.array(a)
    if p.T == 0:
        assert not np.any(v) and not np.any(a)
        return p
    T=p.T
    s=np.linspace(0,1,10001)[:,None]
    acc=v*(-6*s+6*s*s)/T+a*(1-4*s+3*s*s)
    jerk=v*(-6+12*s)/(T*T)+a*(-4+6*s)/T
    speed=v*(1-3*s*s+2*s**3)+a*T*(s-2*s*s+s**3)
    assert np.linalg.norm(acc,axis=1).max() <= A+1e-9
    assert np.linalg.norm(jerk,axis=1).max() <= J+1e-9
    assert abs(p.peak_speed-np.linalg.norm(speed,axis=1).max()) < 1e-6
    np.testing.assert_allclose(p.step(0)[1:], [v,a], atol=1e-12)
    pos,vel,acc=p.step(T)
    np.testing.assert_allclose(pos,v*T/2+a*T*T/12,atol=1e-12)
    assert p.done and not np.any(vel) and not np.any(acc)
    return p

def main():
    rng=np.random.default_rng(123)
    for V,A0,A,J,unit in [
        (.26221,.84556,3.,102.17,1000),
        (MAX_REF_SPEED,MAX_REF_ACC,STOP_DECEL,STOP_ANG_JERK,180/math.pi),
    ]:
        for a in ([0,0,0],[A0,0,0],[-A0,0,0],[0,A0,0]):
            p=check([V,0,0],a,A,J)
            print('T, endpoint, peak speed:',round(p.T,5),
                  round(unit*np.linalg.norm(p.step(0)[0]),4),
                  round(unit*p.peak_speed,4))
        assert check([V,0,0],[A0,0,0],A,J).peak_speed > V
        check([0,0,0],[0,0,0],A,J)
        check([0,0,0],[A0,0,0],A,J)
        for _ in range(100):
            v=rng.normal(size=3);v*=V*rng.random()/np.linalg.norm(v)
            a=rng.normal(size=3);a*=A0*rng.random()/np.linalg.norm(a)
            check(v,a,A,J)
    for v,a,A,J in [([1,0,0],[0,0,0],.001,.001),([0,0,0],[2,0,0],1,1)]:
        try:
            PolynomialStop3D(v,a,A,J)
        except ValueError:
            pass
        else:
            raise AssertionError('impossible bounds accepted')
    # Operator speed is separate from the BT1 design ceiling. Test both
    # command directions with delayed feedback and a held gesture.
    from scipy.spatial.transform import Rotation
    for direction in (-1,1):
        rot=ToolRotation(); fb=Rotation.identity(); history=[fb]*40
        for _ in range(500):
            out,_=rot.update(history.pop(0),'Z',direction,.004,True)
            history.append(out)
            assert np.linalg.norm(rot.omega_world)<=CMD_SPEED+1e-9
        assert abs(np.linalg.norm(rot.omega_world)-CMD_SPEED)<1e-3
        assert math.isclose(math.degrees(CMD_SPEED),10.)
        assert math.isclose(math.degrees(MAX_REF_SPEED),23.86)
        # Frozen feedback is a deliberately adverse synthetic case. Soft
        # lead must keep the reference+stop inside the existing 5 deg guard.
        rot=ToolRotation(); fb=Rotation.identity()
        for _ in range(500):
            out,status=rot.update(fb,'Z',direction,.004,True)
            p=PolynomialStop3D(rot.omega_world,rot.alpha_world,STOP_DECEL,STOP_ANG_JERK)
            for t in np.linspace(0,p.T,5):
                s=t/p.T if p.T else 0.
                dx=p.v0*p.T*(s-s**3+.5*s**4)+p.a0*p.T**2*(.5*s**2-2*s**3/3+.25*s**4)
                assert (Rotation.from_rotvec(dx)*out*fb.inv()).magnitude()<math.radians(5.)
        assert 'ANGULAR LEAD LIMITED' in status
        assert np.linalg.norm(rot.omega_world)<math.radians(.1)
        gap=out.magnitude()
        for _ in range(80):
            out,_=rot.update(fb,'Z',-direction,.004,True)
        assert out.magnitude()<gap-math.radians(1.),'retreat must reduce lead without releasing SPACE'
    print('PASS polynomial cases; 10 deg/s active angular cap; BT1 ceiling unchanged.')

if __name__=='__main__':
    main()
