"""Online Cartesian motion and polynomial stop profiles, RobotStudio VC only.

Inspired by Ch.5 Path Planning (trajectory boundary conditions).  Uses
ABB controller dt supplied by egm_timebase; no wall-clock integration.

NOT a dynamic/torque controller and NOT a safety-rated protective stop.
"""
import math
import numpy as np


def _limit_norm(vec, limit):
    norm = float(np.linalg.norm(vec))
    return vec * (limit / norm) if norm > limit and norm > 0 else vec


class PolynomialStop3D:
    """Bounded-acceleration/jerk position trajectory with velocity and
    acceleration continuous at the stop transition, terminal v=a=0.

    This is a time-polynomial (quartic position, cubic velocity); it is
    equivalent to a quintic boundary-value construction with a selected
    stop endpoint. End position is selected, not latched to actual feedback.
    """
    def __init__(self, velocity, acceleration, max_acc, max_jerk,
                 min_time=0.08, max_time=2.5):
        self.v0 = np.asarray(velocity, dtype=float).copy()
        self.a0 = np.asarray(acceleration, dtype=float).copy()
        self.elapsed = 0.0
        vnorm = float(np.linalg.norm(self.v0))
        anorm = float(np.linalg.norm(self.a0))
        if vnorm < 1e-7 and anorm < 1e-6:
            self.T = 0.0
            return
        # Conservative estimate, then check the exact polynomial bounds.
        T = max(min_time, 1.6 * vnorm / max_acc,
                math.sqrt(7.0 * vnorm / max_jerk),
                5.0 * anorm / max_jerk)
        for _ in range(50):
            ss = np.linspace(0.0, 1.0, 151)
            acc = (self.v0[None, :] * ((-6*ss+6*ss**2)/T)[:, None] +
                   self.a0[None, :] * (1-4*ss+3*ss**2)[:, None])
            jerk = (self.v0[None, :] * ((-6+12*ss)/(T*T))[:, None] +
                    self.a0[None, :] * ((-4+6*ss)/T)[:, None])
            if (np.linalg.norm(acc, axis=1).max() <= max_acc*(1+1e-8) and
                    np.linalg.norm(jerk, axis=1).max() <= max_jerk*(1+1e-8)):
                break
            T *= 1.1
            if T > max_time:
                raise ValueError('Cannot create bounded stop profile')
        self.T = T

    @property
    def done(self):
        return self.elapsed >= self.T

    def step(self, dt):
        """Return (relative displacement, velocity, acceleration)."""
        if self.T == 0.0:
            return np.zeros(3), np.zeros(3), np.zeros(3)
        self.elapsed = min(self.T, self.elapsed + max(0.0, float(dt)))
        s, T = self.elapsed / self.T, self.T
        p = (self.v0*T*(s - s**3 + 0.5*s**4) +
             self.a0*T*T*(0.5*s*s - (2.0/3.0)*s**3 + 0.25*s**4))
        v = (self.v0*(1 - 3*s*s + 2*s**3) +
             self.a0*T*(s - 2*s*s + s**3))
        a = (self.v0*(-6*s + 6*s*s)/T +
             self.a0*(1 - 4*s + 3*s*s))
        if self.done:
            v = np.zeros(3)
            a = np.zeros(3)
        return p, v, a


class OnlineTranslation:
    """3D position reference with bounded command speed/acceleration/jerk.

    A causal online tracker while SPACE is held, polynomial braking to a
    *new* stop pose after SPACE is released; does not snap ref to actual.
    """
    def __init__(self, max_speed=0.100, max_acc=0.300,
                 max_jerk=10.0, stop_acc=0.65, stop_jerk=12.0):
        self.max_speed = float(max_speed)
        self.max_acc = float(max_acc)
        self.max_jerk = float(max_jerk)
        self.stop_acc = float(stop_acc)
        self.stop_jerk = float(stop_jerk)
        self.position = None
        self.velocity = np.zeros(3)
        self.acceleration = np.zeros(3)
        self.stop_profile = None
        self.stop_origin = None
        self.status = 'INIT'

    @property
    def braking(self):
        return self.stop_profile is not None and not self.stop_profile.done

    @property
    def settled(self):
        return not self.braking and np.linalg.norm(self.velocity) < 1e-6 and np.linalg.norm(self.acceleration) < 1e-5

    def reset(self, feedback):
        self.position = np.asarray(feedback, dtype=float).copy()
        self.velocity[:] = 0
        self.acceleration[:] = 0
        self.stop_profile = None
        self.stop_origin = None
        self.status = 'HARD HOLD (FEEDBACK)'
        return self.position

    def track(self, target, dt):
        if self.position is None:
            self.reset(target)
        if self.braking:
            return self.stop(dt)
        self.stop_profile = None
        if not (0 < dt <= .04):
            return self.position
        target = np.asarray(target, dtype=float)
        diff = target - self.position
        dist = float(np.linalg.norm(diff))
        # Online braking-aware desired speed. A low-pass time constant in
        # acceleration space avoids a full acceleration step on target changes.
        desired_speed = min(self.max_speed, math.sqrt(2*0.70*self.max_acc*dist))
        desired_v = (diff/dist*desired_speed) if dist > 1e-9 else np.zeros(3)
        # EGM_DIAG_DESIRED_V_TIMING_V1: record the computed request; NEVER use this for control.
        self.debug_desired_v = np.asarray(desired_v, dtype=float).copy()
        self.debug_target_gap_m = float(dist)
        desired_a = _limit_norm((desired_v - self.velocity)/0.08, self.max_acc)
        old_a = self.acceleration.copy()
        self.acceleration += _limit_norm(desired_a-self.acceleration, self.max_jerk*dt)
        old_v = self.velocity.copy()
        next_v = self.velocity + 0.5*(old_a+self.acceleration)*dt
        # Small numerical speed overshoots can arise at the bound.
        self.velocity = _limit_norm(next_v, self.max_speed)
        self.position += 0.5*(old_v+self.velocity)*dt
        self.status = 'TRACKING (JERK LIMITED)'
        return self.position

    def stop(self, dt):
        if self.position is None:
            return None
        if self.stop_profile is None:
            self.stop_origin = self.position.copy()
            self.stop_profile = PolynomialStop3D(
                self.velocity, self.acceleration, self.stop_acc, self.stop_jerk)
        displacement, self.velocity, self.acceleration = self.stop_profile.step(dt)
        self.position = self.stop_origin + displacement
        self.status = 'BRAKING (POLYNOMIAL)' if self.braking else 'HOLD STOP POSE'
        return self.position
