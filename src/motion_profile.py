"""Online Cartesian motion and polynomial stop profiles, RobotStudio VC only.

Inspired by Ch.5 Path Planning (trajectory boundary conditions).  Uses
ABB controller dt supplied by egm_timebase; no wall-clock integration.

NOT a dynamic/torque controller and NOT a safety-rated protective stop.
"""
import math
import numpy as np

# VC following-error policy; not a certified physical stopping distance.
LINEAR_CMD_MAX_MPS = .150
LINEAR_CMD_MIN_MPS = .020  # lower bound of the adaptive cap, not a speed command
LINEAR_LEAD_SOFT_M = .010
LINEAR_LEAD_SLOW_M = .020
LINEAR_LEAD_LIMIT_M = .025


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
        # Exact extrema of the norm envelope, not a sampled or empirical ramp.
        # ponytail: the norm envelope is conservative for non-collinear v0/a0.
        if not (self.v0.shape == self.a0.shape == (3,)
                and np.isfinite(self.v0).all() and np.isfinite(self.a0).all()
                and all(math.isfinite(x) for x in (min_time,max_time,max_acc,max_jerk))
                and 0 < min_time <= max_time and max_acc > 0 and max_jerk > 0
                and anorm <= max_acc):
            raise ValueError('Invalid initial state or polynomial stop limits')
        if vnorm == 0.0 and anorm == 0.0:
            self.T = 0.0
            return

        def acceleration_bound(T):
            r = vnorm / T
            points = [0., 1./3., 1.]
            for lo, hi, c, d in ((0., 1./3., 6*r-4*anorm, -6*r+3*anorm),
                                  (1./3., 1., 6*r+4*anorm, -6*r-3*anorm)):
                if d:
                    peak = -c/(2*d)
                    if lo <= peak <= hi:
                        points.append(peak)
            return max(6*r*s*(1-s)+anorm*abs(1-4*s+3*s*s) for s in points)

        jerk_time = (4*anorm + math.sqrt(16*anorm**2 + 24*max_jerk*vnorm))/(2*max_jerk)
        lo = max(min_time, jerk_time)
        if lo > max_time or acceleration_bound(max_time) > max_acc:
            raise ValueError('Cannot create bounded stop profile')
        if acceleration_bound(lo) <= max_acc:
            self.T = lo
        else:
            hi = max_time
            for _ in range(45):
                mid = (lo+hi)/2
                if acceleration_bound(mid) <= max_acc:
                    hi = mid
                else:
                    lo = mid
            self.T = hi

    @property
    def peak_speed(self):
        """Peak norm over the full cubic velocity profile; diagnostic only."""
        if self.T == 0.0:
            return 0.0
        v, aT = self.v0, self.a0*self.T
        c = np.stack((v, aT, -3*v-2*aT, 2*v+aT))
        squared = sum(np.convolve(x,x) for x in c.T)
        roots = np.polynomial.polynomial.polyroots(
            np.polynomial.polynomial.polyder(squared))
        points = [0.,1.] + [float(r.real) for r in roots if abs(r.imag)<1e-8 and 0<r.real<1]
        return max(float(np.linalg.norm(np.polynomial.polynomial.polyval(s,c))) for s in points)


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
        self.stop_peak_speed = None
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
        self.stop_peak_speed = None
        self.status = 'HARD HOLD (FEEDBACK)'
        return self.position

    def track(self, target, dt, feedback=None):
        if self.position is None:
            self.reset(target)
        if self.braking:
            return self.stop(dt)
        self.stop_profile = None
        self.stop_peak_speed = None
        if not (0 < dt <= .04):
            return self.position
        target = np.asarray(target, dtype=float)
        diff = target - self.position
        dist = float(np.linalg.norm(diff))
        # Online braking-aware desired speed. A low-pass time constant in
        # acceleration space avoids a full acceleration step on target changes.
        active_speed = min(self.max_speed, LINEAR_CMD_MAX_MPS)
        desired_speed = min(active_speed, math.sqrt(2*0.70*self.max_acc*dist))
        desired_v = (diff/dist*desired_speed) if dist > 1e-9 else np.zeros(3)
        lead_limited = False
        if feedback is not None:
            lead = self.position-np.asarray(feedback,dtype=float)
            gap = float(np.linalg.norm(lead))
            if gap > LINEAR_LEAD_SOFT_M:
                outward = lead/gap
                component = max(0.,float(desired_v @ outward))
                fraction = float(np.clip((LINEAR_LEAD_SLOW_M-gap)/(LINEAR_LEAD_SLOW_M-LINEAR_LEAD_SOFT_M),0.,1.))
                min_cap = min(active_speed, LINEAR_CMD_MIN_MPS)
                cap = min_cap + (active_speed-min_cap)*fraction
                # Slow only demand that increases following error; retreat and
                # tangential motion remain available. A/J integrator is unchanged.
                reduction = max(0.,component-cap)
                desired_v -= reduction*outward
                lead_limited = reduction > 1e-9
        # EGM_DIAG_DESIRED_V_TIMING_V1: record the computed request; NEVER use this for control.
        self.debug_desired_v = np.asarray(desired_v, dtype=float).copy()
        self.debug_target_gap_m = float(dist)
        desired_a = _limit_norm((desired_v - self.velocity)/0.08, self.max_acc)
        old_a = self.acceleration.copy()
        self.acceleration += _limit_norm(desired_a-self.acceleration, self.max_jerk*dt)
        old_v = self.velocity.copy()
        next_v = self.velocity + 0.5*(old_a+self.acceleration)*dt
        # Small numerical speed overshoots can arise at the bound.
        self.velocity = _limit_norm(next_v, active_speed)
        self.position += 0.5*(old_v+self.velocity)*dt
        self.status = 'TRACKING (LEAD LIMITED)' if lead_limited else 'TRACKING (JERK LIMITED)'
        return self.position

    def stop(self, dt):
        if self.position is None:
            return None
        if self.stop_profile is None:
            self.stop_origin = self.position.copy()
            self.stop_profile = PolynomialStop3D(
                self.velocity, self.acceleration, self.stop_acc, self.stop_jerk)
            self.stop_peak_speed = self.stop_profile.peak_speed
        displacement, self.velocity, self.acceleration = self.stop_profile.step(dt)
        self.position = self.stop_origin + displacement
        self.status = 'BRAKING (POLYNOMIAL)' if self.braking else 'HOLD STOP POSE'
        if self.stop_peak_speed is not None and self.stop_peak_speed > self.max_speed*(1+1e-8):
            self.status += ' | STOP SPEED LIMIT EXCEEDED (VC)'
        return self.position
