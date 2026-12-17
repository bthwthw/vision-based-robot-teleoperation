"""Experimental TCP-local rotation guidance for RobotStudio Virtual Controller.

Ch.5 trajectory variant: neutral gesture / SPACE release continue from
current reference, angular velocity and acceleration, then brake with a
polynomial profile. During active gesture, angular reference acceleration
and jerk are bounded. Actual ABB tracking may lag reference; physical
stopping distance is not guaranteed. No end-effector IK is performed.

IMPORTANT: For RobotStudio Virtual Controller ONLY; not safety-rated and
MUST NOT be applied to a physical robot.
"""
import math
import numpy as np
from scipy.spatial.transform import Rotation as R
from src.motion_profile import PolynomialStop3D

CMD_SPEED = math.radians(20.0)
MAX_REF_SPEED = math.radians(23.86)     # rad/s
MAX_REF_ACC = 1.753                     # rad/s^2
STOP_DECEL = 4.60                        # rad/s^2: normal braking (VC-only)
MAX_ANG_JERK = 18.302                   # rad/s^3, active angular reference
STOP_ANG_JERK = 155.15                   # rad/s^3: shorter polynomial braking
REARM_TOL = math.radians(0.8)           # require near-caught-up feedback before re-arm
# Saturation applies to target ahead of *actual*, not to total tool rotation.
# Wider than v1.1 (10/5 deg), but below old 25/12 deg: Tool X once lagged ~20 deg.
MAX_TARGET_LEAD = math.radians(16.0)
LEAD_SOFT = math.radians(8.0)
MIN_FOLLOW_SCALE = 0.12
AXES = {'X': np.array([1., 0., 0.]), 'Y': np.array([0., 1., 0.]), 'Z': np.array([0., 0., 1.])}


class ToolRotation:
    def __init__(self):
        self.target = None
        self.ref = None
        self.omega_world = np.zeros(3)
        self.alpha_world = np.zeros(3)
        self.stop_profile = None
        self.stop_peak_speed = None
        self.stop_start_ref = None
        self.prev_cmd = 0
        self.axis = 'Z'
        self.require_release = False
        self.enabled_last = False
        self.stop_event = ''
        self.braking = False

    def cancel(self, feedback, why):
        """Hard cancellation for initialization, clock faults or guard conditions.

        Not a certified stop; normal gesture / SPACE stops instead use
        _start_soft_stop() with a continuous orientation reference.
        """
        self.target = feedback
        self.ref = feedback
        self.omega_world[:] = 0.
        self.alpha_world[:] = 0.
        self.stop_profile = None
        self.stop_peak_speed = None
        self.stop_start_ref = None
        self.prev_cmd = 0
        self.braking = False
        self.stop_event = why
        return self.ref

    def _start_soft_stop(self, why):
        """Ch. 5: polynomial braking from current reference/omega/alpha.

        The final pose is computed from the current *motion*, not latched to
        the ABB feedback pose. Reference orientation does not jump on stop.
        """
        self.target = self.ref
        self.stop_start_ref = self.ref
        self.stop_profile = PolynomialStop3D(
            self.omega_world, self.alpha_world, STOP_DECEL, STOP_ANG_JERK)
        self.stop_peak_speed = self.stop_profile.peak_speed
        self.braking = not self.stop_profile.done
        self.prev_cmd = 0
        self.stop_event = why

    def _advance_soft_stop(self, dt_s):
        if not self.braking:
            return self.ref
        if not (0.0 < dt_s <= 0.04):
            return self.ref
        displacement, omega, alpha = self.stop_profile.step(dt_s)
        # World-frame tangent increment: left-compose on orientation at stop.
        self.ref = R.from_rotvec(displacement) * self.stop_start_ref
        self.target = self.ref
        self.omega_world = omega
        self.alpha_world = alpha
        self.braking = not self.stop_profile.done
        return self.ref

    def update(self, feedback, axis, direction, dt_s, enabled, joint_warning=False):
        self.stop_event = ''
        direction = int(np.sign(direction))
        axis = str(axis).upper()
        if axis not in AXES:
            self.enabled_last = False
            return self.cancel(feedback, 'INVALID_AXIS'), 'BLOCKED: INVALID AXIS'
        if self.ref is None:
            self.cancel(feedback, 'START')

        # SPACE release gates operator commands immediately, but the
        # reference itself brakes smoothly rather than teleporting to actual.
        if not enabled:
            if self.enabled_last:
                self._start_soft_stop('CLUTCH_RELEASE')
            self.enabled_last = False
            self.prev_cmd = 0
            out = self._advance_soft_stop(dt_s)
            # Select the next tool axis while SPACE is released, after braking.
            # A switch DURING an active gesture still requires neutral first.
            if not self.braking:
                self.axis = axis
            return out, ('SOFT STOP: CLUTCH OFF' if self.braking else 'HOLD REFERENCE (CLUTCH OFF)')

        # Never reset the reference to feedback while the previous coast is
        # incomplete. Re-arm only after the old trajectory has settled.
        if not self.enabled_last:
            if self.braking:
                self.require_release = True if direction else self.require_release
                return self._advance_soft_stop(dt_s), 'WAIT: SOFT STOP IN PROGRESS'
            gap = (self.ref * feedback.inv()).magnitude()
            if gap > REARM_TOL:
                self.require_release = True if direction else self.require_release
                return self.ref, 'WAIT: ORIENTATION CATCHING UP'
            self.cancel(feedback, 'RE-ANCHOR')
        self.enabled_last = True

        if axis != self.axis:
            self.axis = axis
            if direction:
                self.require_release = True
                if self.prev_cmd:
                    self._start_soft_stop('AXIS_SWITCH')

        if direction == 0:
            if self.prev_cmd != 0:
                self._start_soft_stop('GESTURE_STOP')
            self.require_release = False
            return self._advance_soft_stop(dt_s), ('SOFT STOP: GESTURE NEUTRAL' if self.braking else 'HOLD ORIENTATION')

        if joint_warning:
            # Keep the original defensive guard; do not treat this routine
            # as any kind of certified protective stop.
            self.cancel(feedback, 'BLOCKED_NEAR_LIMIT')
            self.require_release = True
            return self.ref, 'BLOCKED: NEAR LIMIT OR SINGULARITY'

        if self.require_release:
            return self._advance_soft_stop(dt_s), 'RELEASE GESTURE BEFORE RE-ARMING'

        if not (0.0 < dt_s <= 0.04):
            self.cancel(feedback, 'BAD_CONTROLLER_STEP')
            self.enabled_last = False
            return self.ref, 'BAD CONTROLLER STEP'

        if self.braking:
            # A new command during a neutral-gesture brake picks up smoothly
            # from the current reference/velocity, not from feedback.
            self.braking = False
            self.stop_profile = None
            self.stop_peak_speed = None
            self.target = self.ref

        # Right composition: rotation about the current local TCP tool axis.
        candidate = self.target * R.from_rotvec(AXES[axis] * (direction * CMD_SPEED * dt_s))
        saturated_target = ((candidate * feedback.inv()).magnitude() > MAX_TARGET_LEAD)
        # Do not append more angular demand to an already-lagging VC.
        # Crucially, continue the jerk-limited reference integrator rather
        # than returning self.ref abruptly with a nonzero internal omega.
        if not saturated_target:
            self.target = candidate
        err_vec = (self.target * self.ref.inv()).as_rotvec()
        err = np.linalg.norm(err_vec)
        if err > 1e-10:
            v_stop = min(MAX_REF_SPEED, math.sqrt(2. * MAX_REF_ACC * err))
            desired = err_vec / err * v_stop
        else:
            desired = np.zeros(3)
        actual_lead = (self.ref * feedback.inv()).magnitude()
        if actual_lead > LEAD_SOFT:
            fraction = (MAX_TARGET_LEAD - actual_lead) / max(1e-9, MAX_TARGET_LEAD - LEAD_SOFT)
            desired *= max(MIN_FOLLOW_SCALE, min(1.0, fraction))
        # Bounded acceleration and bounded *change of acceleration* (jerk).
        old_a = self.alpha_world.copy()
        old_omega = self.omega_world.copy()
        desired_a = desired - self.omega_world
        desired_a /= 0.08  # reference velocity response horizon (ABB time)
        a_norm = np.linalg.norm(desired_a)
        if a_norm > MAX_REF_ACC:
            desired_a *= MAX_REF_ACC/a_norm
        da = desired_a - self.alpha_world
        da_norm = np.linalg.norm(da)
        if da_norm > MAX_ANG_JERK*dt_s:
            da *= MAX_ANG_JERK*dt_s/da_norm
        self.alpha_world += da
        self.omega_world += 0.5*(old_a+self.alpha_world)*dt_s
        omega_norm = np.linalg.norm(self.omega_world)
        if omega_norm > MAX_REF_SPEED:
            self.omega_world *= MAX_REF_SPEED/omega_norm
        motion = 0.5*(old_omega+self.omega_world)*dt_s
        if err > 0 and np.dot(motion, err_vec) >= err * err:
            self.ref = self.target
            self.omega_world[:] = 0
            self.alpha_world[:] = 0
        else:
            self.ref = R.from_rotvec(motion) * self.ref
        self.prev_cmd = direction
        if saturated_target:
            return self.ref, f'TOOL {axis}: ANGULAR LEAD LIMITED'
        return self.ref, f'TOOL {axis} {"+" if direction > 0 else "-"}'


def wxyz_to_rotation(q):
    return R.from_quat([q[1], q[2], q[3], q[0]])


def rotation_to_wxyz(r):
    x, y, z, w = r.as_quat()
    return [float(w),float(x),float(y),float(z)]
