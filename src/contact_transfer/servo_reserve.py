"""Effort-aware position references for direct, unit-gear PD actuators."""
import numpy as np


class ServoReserve:
    """Shape the next position target using the compiled inner-loop servo.

    Requires a MujocoContactScene, which validates the transmission, gain
    model and bias. Torque-mode channels pass through unchanged. The actual
    actuator effort must still be audited from the native execution trace.
    """
    def __init__(self, scene, *, knee_fraction, limit_fraction,
                 back_calculation_s=None, recovery_s=None):
        if not 0 < knee_fraction < limit_fraction < 1:
            raise ValueError('Expected 0 < knee < limit < 1')
        model = scene.model
        active = scene.actuator_joint_indices
        mask = np.asarray(scene.actuator_modes)[active] == 'position'
        self.indices = active[mask]
        ids = scene.actuators[mask]
        if (not len(ids) or not model.actuator_forcelimited[ids].all()
                or not model.actuator_ctrllimited[ids].all()):
            raise ValueError('Expected bounded position servos')
        self.kp = model.actuator_gainprm[ids, 0]
        self.kd = -model.actuator_biasprm[ids, 2]
        self.lower, self.upper = model.actuator_ctrlrange[ids].T
        lo, hi = model.actuator_forcerange[ids].T
        if (not np.all(lo < 0.) or not np.all(hi > 0.)
                or not np.isfinite([lo,hi]).all()):
            raise ValueError('Expected finite signed servo effort bounds')
        self.positive, self.negative = hi, -lo
        self.knee = knee_fraction
        self.limit = limit_fraction
        self.offset = np.zeros(len(ids))
        self.blend = self.decay = 0.
        if back_calculation_s is not None or recovery_s is not None:
            dt = model.opt.timestep
            if (back_calculation_s is None or recovery_s is None
                    or not np.isfinite([dt,back_calculation_s,recovery_s]).all()
                    or not 0 < dt <= back_calculation_s <= recovery_s):
                raise ValueError('Expected step <= back-calculation time <= recovery time')
            self.blend, self.decay = dt/back_calculation_s, 1.-dt/recovery_s
        self.count = np.zeros(len(ids), dtype=int)
        self.peak = np.zeros(len(ids))
        self.max_change = np.zeros(len(ids))

    def apply(self, q, v, reference):
        i = self.indices
        # Back-calculate the rejected position increment and let it decay
        # when the constraint is inactive. Never edit the caller's reference.
        target = reference[i]+self.offset
        raw = self.kp * (target-q[i]) - self.kd * v[i]
        capacity = np.where(raw >= 0., self.positive, self.negative)
        magnitude = abs(raw)/capacity
        self.peak = np.maximum(self.peak, magnitude)
        changed = magnitude > self.knee
        if (not changed.any() and not self.offset.any()
                and np.all((target >= self.lower) & (target <= self.upper))):
            return reference
        self.count += changed
        width = self.limit-self.knee
        shaped = self.knee + width*np.tanh((magnitude[changed]-self.knee)/width)
        effort = np.copysign(shaped * capacity[changed], raw[changed])
        delta = np.zeros_like(raw)
        delta[changed] = (effort-raw[changed])/self.kp[changed]
        adjusted = np.clip(target+delta, self.lower, self.upper)
        predicted = self.kp*(adjusted-q[i]) - self.kd*v[i]
        if (np.any(predicted > self.limit*self.positive + 1.e-9)
                or np.any(predicted < -self.limit*self.negative - 1.e-9)):
            raise RuntimeError('Position and effort reserve constraints are incompatible')
        self.offset = self.decay*self.offset + self.blend*(adjusted-target)
        self.max_change = np.maximum(self.max_change, abs(adjusted-reference[i]))
        result = reference.copy()
        result[i] = adjusted
        return result

    def summary(self):
        return dict(indices=self.indices.tolist(), affected_samples=self.count.tolist(),
                    peak_requested_ratio=self.peak.tolist(), max_reference_change=self.max_change.tolist())


def check_effort(limits, trace):
    """Check every actuator sample including closure, wheel drive and release."""
    if (trace.torque.shape != (len(trace.time)-1,len(limits)) or
            not np.all(np.isfinite(trace.torque)) or not np.all(np.isfinite(limits) & (limits > 0))):
        raise ValueError('Expected a finite actuator effort trace and positive limits')
    values = abs(trace.torque)
    peak = np.max(values, axis=0)
    counts = (values >= limits-1.e-7).sum(axis=0)
    worst = int(np.argmax(peak/limits))
    return dict(passed=not bool(counts.any()), saturated_samples=counts.tolist(),
                max_ratio=float(peak[worst]/limits[worst]),
                limiting_joint=trace.metadata['joint_names'][worst],
                peak=peak.tolist(), limits=limits.tolist())
