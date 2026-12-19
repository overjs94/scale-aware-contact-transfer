"""Non-real-time, shrinking-horizon CITO with native MuJoCo feedback.

The initial whole interval and every suffix use the same implicit DDP
solver. The simulation is paused for each new plan and geometry check.
"""
from dataclasses import replace
from time import perf_counter, process_time

import numpy as np

from .full_execution import FullEpisode, reference_geometry
from .full_recording import write_json, atomic_npz
from .full_validation import validate_feedback_horizon


def measured_state(controller, mj, model, data, prior):
    q, v = [], []
    for arm, robot in zip(controller.problem.specs, controller.problem.robots):
        for name in robot.joint_names:
            j = mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT, arm['id']+'_'+name)
            if j < 0:
                raise ValueError('Missing measured robot joint '+name)
            q.append(data.qpos[model.jnt_qposadr[j]])
            v.append(data.qvel[model.jnt_dofadr[j]])
    qo, vo = controller.object_measurement(mj, model, data)
    obj = controller.problem.task_definition.object
    for quat in getattr(obj, 'quaternion_slices', (slice(3,7),)):
        if qo[quat] @ prior[controller.problem.system.object_q][quat] < 0.:
            qo[quat] *= -1.
    return np.r_[q, qo, v, vo]


class ShrinkingHorizon:
    def __init__(self, solver, interval, output, *, stride=4):
        self.solver, self.interval, self.output = solver, interval, output
        if not 0 < stride < len(solver.controls):
            raise ValueError('At least one interior feedback update required')
        self.knots = list(range(stride, len(solver.controls), stride))
        self.log = []

    def summary(self):
        return dict(updates=self.log, expected_knots=self.knots,
                    all_applied=len(self.log)==len(self.knots) and all(r['applied'] for r in self.log),
                    real_time=False, clock='optimized initial grid, held fixed for feedback',
                    initial_and_suffix_solver='implicit constrained DDP',
                    feedback='measured robot and free object q,v before servo command')

    def __call__(self, controller, mj, model, data, t):
        if len(self.log) == len(self.knots):
            return
        ep = controller.episode
        i = self.interval
        k = self.knots[len(self.log)]
        old = ep.trajectories[i]
        trigger = ep.preparation+ep.offsets[i]+sum(old.dt[:k])
        if t < trigger:
            return
        record = dict(knot=k, time=float(t), remaining=len(old.dt)-k, applied=False)
        self.log.append(record)
        start, cpu = perf_counter(), process_time()
        try:
            measurement = measured_state(controller, mj, model, data, old.q[k])
            delta = measurement-np.r_[old.q[k], old.v[k]]
            record.update(q_error_inf=float(np.max(abs(delta[:old.q.shape[1]]))),
                          v_error_inf=float(np.max(abs(delta[old.q.shape[1]:]))))
            solver = self.solver
            sol, primal = solver.solve(k, measurement)
            Q, V, U, H, ap, P = solver.fields
            if getattr(solver, 'batch_readout', False):
                sol.prepare([Q,V,U,H,*ap.values(),*(p for seq in P.values() for p in seq)])
            q = np.asarray(sol.value(Q)).reshape(Q.shape).T
            v = np.asarray(sol.value(V)).reshape(V.shape).T
            tau = np.asarray(sol.value(U)).reshape(U.shape).T
            dt = np.asarray(sol.value(H)).reshape(-1)
            impulses = {name: np.array([np.asarray(sol.value(p)).reshape(-1) for p in seq])
                        for name,seq in P.items()}
            apertures = {name: np.asarray(sol.value(a)).reshape(-1) for name,a in ap.items()}
            horizon = replace(old, q=q, v=v, tau=tau, dt=dt, impulses=impulses,
                              apertures=apertures, full_geometry_checked=False)
            audit = validate_feedback_horizon(ep.problem,horizon,ep.contacts_by_interval[i],
                                              k,measurement)
            record.update(optimization_s=perf_counter()-start, optimization_cpu_s=process_time()-cpu,
                          independent=audit, primal=primal, iterations=sol.stats()['iter_count'],
                          composite_objective=float(sol.value(solver.opti.f)),
                          max_impulse_change=float(max(np.max(abs(impulses[n][k:]-old.impulses[n][k:]))
                                                       for n in impulses)))
            if (not audit['passed'] or np.max(abs(dt-old.dt)) > 1e-9
                    or np.max(abs(q[-1]-ep.keyframes[i+1].q)) > 2e-5):
                raise RuntimeError('Feedback horizon rejected')
            # The measured root is an NLP boundary only. Splice the tracking
            # target at the existing desired q,v for a C1 servo reference.
            atomic_npz(self.output/f'feedback-{k}.npz', measurement=measurement,
                       q=q[k:],v=v[k:],tau=tau[k:],dt=dt[k:],
                       **{'impulse_'+n:a[k:] for n,a in impulses.items()})
            q[:k+1], v[:k+1] = old.q[:k+1], old.v[:k+1]
            trajectories = list(ep.trajectories)
            trajectories[i] = replace(horizon, dt=old.dt.copy())
            updated = FullEpisode(ep.problem, ep.keyframes, trajectories, ep.contacts_by_interval,
                                  reference_dt=ep.reference_dt, force_feedforward=ep.force_feedforward,
                                  jaw_force_fraction=ep.jaw_force_fraction)
            geometry = reference_geometry(updated, controller.scene)
            record.update(geometry_passed=geometry['passed'], reference_id=updated.reference_identity)
            if not geometry['passed']:
                raise RuntimeError('Feedback reference collision')
            controller.episode = updated
            record['applied'] = True
        except Exception as exc:
            record.update(reason=str(exc), last=self.solver.history[-1:])
            raise
        finally:
            record.update(seconds=perf_counter()-start, cpu_seconds=process_time()-cpu)
            write_json(self.output/'feedback.json',self.summary())
