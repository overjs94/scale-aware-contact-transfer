"""Complete-task candidate search, accepted stage recording and controlled ablations."""
from pathlib import Path
from time import perf_counter
import numpy as np
from scipy.spatial.transform import Rotation
from .full_scenario import FullTask,FullProblem,polish_keyframe,point_pose_ik
from .full_scene import build_scene,support_contacts
from .full_validation import Geometry,numeric_contact,support_patch_contains,validate_keyframe,validate_interval
from .full_trajectory import interval_contacts,solve_interval,initial_interval,phase_mode
from .full_execution import FullEpisode,reference_geometry,run_full_episode
from .full_assessment import assess
from .full_recording import fingerprint,save_key,load_key,save_interval,load_interval,write_json,archive_manifest_matches
from .contracted import numerical_pose_ik
from .optimization import SolverSettings,SolverUnavailableError,backend_available
from .provenance import planning_manifest,stage_identity,content_identity,model_manifest
from .configuration import task_configuration
from .conic_backends import ConicSettings
from .sequence import choose_sequence,injective_assignments,rejection_details


ABLATIONS=('full','no_source_refinement','fixed_contact_types','no_target_robustness','fixed_path','no_arm_force_feedforward','contact_disabled','external_push')


class PlanningInputsChanged(ValueError):
    """Abort a mixed-version study without scoring it as a rejected candidate."""


def scenario_solver_settings(max_iterations=1000,verbose=False,solver_cpu_seconds=180.,backend='ipopt'):
    # Separate objective/KKT convergence from physical primal feasibility.
    # Degenerate contact witnesses can have nonunique dual multipliers; an
    # acceptable solve must still meet 1e-6 unscaled constraint violation and
    # every final independent unrelaxed dynamics/contact gate.
    if backend!='ipopt':return SolverSettings(backend=backend,tolerance=1e-6,max_iterations=max_iterations,verbose=verbose,options={'expand':False})
    return SolverSettings(tolerance=1e-6,max_iterations=max_iterations,verbose=verbose,options={'expand':False,'ipopt.max_cpu_time':float(solver_cpu_seconds),'ipopt.mu_strategy':'adaptive','ipopt.mu_init':1e-5,'ipopt.bound_push':1e-8,'ipopt.bound_frac':1e-8,'ipopt.slack_bound_push':1e-8,'ipopt.slack_bound_frac':1e-8,'ipopt.acceptable_tol':1e-4,'ipopt.acceptable_constr_viol_tol':1e-6,'ipopt.acceptable_compl_inf_tol':1e-4,'ipopt.acceptable_dual_inf_tol':1e-3,'ipopt.acceptable_obj_change_tol':1e-6,'ipopt.acceptable_iter':8})


def source_solver_settings(max_iterations=1000,backend='ipopt',*,expand=None):
    # Small source moments need stricter cone feasibility than a trajectory's
    # global KKT acceptable-stop profile. Physical validation remains unscaled.
    # SX expansion is qualified only on the source IPOPT problem. Keep MX
    # for the much larger joint-pose and contact-implicit trajectory graphs.
    options={'expand':backend=='ipopt' if expand is None else expand}
    if backend=='ipopt':options.update({'ipopt.constr_viol_tol':1e-10,'ipopt.compl_inf_tol':1e-9,'ipopt.acceptable_iter':0,'ipopt.max_cpu_time':180.})
    return SolverSettings(tolerance=1e-9,acceptance_tolerance=2e-8,max_iterations=max_iterations,backend=backend,options=options)


def fixed_identity_report(selected):
    """Restrict the reused plan to its actual deterministic baseline candidate."""
    from copy import deepcopy
    report = deepcopy(selected)
    types, assignment = report['selected_types'], report['selected_assignment']
    winner, = [c for c in report['accepted_candidates']
               if c['types'] == types and c['assignment'] == assignment]
    report.update(selection_executed=False, selection_search='identity_control',
                  selection_method='Same hardware and assignment as selected full run',
                  candidate_count=1, accepted_candidates=[winner], rejections=[], pruned_candidates=[],
                  allowed_contact_types={name:[kind] for name,kind in zip(report['allowed_contact_types'],types)},
                  screening=dict(unique_ik_requests=0,reused_ik_requests=0),
                  planning_wall_time_s=None, stage_cache_counts=dict(cached=0,fresh=0),
                  continuous_plan_reused=True, new_target_solver_executed=False,
                  reuse_reason='The supplied fixed candidate is identical to the full winner',
                  solver_timing_comparison_valid=False)
    return report


class FullPlanner:
    def __init__(self,task,directory,*,steps=16,max_steps=64,refine_source=True,settings=None,progress=print,keyframe_archive=None,interval_archive=None,conic_settings=None,source_settings=None):
        from .equation_contract import require_literal_task
        require_literal_task(task)
        self.task=task;self.directory=Path(directory);self.directory.mkdir(parents=True,exist_ok=True);self.steps=steps;self.refine_source=refine_source;self.settings=settings or scenario_solver_settings();self.progress=progress;self.problems={};self.identities={};self.scenes={};self.ledger=[];self.timings=[];self.keyframe_archive=None if keyframe_archive is None else Path(keyframe_archive)
        self.max_steps=max_steps;self.interval_archive=None if interval_archive is None else Path(interval_archive);self.conic_settings=conic_settings or ConicSettings();self.source_settings=source_settings or source_solver_settings(backend=self.settings.backend)
        if not isinstance(steps,int) or steps<2 or max_steps<steps:raise ValueError('Require 2 <= steps <= max_steps')
        if not backend_available(self.settings.backend):raise SolverUnavailableError(f'Selected NLP solver {self.settings.backend} is unavailable')
        self._ik_screen = {}
        self._ik_hits = 0
    def current_identity(self,p):
        identity=self.identities[(p.types,p.assignment)]
        if fingerprint(p,self.settings,self.steps)!=identity:
            raise PlanningInputsChanged('Planning inputs changed during this planner lifetime; reload the task and construct a new FullPlanner')
        return identity
    def problem(self,types,assignment):
        index=(tuple(types),tuple(assignment))
        if index not in self.problems:
            folder=self.directory/(''.join(types)+'_'+''.join(map(str,assignment)))
            p=FullProblem.create(self.task,folder,types,assignment,refine_source=self.refine_source,
                                 source_settings=self.source_settings,conic_settings=self.conic_settings)
            identity=fingerprint(p,self.settings,self.steps)
            write_json(folder/'planning-manifest.json',planning_manifest(p,self.settings,self.steps))
            scene=build_scene(p,folder/'planning-scene.xml')
            self.preflight(p)
            # A failed screen must not become a successful cache hit on retry.
            self.problems[index]=p
            self.identities[index]=identity
            self.scenes[index]=scene
        return self.problems[index]
    def preflight(self,p):
        """Local IK screening only: retain numerical rejection, no global infeasibility claim."""
        # Each initially independent assembly body must balance its complete
        # six-dimensional task-load image. One/two unilateral point sites have
        # wrench-map rank at most three/five, for every choice of positions.
        # This structural rejection precedes the local numerical IK screen.
        from .structural import free_body_span_failures
        required=p.task_load(self.task.keyframes[0]['object_q'])
        if not self.task.configuration.target.robustness_enabled or self.task.configuration.target.rho_min==0:
            from types import SimpleNamespace
            required=SimpleNamespace(nominal=required.nominal,E=np.zeros((len(required.nominal),0)))
        for failure in free_body_span_failures(self.task.object,self.task.features,p.types,required):
            raise RuntimeError(f'Structurally insufficient contact-type wrench span on free {failure["body"]}: maximum rank {failure["maximum_rank"]}<{failure["required_rank"]} before assembly')
        for index,key in enumerate(self.task.keyframes):
            for i,(f,r,frame,spec) in enumerate(zip(self.task.features,p.robots,p.frames,p.specs)):
                # A fixed nominal site can be unreachable even when its
                # permitted patch is feasible. A supplied branch hint goes
                # straight to the coupled target solve and independent gates.
                if str(index) in spec.get('posture_hints',{}):continue
                T=self.task.object.fk(key['object_q'],f.frame);goal=np.eye(4);goal[:3,3]=T[:3,3]+T[:3,:3]@f.surface
                from .contacts import contact_basis
                goal[:3,:3]=T[:3,:3]@(contact_basis(f.normal)@np.diag([1.,-1.,-1.]) if p.types[i]=='G' else Rotation.align_vectors(np.array([-f.normal]),np.array([f.tool_rotation[:,2]]))[0].as_matrix()@f.tool_rotation)
                # Only this single-arm, fixed-seed IK call is separable.
                # Never reuse a joint feasibility or geometry certificate here.
                normal=T[:3,:3]@f.normal
                token=content_identity([model_manifest(r),frame,p.types[i],goal,normal,
                                        spec['q_initial']],namespace='ik-screen')
                if token in self._ik_screen:
                    self._ik_hits+=1
                    error=self._ik_screen[token]
                    if error is not None:raise RuntimeError(error)
                    continue
                try:
                    if p.types[i]=='P':point_pose_ik(r,frame,goal[:3,3],normal,spec['q_initial'])
                    else:numerical_pose_ik(r,frame,goal,spec['q_initial'])
                except RuntimeError as exc:
                    self._ik_screen[token]=str(exc)
                    raise
                self._ik_screen[token]=None
    def environment(self,p,k):
        q=np.r_[np.zeros(p.system.object_q.start),self.task.keyframes[k]['object_q']]
        return tuple(c for c in support_contacts(p,self.task.keyframes[k]['phase'],self.steps) if abs(numeric_contact(p,c,q)[0])<=2e-5 and support_patch_contains(p,c,q))
    def keyframe(self,k,types,assignment,previous):
        p=self.problem(types,assignment);identity=stage_identity(self.current_identity(p),'keyframe',k,previous=previous);env=self.environment(p,k);path=p.directory/f'key{k}.npz';start=perf_counter();cached=False
        try:key=load_key(path,identity);cached=True
        except (FileNotFoundError,ValueError):
            self.progress(f'{self.task.id} {types}/{assignment}: key {k} {self.task.keyframes[k]["id"]}',flush=True);self.settings.diagnostics_path=str(p.directory/f'key{k}-failure.json');key=self.archived_key(p,k,env,previous)
            if key is None:key=p.keyframe(k,previous,environment=env,settings=self.settings)
            else:cached='independently_revalidated_archive'
        key=polish_keyframe(p,key,env);check=validate_keyframe(p,key,env);geometry=Geometry(p,self.scenes[(tuple(types),tuple(assignment))]);violations=geometry.discover([key.q]);write_json(p.directory/f'key{k}-validation.json',dict(independent=check,geometry_violations=violations,source=key.source,target_provenance=key.target_provenance,endpoint_polish_max_rad=key.endpoint_polish_max_rad))
        if not check['passed'] or violations:
            np.savez_compressed(p.directory/f'key{k}-unaccepted.npz',q=key.q,positions=key.positions,rotations=key.rotations,reactions=key.reactions,torques=key.torques,rho=key.rho,accepted=False);raise RuntimeError(f'Key {k} independent/geometry rejected; see {p.directory}')
        if cached is not True:save_key(path,key,identity)
        self.timings.append(dict(types=types,assignment=assignment,stage='keyframe',index=k,cache_hit=cached,wall_time_s=perf_counter()-start));return key
    def archived_key(self,p,k,environment,previous):
        """Explicit reuse of earlier optimized keyframes; no archive is trusted as a certificate.

        A caller must opt in. Require byte-identical mechanical URDFs, matching
        source mode/task goal, current trust-region/force-mode feasibility and a
        fresh native/Clarabel/geometry gate. Moving intervals are recomputed.
        This is recorded as cache reuse, never a new NLP timing measurement.
        """
        if self.keyframe_archive is None:return None
        import json,hashlib
        folder=self.keyframe_archive/p.directory.name;path=folder/f'key{k}.npz'
        if not archive_manifest_matches(folder,self.current_identity(p)):return None
        goal=self.task.keyframes[k]
        if k>0 and self.task.posture_reference_rule=='previous_keyframe':return None
        if goal.get('freeze_posture') or goal.get('freeze_holding_posture'):return None
        if not path.exists():return None
        for robot in p.full_robots:
            other=folder/robot.path.name
            if not other.exists() or other.read_bytes()!=robot.path.read_bytes():raise RuntimeError('Archive mechanical URDF mismatch')
        with np.load(path,allow_pickle=False) as a:old_identity=json.loads(str(a['metadata_json']))['identity']
        key=load_key(path,old_identity);goal=self.task.keyframes[k]
        if self.task.posture_reference_rule=='sequential_ik_branch':
            reference=p.branch_reference(k)[:p.system.object_q.start]
            if key.target_provenance.get('posture_reference_rule')!='sequential_ik_branch' or key.posture_reference is None or np.max(abs(key.posture_reference-reference))>2e-5 or np.max(abs(key.q[:p.system.object_q.start]-reference))>self.task.posture_trust_radius_rad+2e-5:return None
        if goal.get('retreat_m',.06 if goal['phase'] in {'released','release_leg'} else 0.)!=getattr(key,'retreat_m',.06 if key.phase in {'released','release_leg'} else 0.):return None
        if key.phase!=goal['phase'] or np.max(abs(key.q[p.system.object_q]-goal['object_q']))>2e-5 or key.source.get('source_refinement_enabled')!=self.refine_source:return None
        if set(key.environment_reactions)!=set(c.name for c in environment):raise RuntimeError('Archive support-candidate mismatch')
        if previous is not None and goal['phase']==previous.phase and goal.get('retreat_m',.06 if goal['phase'] in {'released','release_leg'} else 0.)==getattr(previous,'retreat_m',.06 if previous.phase in {'released','release_leg'} else 0.) and np.array_equal(goal['object_q'],previous.q[p.system.object_q]) and set(c.name for c in environment)==set(previous.environment_reactions):return p.keyframe(k,previous,environment=environment,settings=self.settings)
        policy=task_configuration(self.task).target
        if key.rho<policy.rho_min:return None
        prior=p.source(goal);objective=-key.rho;active={s.group_id:s for s in key.interfaces}
        for i,(f,cap,spec,r,qs) in enumerate(zip(self.task.features,p.capabilities,p.specs,p.robots,p.system.q_slices)):
            mode=phase_mode(goal['phase'],f)
            if (f.id in active)!=(mode!='released') or f.id in active and active[f.id].force_enabled!=(mode=='holding'):raise RuntimeError('Archive contact force mode mismatch')
            if mode=='released':continue
            delta=key.positions[i]-prior['positions'][i];normal=1-key.rotations[i,:,2]@prior['normals'][i]
            if np.linalg.norm(delta)>policy.position_radius_m+1e-8 or normal>policy.normal_radius+1e-8:raise RuntimeError('Archive leaves current transferred-prior trust region')
            if previous is not None and np.max(abs(key.positions[i]-previous.positions[i]))>2e-5:raise RuntimeError('Archive changes held material contact')
            reference=p.branch_reference(k)[qs] if self.task.posture_reference_rule=='sequential_ik_branch' else spec['q_initial'];span=np.maximum(r.upper-r.lower,1e-3);objective+=np.sum(delta**2)/policy.characteristic_length_m**2+normal+policy.posture_weight*np.sum(((key.q[qs]-reference)/span)**2)
        key.objective=float(objective);key.source=prior['record'];key.archive_provenance=dict(path=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),original_formulation_identity=old_identity,mechanical_URDFs_byte_identical=True,source_and_trust_region_rechecked=True);write_json(p.directory/f'key{k}-archive.json',key.archive_provenance);return key
    def transition(self,k,left,right,types,assignments):
        assignment=assignments[k]
        if any(tuple(a)!=tuple(assignment) for a in assignments):raise RuntimeError('Online physical arm/tool reassignment is not supported')
        p=self.problem(types,assignment);identity=stage_identity(self.current_identity(p),'interval',k,left=left,right=right);path=p.directory/f'interval{k}.npz';contacts=interval_contacts(p,k,left,self.steps);start=perf_counter();cached=False
        try:r=load_interval(path,identity);cached=True
        except (FileNotFoundError,ValueError):
            r=self.archived_interval(p,k,left,right)
            if r is not None:cached='independently_revalidated_archive'
            else:
                attempts=[];nodes=self.steps
                while True:
                    self.progress(f'{self.task.id} {types}/{assignment}: CITO interval {k} / {nodes} nodes',flush=True);self.settings.diagnostics_path=str(p.directory/f'interval{k}-failure.json');attempt_start=perf_counter()
                    try:r,contacts,_=solve_interval(p,k,left,right,self.settings,steps=nodes)
                    except RuntimeError as error:
                        attempts.append(dict(nodes=nodes,accepted=False,reason=str(error),wall_time_s=perf_counter()-attempt_start));write_json(p.directory/f'interval{k}-mesh-attempts.json',attempts)
                        if nodes*2>self.max_steps:raise
                        nodes*=2;continue
                    attempts.append(dict(nodes=nodes,accepted=True,wall_time_s=perf_counter()-attempt_start));write_json(p.directory/f'interval{k}-mesh-attempts.json',attempts);break
        contacts=interval_contacts(p,k,left,len(r.dt))
        if np.max(abs(r.q[[0,-1]]-np.array([left.q,right.q])))>2e-5:raise RuntimeError('Interval endpoints differ from current keyframes')
        independent=validate_interval(p,r,contacts)
        if not independent['passed']:raise RuntimeError('Cached/fresh CITO failed native independent checks')
        # Retain a successful mechanical solve even if dense geometry rejects
        # it. This archive is explicitly uncertified and never a cache hit.
        save_interval(p.directory/f'interval{k}-mechanics-only.npz',r,identity)
        local=FullEpisode(p,(left,right),(r,),(contacts,));geometry=reference_geometry(local,self.scenes[(tuple(types),tuple(assignment))]);write_json(p.directory/f'interval{k}-validation.json',dict(independent=independent,reference_geometry=geometry))
        if not geometry['passed']:raise RuntimeError(f'Interval {k} reference geometry rejected; see {p.directory}')
        r.full_geometry_checked=True
        if cached is not True:save_interval(path,r,identity)
        self.timings.append(dict(types=types,assignment=assignment,stage='transition',index=k,cache_hit=cached,wall_time_s=perf_counter()-start));return r
    def archived_interval(self,p,k,left,right):
        """Explicit migration only where the changed sliding-norm branch is absent.

        Robot contacts must stick throughout and there can be no environment
        contact. Thus the physical constraints/objective are unchanged by the
        smoothing update. Check the current endpoints, native equations,
        capabilities and dense geometry again before reusing any result.
        """
        if self.interval_archive is None:return None
        import json,hashlib
        folder=self.interval_archive/p.directory.name;path=folder/f'interval{k}.npz'
        if not archive_manifest_matches(folder,self.current_identity(p)):return None
        if not path.exists():return None
        with np.load(path,allow_pickle=False) as a:old_identity=json.loads(str(a['metadata_json']))['identity']
        r=load_interval(path,old_identity);contacts=interval_contacts(p,k,left,len(r.dt))
        duration=self.task.keyframes[k+1]['time']-self.task.keyframes[k]['time'];h=duration/len(r.dt)
        if not np.isfinite(r.dt).all() or min(r.dt)<.9*h-1e-8 or max(r.dt)>1.1*h+1e-8:return None
        if r.objective_mode in {'stationary_contact_conic_QP','stationary_dwell_conic_QP'} and not np.allclose(r.dt,h,atol=1e-10,rtol=1e-8):return None
        for c in contacts:
            previous_coordinates=r.continuation.get('per_contact_force_coordinates',{}).get(c.name,dict(coordinates=r.contact_force_coordinates,tangent_ratio_regularization=0.))
            if previous_coordinates!=dict(coordinates=c.force_coordinates or r.contact_force_coordinates,tangent_ratio_regularization=c.tangent_ratio_regularization):return None
        same_friction_model=r.friction_speed_model=='huber_norm' and r.friction_speed_smoothing==1e-6
        sticking_only=all(c.robot_index is not None and (c.capability.kind!='P' or len(c.sticking_steps)==len(r.dt)) for c in contacts)
        moving_object=np.max(abs(left.q[p.system.object_q]-right.q[p.system.object_q]))>1e-8
        from .discretization import resting_update
        update=task_configuration(self.task).transition.configuration_update
        expected_update=update if moving_object else resting_update(update)
        if r.configuration_update!=expected_update or not r.full_geometry_checked or not (same_friction_model or sticking_only):return None
        for robot in p.full_robots:
            other=folder/robot.path.name
            if not other.exists() or other.read_bytes()!=robot.path.read_bytes():raise RuntimeError('Interval archive mechanical URDF mismatch')
        if r.q.shape[1]!=p.system.nq or np.max(abs(r.q[[0,-1]]-np.array([left.q,right.q])))>2e-5:return None
        check=validate_interval(p,r,contacts)
        if not check['passed']:return None
        write_json(p.directory/f'interval{k}-archive.json',dict(path=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),original_formulation_identity=old_identity,sliding_norm_branch_absent=sticking_only,identical_friction_regularization=same_friction_model,mechanical_URDFs_byte_identical=True,current_independent=check));return r
    def search(self,*,fixed=False,forced_types=None,forced_assignment=None,search='bounded'):
        start=perf_counter();given=tuple(forced_types or self.task.configuration.default_types)
        if fixed and (len(given)!=len(self.task.features) or any(kind not in f.allowed_types for kind,f in zip(given,self.task.features))):raise ValueError('Fixed baseline types must be explicitly configured and hardware compatible')
        if forced_types is not None:
            if len(given)!=len(self.task.features) or any(kind not in f.allowed_types for kind,f in zip(given,self.task.features)):raise ValueError('Counterfactual types must be hardware-compatible task candidates')
            fixed=True
        if forced_assignment is not None and sorted(forced_assignment)!=list(range(len(self.task.arms))):raise ValueError('Counterfactual assignment must be injective')
        allowed=[(kind,) for kind in given] if fixed else [tuple(sorted(f.allowed_types)) for f in self.task.features]
        if len(allowed)!=len(self.task.arms):
            raise ValueError('Full scene requires one modeled arm per contact group')
        if forced_assignment is not None:assignments=[tuple(forced_assignment)]
        elif fixed:assignments=[tuple(range(len(allowed)))]
        else:assignments=injective_assignments(len(allowed),len(self.task.arms))
        sequences=[tuple(a for _ in self.task.keyframes) for a in assignments]
        def key(k,types,assignment,previous):
            try:return self.keyframe(k,types,assignment,previous)
            except PlanningInputsChanged:
                raise
            except (RuntimeError,ValueError) as error:
                self.ledger.append(dict(types=types,assignment=assignment,keyframe=k,accepted=False,**rejection_details(error)));write_json(self.directory/'candidate-ledger.json',self.ledger);raise RuntimeError(str(error)) from error
        def transition(k,left,right,types,assignments):
            try:return self.transition(k,left,right,types,assignments)
            except PlanningInputsChanged:
                raise
            except (RuntimeError,ValueError) as error:
                self.ledger.append(dict(types=types,assignment=assignments[0],interval=k,accepted=False,**rejection_details(error)));write_json(self.directory/'candidate-ledger.json',self.ledger);raise RuntimeError(str(error)) from error
        try:result=choose_sequence(allowed,sequences,key,transition,transition_cost_lower_bound=0.,search=search)
        finally:write_json(self.directory/'stage-timings.json',self.timings)
        for problem in self.problems.values():
            self.current_identity(problem)
        p=self.problem(result.best.types,result.best.assignments[0])
        contacts=tuple(interval_contacts(p,k,left,len(r.dt)) for k,(left,r) in enumerate(zip(result.best.keyframes,result.best.transitions)))
        episode=FullEpisode(p,result.best.keyframes,result.best.transitions,contacts)
        report=dict(selection_executed=not fixed,candidate_count=int(np.prod([len(a) for a in allowed]))*len(sequences),rejections=result.failures,pruned_candidates=result.pruned,transition_cost_bound_scope='Nonnegative interval objective conditional on each realized keyframe sequence; not a global IK bound',selected_types=result.best.types,selected_assignment=result.best.assignments[0],objective=result.best.objective,objective_definition='sum keyframe geometry/posture minus robustness plus sum interval motion costs; no type penalty',planning_wall_time_s=perf_counter()-start,source_refinement_enabled=self.refine_source,source_certificates=[k.source for k in result.best.keyframes],target_keyframe_margins=[key.rho for key in episode.keyframes],target_methods=[getattr(key,'target_provenance',{}) for key in episode.keyframes],actual_interval_nodes=[len(r.dt) for r in episode.trajectories],solver_configuration={k:v for k,v in vars(self.settings).items() if k not in {'diagnostics_path','verbose'}},stage_cache_counts=dict(cached=sum(bool(t['cache_hit']) for t in self.timings),fresh=sum(not t['cache_hit'] for t in self.timings)),all_keyframes_optimized=True,all_intervals_cito_optimized=all(r.objective_mode=='motion_cost' for r in episode.trajectories),all_moving_object_intervals_cito_optimized=all(
                        r.objective_mode=='motion_cost' or np.allclose(
                            r.q[:,p.system.object_q],r.q[0,p.system.object_q],atol=2e-5,rtol=0)
                        for r in episode.trajectories),interval_methods=[r.objective_mode for r in episode.trajectories],keyframes=len(episode.keyframes),intervals=len(episode.trajectories),restricted_contact_candidates=True,sampled_geometry=True,continuous_certificate=False,configuration_update=[r.configuration_update for r in episode.trajectories],manuscript_literal_equations_passed=False,extension='free articulated object' if self.task.id=='box' else 'two independent floating bodies and equal/opposite inter-object contacts' if self.task.id=='assembly' else None,full_paper_pipeline_executed=False,selection_search=search,
                      selection_method='Finite contact-type and injective assignment search with fixed hardware across keyframes',
                      allowed_contact_types={f.id:list(opts) for f,opts in zip(self.task.features,allowed)},
                      screening=dict(unique_ik_requests=len(self._ik_screen),reused_ik_requests=self._ik_hits),
                      globally_optimal=False,
                      accepted_candidates=[dict(types=c.types,assignment=c.assignments[0],
                          keyframe_costs=[x.objective for x in c.keyframes],
                          transition_costs=[x.objective for x in c.transitions],
                          objective=c.objective) for c in result.candidates])
        if report['candidate_count']!=len(result.candidates)+len(result.failures)+len(result.pruned):
            raise RuntimeError('Incomplete discrete search accounting')
        from .equation_contract import audit_episode
        contract=audit_episode(episode);report.update(equation_contract=contract,manuscript_literal_equations_passed=contract['manuscript_literal_equations_passed'],full_paper_pipeline_executed=contract['full_paper_pipeline_executed'],source_solver_configuration={k:v for k,v in vars(self.source_settings).items() if k not in {'diagnostics_path','verbose'}})
        if self.task.configuration.formulation_mode=='manuscript_literal' and not contract['manuscript_literal_equations_passed']:
            write_json(self.directory/'equation-contract-rejection.json',contract)
            raise RuntimeError('Independent manuscript literal equation gate rejected the plan')
        if forced_types is not None:report.update(selection_method='forced hardware-compatible counterfactual; continuous optimization executed',forced_types=list(given),forced_assignment=list(assignments[0]))
        elif fixed:report['selection_method']='supplied fixed type/assignment candidate'
        write_json(self.directory/'selection.json',report);return episode,report


def run_task(task_id,directory,*,variants=ABLATIONS,steps=16,max_steps=64,settings=None,progress=print,web_directory=None,keyframe_archive=None,interval_archive=None,accepted_full=None,configuration=None,conic_settings=None,source_settings=None,selection_search='bounded',workcell=None):
    out=Path(directory);task=FullTask.load(task_id,out/'task',configuration=configuration,workcell=workcell);write_json(out/'resolved-task-configuration.json',task.configuration.to_dict());results={};full_episode,full_selection=(None,None) if accepted_full is None else accepted_full;recordings=[]
    if accepted_full is not None and (out/'ablation-results.json').exists():results=__import__('json').loads((out/'ablation-results.json').read_text())['variants']
    for variant in variants:
        folder=out/variant;folder.mkdir(parents=True,exist_ok=True);start=perf_counter()
        try:
            if variant in {'full','no_source_refinement','fixed_contact_types','no_target_robustness'}:
                variant_task=task
                if variant=='no_target_robustness':
                    from dataclasses import replace
                    variant_task=replace(task,configuration=replace(task.configuration,target=replace(task.configuration.target,robustness_enabled=False,rho_min=0.)))
                write_json(folder/'resolved-task-configuration.json',variant_task.configuration.to_dict())
                reused=False;selection=None
                if full_episode is not None and variant=='no_source_refinement':
                    from copy import copy,deepcopy
                    comparison=[];other=copy(full_episode.problem);other.refine_enabled=False;new_sources=[];identical=True
                    for goal in task.keyframes:
                        refined=full_episode.problem.source(goal);unrefined=other.source(goal);delta=max(float(np.max(abs(refined['positions']-unrefined['positions']))),float(np.max(abs(refined['normals']-unrefined['normals']))));comparison.append(dict(keyframe=goal['id'],maximum_prior_difference=delta,full=refined['record'],without_refinement=unrefined['record']));new_sources.append(unrefined['record']);identical=identical and delta<=1e-12
                    write_json(folder/'source-equivalence.json',dict(identical=identical,keyframes=comparison))
                    if identical:
                        episode=FullEpisode(other,full_episode.keyframes,full_episode.trajectories,full_episode.contacts_by_interval);selection=deepcopy(full_selection);selection.update(source_refinement_enabled=False,source_certificates=new_sources,continuous_plan_reused=True,reuse_reason='Identical transferred geometric priors at every keyframe; source forces are never transferred',new_target_solver_executed=False,solver_timing_comparison_valid=False);reused=True
                if full_episode is not None and variant=='fixed_contact_types' and tuple(full_episode.problem.types)==tuple(task.configuration.default_types) and tuple(full_episode.problem.assignment)==tuple(range(len(task.features))):
                    episode=full_episode
                    selection=fixed_identity_report(full_selection)
                    reused=True
                if variant=='fixed_contact_types':
                    # Fixing the discrete candidate set does not change an
                    # individual candidate's continuous problem. Reuse only
                    # records with the exact formulation identity; the normal
                    # cache loader and fresh native gates still run below.
                    import re,shutil
                    for cached in (out/'full/planning').glob('*/*.npz'):
                        if re.fullmatch(r'(key|interval)\d+\.npz',cached.name):
                            target=folder/'planning'/cached.parent.name/cached.name;target.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(cached,target)
                if not reused:
                    archive=None if keyframe_archive is None else Path(keyframe_archive)/task_id/variant/'planning';previous_intervals=None if interval_archive is None else Path(interval_archive)/task_id/variant/'planning';planner=FullPlanner(variant_task,folder/'planning',steps=steps,max_steps=max_steps,settings=settings,refine_source=variant!='no_source_refinement',progress=progress,keyframe_archive=archive,interval_archive=previous_intervals,conic_settings=conic_settings,source_settings=source_settings)
                    if variant in {'no_target_robustness','no_source_refinement'} and full_episode is not None:
                        episode,selection=planner.search(forced_types=full_episode.problem.types,forced_assignment=full_episode.problem.assignment)
                        selection.update(controlled_candidate_fixed_to_full=True,only_ablation=variant)
                    else:episode,selection=planner.search(fixed=variant=='fixed_contact_types',search=selection_search)
                if reused:write_json(folder/'plan-origin.json',dict(planning_directory=str(full_episode.problem.directory),independent_native_validation_required=True,reason=selection['reuse_reason']))
                if variant=='full':full_episode,full_selection=episode,selection
            else:
                if full_episode is None:raise RuntimeError('This controlled ablation requires an accepted complete full-method plan')
                episode=full_episode;selection=full_selection
                if variant=='fixed_path':
                    from copy import deepcopy
                    rs=[];cs=[]
                    for k,(left,right) in enumerate(zip(episode.keyframes[:-1],episode.keyframes[1:])):
                        nodes=len(episode.trajectories[k].dt);contacts=interval_contacts(episode.problem,k,left,nodes);r=initial_interval(episode.problem,k,left,right,nodes,float(episode.trajectories[k].dt.sum()),contacts);r.objective_mode='fixed_path_force_allocation';rs.append(r);cs.append(contacts)
                    episode=FullEpisode(episode.problem,episode.keyframes,rs,cs)
                    selection=deepcopy(full_selection);selection.update(interval_methods=[r.objective_mode for r in rs],all_intervals_cito_optimized=False,all_moving_object_intervals_cito_optimized=False,fixed_path_same_phase_durations=True,sequence_objective_comparable=False,objective=None)
                elif variant=='no_arm_force_feedforward':episode=FullEpisode(episode.problem,episode.keyframes,episode.trajectories,episode.contacts_by_interval,force_feedforward=False)
            disturbances=()
            load_certificate=None
            if variant=='external_push':
                from .certified_disturbance import physical_hold,schedule_membership
                first=episode.trajectories[0]
                if np.max(abs(first.q-first.q[0]))>1e-8:raise ValueError('Inside-margin external_push requires a stationary optimized first interval; use the explicit keyframe probe for a moving task')
                problem=episode.problem;key=episode.keyframes[0];check=validate_keyframe(problem,key);rho=min(key.rho,check['frozen_conic']['rho'])
                if not check['passed'] or rho<=0:raise RuntimeError('No positive independently certified optimized margin for the external load')
                scene=build_scene(problem,folder/'force-target-scene.xml');policy=problem.task_definition.configuration.disturbance
                coefficient=np.zeros(problem.task_load(key.q[problem.system.object_q]).E.shape[1]);coefficient[2 if policy.kind=='base_force_joint_torque' else 5]=policy.validation_fraction*rho
                duration=float(first.dt.sum());disturbances=physical_hold(problem,key,scene,coefficient,start=episode.preparation+.2*duration,duration=.6*duration,ramp=.1*duration)
                load_certificate=schedule_membership(problem,key.q[problem.system.object_q],disturbances,rho,scene)
                if not load_certificate['inside']:raise RuntimeError('Refusing external load outside the optimized reference-pose certificate')
            trace,controller,scene,geometry=run_full_episode(episode,folder/'native',contacts_enabled=variant!='contact_disabled',allow_reduced_baseline=variant=='fixed_path',disturbances=disturbances,progress=lambda t,total:progress(f'{task_id}/{variant}: native {t:.0f}/{total:.1f}s',flush=True) if int(t)%5==0 else None);report=assess(episode,trace,controller,scene,geometry=geometry);report.update(variant=variant,selection=selection,full_variant_pipeline_executed=variant=='full',all_intervals_cito_optimized=variant!='fixed_path' and all(r.objective_mode=='motion_cost' for r in episode.trajectories),interval_methods=[r.objective_mode for r in episode.trajectories],fixed_path_integration_residuals=[validate_interval(episode.problem,r,c) for r,c in zip(episode.trajectories,episode.contacts_by_interval)] if variant=='fixed_path' else None)
            from .equation_contract import audit_episode
            contract=audit_episode(episode);report.update(equation_contract=contract,full_framework_pipeline_certified=contract['full_framework_stage_execution'] and bool(report['execution_passed']),full_paper_pipeline_executed=variant=='full' and contract['full_paper_pipeline_executed'])
            report['external_disturbance_certificate']=load_certificate
            recordings.append((episode,trace,report,scene,variant))
        except PlanningInputsChanged:
            raise
        except (RuntimeError,ValueError) as error:report=dict(variant=variant,execution_passed=False,full_variant_pipeline_executed=False,failure=str(error))
        report['trial_wall_time_s']=perf_counter()-start;report['new_physical_trial_executed']='engine' in report;write_json(folder/'result.json',report)
        # Independent controlled trials may run in separate Python workers.
        # Merge only this worker's result under a task-local lock.
        import fcntl,json
        with (out/'.ablation-results.lock').open('w') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX)
            if accepted_full is not None and (out/'ablation-results.json').exists():results=json.loads((out/'ablation-results.json').read_text())['variants']
            results[variant]=report;write_json(out/'ablation-results.json',dict(task=task_id,variants=results,nominal_trials_per_variant=1,statistical_success_rate_claimed=False))
        if web_directory is not None and recordings and recordings[-1][-1]==variant:
            from .full_view import export_full
            e,t,r,s,v=recordings[-1];export_full(e,t,r,s,web_directory,variant=v,ablation_results=results)
            import json
            for path in Path(web_directory).joinpath('data').glob('full_'+task_id+'*.json'):
                existing=json.loads(path.read_text());existing['report']['ablation_results']=results;write_json(path,existing,compact=True)
    if web_directory is not None:
        from .full_view import export_full
        if accepted_full is not None and (out/'ablation-results.json').exists():results=json.loads((out/'ablation-results.json').read_text())['variants']
        for episode,trace,report,scene,variant in recordings:export_full(episode,trace,report,scene,web_directory,variant=variant,ablation_results=results)
    return results
