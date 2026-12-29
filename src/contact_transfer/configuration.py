"""Validated task policies, separate from mechanical models and solver options."""
from copy import deepcopy
from dataclasses import asdict, dataclass, field, fields
import json
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class SourcePolicy:
    representation: str = 'single_point'
    site_file: str | None = None
    mu: float = .8
    normal_max_N: float = 2.
    patch_half_size_m: float = .001
    position_radius_m: float = .0005
    normal_radius: float = 0.
    geometry_weight: float = 0.
    failure_policy: str = 'error'


@dataclass(frozen=True)
class TargetPolicy:
    robustness_enabled: bool = True
    gripper_geometry: str = 'fixed_surface'
    point_geometry: str = 'fixed_after_first'
    normal_geometry: str = 'fixed_surface'
    position_radius_m: float = .015
    first_point_patch_half_size_m: float = .012
    normal_radius: float = .1
    characteristic_length_m: float = .6
    posture_weight: float = .01
    rho_min: float = .1
    gripper_force_fraction: float = 1.


@dataclass(frozen=True)
class TransitionPolicy:
    stationary_solver: str = 'condensed'
    configuration_update: str = 'independent_midpoint'
    support_activation_distance_m: float = .03
    point_tangent_half_size_m: float = .0002
    support_gap_hermite_bounds: bool = False
    terminal_support_transitions: tuple = ()
    opening_dwell_s: float = .8


TORQUE_INTEGRATIONS = ('sampled','pmi','pmi_eigen','pmi_root','pmi_root_eigen')


@dataclass(frozen=True)
class ExecutionPolicy:
    control_mode: str = 'impedance_feedforward'
    jaw_force_fraction: float = .7
    reference_dt_s: float = .02
    reference_projection_limit_rad: float = .02
    physics_dt_s: float = .001
    joint_k: float = 40.
    joint_d: float = 8.
    motion_k: tuple = (40.,40.,40.,3000.,3000.,3000.)
    motion_d: tuple = (2.,2.,2.,40.,40.,40.)
    force_k: float = .25
    force_i: float = 1.
    force_d: tuple = (2.,2.,2.,40.,40.,40.)
    admittance_mass: tuple = (.2,.2,.2,2.,2.,2.)
    admittance_damping: tuple = (4.,4.,4.,40.,40.,40.)
    torque_integration: str = 'sampled'
    online_allocation: bool = False
    allocation_dt_s: float = .02
    disturbance_filter_s: float = .08
    object_acceleration_k: float = 100.
    object_acceleration_d: float = 20.
    # The operating envelope is explicit and distinct from the hardware limit.
    allocation_grip_fraction: float = .6
    adaptive_jaw_force: bool = False
    jaw_reserve_factor: float = 1.25
    jaw_target_max_fraction: float = .8
    jaw_target_rate_N_s: float = 40.
    release_duration_s: float = 0.
    point_force_filter_s: float = .01
    allocation_profile: str = "knot"
    point_friction_fraction: float = 1.
    allocation_kernel: str = "sparse"
    separation_damping_Ns_m: float = 0.


@dataclass(frozen=True)
class DisturbancePolicy:
    validation_fraction: float = .5
    kind: str = 'rigid_wrench'
    source_scales: tuple = (.001, .001, .001, .05, .05, .05)
    target_scales: tuple = (.15, .15, .15, 1., 1., 1.)
    body_weights: tuple = ()
    base_frame: str = 'base'


@dataclass(frozen=True)
class TaskConfiguration:
    formulation_mode: str = 'declared_extension'
    source: SourcePolicy = field(default_factory=SourcePolicy)
    target: TargetPolicy = field(default_factory=TargetPolicy)
    transition: TransitionPolicy = field(default_factory=TransitionPolicy)
    execution: ExecutionPolicy = field(default_factory=ExecutionPolicy)
    disturbance: DisturbancePolicy = field(default_factory=DisturbancePolicy)
    feature_phase_modes: dict = field(default_factory=dict)
    default_types: tuple = ()
    schema_version: int = 1
    object_case: str | None = None
    allowed_contact_types: dict = field(default_factory=dict)

    def __post_init__(self):
        if not isinstance(self.allowed_contact_types, dict) or any(
                not isinstance(opts, (list,tuple)) or not opts
                or any(kind not in ('P','G') for kind in opts) or len(set(opts)) != len(opts)
                for opts in self.allowed_contact_types.values()):
            raise ValueError('Provide a nonempty list of distinct P/G alternatives per group')
        if self.object_case is not None:
            if (not isinstance(self.object_case,str) or not self.object_case
                    or not self.object_case.replace('_','').isalnum()):
                raise ValueError('Expected a packaged object case name')
        s, t, e, d = self.source, self.transition, self.execution, self.disturbance
        target=self.target
        if self.formulation_mode not in {'declared_extension','manuscript_literal'}:
            raise ValueError('Unsupported formulation_mode')
        if target.gripper_geometry!='fixed_surface' or target.point_geometry!='fixed_after_first' or target.normal_geometry!='fixed_surface':
            raise ValueError('This task adapter implements fixed G surfaces/normals and held P material sites; another policy requires a regrasp adapter')
        if t.stationary_solver not in {'condensed','cito'}:
            raise ValueError('Unsupported stationary_solver')
        if not isinstance(target.robustness_enabled,bool) or (not target.robustness_enabled and target.rho_min!=0):
            raise ValueError('Nominal target ablation requires robustness_enabled=false and rho_min=0')
        if self.schema_version != 1:
            raise ValueError('Unsupported framework configuration schema')
        positive = [s.mu, s.normal_max_N, s.patch_half_size_m,
                    t.support_activation_distance_m, t.point_tangent_half_size_m,
                    t.opening_dwell_s, e.reference_dt_s, e.reference_projection_limit_rad,e.physics_dt_s,target.position_radius_m,target.first_point_patch_half_size_m,target.characteristic_length_m]
        if isinstance(e.point_force_filter_s, bool) or not isinstance(e.point_force_filter_s, (int, float)):
            raise ValueError('Expected a finite point force filter time in seconds')
        nonnegative = [e.point_force_filter_s, s.position_radius_m, s.normal_radius, s.geometry_weight,e.joint_k,e.joint_d,e.force_k,e.force_i,target.normal_radius,target.posture_weight,target.rho_min]
        if not np.isfinite(positive + nonnegative).all() or min(positive) <= 0 or min(nonnegative) < 0:
            raise ValueError('Invalid task policy bounds')
        if s.failure_policy not in {'error', 'geometric_prior'}:
            raise ValueError('Source failure_policy must be error or geometric_prior')
        if s.representation not in {'single_point','functional_group_sites'}:
            raise ValueError('Unsupported source representation')
        if s.representation=='functional_group_sites' and (not isinstance(s.site_file,str) or not s.site_file):
            raise ValueError('Functional source groups require an explicit site_file')
        from .discretization import SCHEMES
        if t.configuration_update not in SCHEMES:
            raise ValueError('Unsupported configuration_update')
        if not np.isfinite(e.release_duration_s) or e.release_duration_s < 0:
            raise ValueError('release_duration_s must be finite and nonnegative')
        if e.torque_integration not in TORQUE_INTEGRATIONS:
            raise ValueError('Unsupported torque_integration')
        if e.control_mode not in {'impedance_feedforward', 'hybrid_feedback', 'hybrid_feedforward'}:
            raise ValueError('Unsupported control_mode')
        if not 0 < e.jaw_force_fraction <= 1:
            raise ValueError('jaw_force_fraction must be in (0, 1]')
        if not np.isfinite(target.gripper_force_fraction) or not 0<target.gripper_force_fraction<=1:
            raise ValueError('Target gripper operating fraction must be in (0,1]')
        if (not np.isfinite(e.separation_damping_Ns_m) or e.separation_damping_Ns_m < 0 or
                (e.separation_damping_Ns_m and (not e.online_allocation or e.control_mode != "hybrid_feedback"))):
            raise ValueError("Separation damping requires a nonnegative gain and online hybrid feedback")
        if e.allocation_kernel not in ("sparse", "numpy", "eigen"):
            raise ValueError("Unsupported allocation kernel")
        if e.allocation_profile == "compliant" and e.allocation_kernel == "sparse":
            raise ValueError("Compliant allocation requires numpy or eigen")
        if e.allocation_profile not in ("knot", "tracking", "compliant"):
            raise ValueError("Unknown allocation profile")
        if (isinstance(e.point_friction_fraction, bool) or not isinstance(e.point_friction_fraction, (int,float))
                or not 0 < e.point_friction_fraction <= 1):
            raise ValueError("Point friction fraction must be in (0,1]")
        if not e.online_allocation and (
            e.allocation_kernel != "sparse" or e.allocation_profile != "knot" or e.point_friction_fraction != 1
        ):
            raise ValueError("Tracking and friction reserve require online allocation")
        if not isinstance(e.online_allocation,bool) or not isinstance(e.adaptive_jaw_force,bool):
            raise ValueError('Online allocation and adaptive jaw switches must be boolean')
        if not np.isfinite([e.allocation_dt_s,e.disturbance_filter_s,e.object_acceleration_k,e.object_acceleration_d,e.allocation_grip_fraction,e.jaw_reserve_factor,e.jaw_target_max_fraction,e.jaw_target_rate_N_s]).all() or min(e.allocation_dt_s,e.disturbance_filter_s,e.jaw_target_rate_N_s)<=0 or min(e.object_acceleration_k,e.object_acceleration_d)<0:
            raise ValueError('Invalid online allocation gains/times')
        if not 0<e.allocation_grip_fraction<=1 or not 0<e.jaw_target_max_fraction<=1 or e.jaw_reserve_factor<1:
            raise ValueError('Invalid gripper operating envelope')
        if e.adaptive_jaw_force and (not e.online_allocation or e.jaw_force_fraction>e.jaw_target_max_fraction or e.allocation_grip_fraction*e.jaw_reserve_factor>e.jaw_target_max_fraction+1e-12):
            raise ValueError('Adaptive jaw targets must cover the allocation envelope plus reserve within their declared maximum')
        if e.online_allocation and not e.adaptive_jaw_force and e.allocation_grip_fraction>e.jaw_force_fraction:
            raise ValueError('Fixed jaw command must cover the online allocation budget')
        for vector in (e.motion_k,e.motion_d,e.force_d,e.admittance_mass,e.admittance_damping):
            if len(vector)!=6 or not np.isfinite(vector).all() or min(vector)<0:raise ValueError('Controller vectors need six finite nonnegative entries')
        if min(e.admittance_mass)<=0:raise ValueError('Admittance mass must be positive')
        if d.kind not in {'rigid_wrench', 'body_weighted_wrench', 'base_force_joint_torque'}:
            raise ValueError('Unsupported disturbance image')
        if not np.isfinite(d.validation_fraction) or not 0<d.validation_fraction<=1:
            raise ValueError('Validation disturbance must lie within the optimized margin')
        dimension = 4 if d.kind == 'base_force_joint_torque' else 6
        if any(len(v) != dimension or not np.isfinite(v).all() or min(v) <= 0
               for v in (d.source_scales, d.target_scales)):
            raise ValueError('Disturbance scales need the declared dimension and positive values')
        if d.kind == 'body_weighted_wrench' and (not d.body_weights or not np.isfinite(d.body_weights).all()):
            raise ValueError('Weighted-body disturbance needs finite body_weights')
        if any(mode not in {'holding', 'unloaded', 'released'}
               for modes in self.feature_phase_modes.values() for mode in modes.values()):
            raise ValueError('Unknown feature phase mode')
        if any(len(pair) != 2 for pair in t.terminal_support_transitions):
            raise ValueError('Terminal support transitions need from/to phase pairs')
        if any(kind not in {'P','G'} for kind in self.default_types):raise ValueError('Full-task default types must be P/G')

    def to_dict(self):
        data = asdict(self)
        # Preserve existing schema-v1 task fingerprints for the original servo.
        if self.execution.separation_damping_Ns_m == 0:
            data["execution"].pop("separation_damping_Ns_m")
        if self.execution.allocation_kernel == "sparse":
            data["execution"].pop("allocation_kernel")
        if self.execution.allocation_profile == "knot":
            data["execution"].pop("allocation_profile")
        if self.execution.point_friction_fraction == 1:
            data["execution"].pop("point_friction_fraction")
        if self.execution.release_duration_s == 0.:
            data['execution'].pop('release_duration_s')
        if self.execution.torque_integration == 'sampled':
            data['execution'].pop('torque_integration')
        return data


def _merge(base, override):
    result = deepcopy(base)
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(result.get(key), dict):
            result[key] = _merge(result[key], value)
        else:
            result[key] = deepcopy(value)
    return result


def configuration_from_dict(data):
    data = deepcopy(data)
    if 'default_types' in data:data['default_types']=tuple(data['default_types'])
    unknown = set(data) - {f.name for f in fields(TaskConfiguration)}
    if unknown:
        raise ValueError(f'Unknown framework configuration keys: {sorted(unknown)}')
    for name, cls in [('source', SourcePolicy),('target',TargetPolicy), ('transition', TransitionPolicy),
                      ('execution', ExecutionPolicy), ('disturbance', DisturbancePolicy)]:
        if name in data:
            section=data[name]
            for key,value in section.items():
                if isinstance(value,list):section[key]=tuple(tuple(v) if isinstance(v,list) else v for v in value)
            data[name] = cls(**section)
    return TaskConfiguration(**data)


def load_task_configuration(task_id, override=None):
    path = Path(__file__).with_name('scenarios') / 'framework_profiles.json'
    profiles = json.loads(path.read_text())
    data = profiles['tasks'].get(task_id)
    if data is None:
        raise ValueError(f'No configured task adapter: {task_id}')
    data = _merge(profiles['defaults'], data)
    if override is not None:
        data = _merge(data, json.loads(Path(override).read_text()) if isinstance(override, (str, Path)) else override)
    config = configuration_from_dict(data)
    if config.object_case is not None and task_id != 'box':
        raise ValueError('Only the free box adapter supports packaged object variants')
    return config


def task_configuration(task):
    """Synthetic test systems may intentionally have no task adapter."""
    return getattr(task, 'configuration', None) or TaskConfiguration()


def contact_phase_mode(phase, feature):
    return getattr(feature, 'phase_modes', {}).get(
        phase, 'released' if phase == 'released' else 'unloaded' if phase == 'unload' else 'holding')
