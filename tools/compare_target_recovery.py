"""Replay a numerically rejected realization from its exact candidate prefix."""
import argparse
from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path
from time import process_time

from contact_transfer.full_pipeline import FullPlanner
from contact_transfer.conic_backends import ConicSettings
from contact_transfer.full_recording import load_key, write_json
from contact_transfer.full_scenario import FullTask, polish_keyframe
from contact_transfer.full_validation import Geometry, validate_keyframe
from contact_transfer.optimization import SolverSettings, TARGET_PROFILES
from export_full_recording import original_identity


def compare(folder, index, profiles, output, through=None):
    output.mkdir(parents=True, exist_ok=False)
    manifest = json.loads((folder/'planning-manifest.json').read_text())
    task = FullTask.load(manifest['task'], output/'task', configuration=manifest['configuration'])
    through = index if through is None else through
    if not 1 <= index <= through < len(task.keyframes):
        raise ValueError('Invalid target range')
    base = SolverSettings(**manifest['settings'])
    planner = FullPlanner(task, output/'planning', steps=manifest['steps'], settings=base,
                          source_settings=SolverSettings(**manifest['source_settings']),
                          conic_settings=ConicSettings(**manifest['conic_settings']),
                          refine_source=manifest['refine_source'])
    problem = planner.problem(manifest['types'], manifest['assignment'])
    geo = Geometry(problem, planner.scenes[problem.types, problem.assignment])
    path = folder/f'key{index-1}.npz'
    previous = load_key(path, original_identity(path))
    if (not validate_keyframe(problem, previous, planner.environment(problem, index-1))['passed']
            or geo.discover([previous.q])):
        raise ValueError('Previous keyframe rejected')
    problem.source(task.keyframes[index])
    rows = []
    for name in profiles:
        key = previous
        stages = []
        for k in range(index, through+1):
            suffix = '' if k == index else f'-{k}'
            cfg = replace(base, target_profile=name,
                          diagnostics_path=str(output/f'{name}{suffix}.json'))
            env = planner.environment(problem, k)
            stage = dict(passed=False)
            if k != index:
                stage['index'] = k
            begin = process_time()
            try:
                key = problem.keyframe(k, key, environment=env, settings=cfg)
                key = polish_keyframe(problem, key, env)
                check = validate_keyframe(problem, key, env)
                collisions = geo.discover([key.q])
                stage.update(passed=bool(check['passed'] and not collisions),
                             rho=key.rho, objective=key.objective, primal=key.primal_residual,
                             independent=check, violations=collisions, provenance=key.target_provenance)
            except RuntimeError as exc:
                stage.update(error=str(exc)[:350])
            stage['cpu_s'] = process_time()-begin
            stages.append(stage)
            print(name, k, stage['passed'], stage.get('error',''), stage.get('rho'), flush=True)
            if not stage['passed']:
                break
        row = dict(profile=name, **stages[0])
        if through > index:
            row['subsequent_keyframes'] = stages[1:]
            row['range_passed'] = all(s['passed'] for s in stages)
        rows.append(row)
        write_json(output/'results.json', dict(index=index, types=problem.types,
                   assignment=problem.assignment, task=manifest['task'],
                   previous_sha256=sha256(path.read_bytes()).hexdigest(), trials=rows))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--candidate', type=Path, required=True)
    parser.add_argument('--index', type=int, required=True)
    parser.add_argument('--through', type=int, help='Last keyframe to chain after a successful recovery')
    parser.add_argument('--profiles', nargs='+', choices=TARGET_PROFILES, default=TARGET_PROFILES)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.index < 1:
        parser.error('Provide a keyframe with a predecessor')
    compare(args.candidate, args.index, args.profiles, args.output, args.through)
