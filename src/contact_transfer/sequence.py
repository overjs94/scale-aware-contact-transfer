"""Contact type and arm assignment optimization over supplied candidates."""

from dataclasses import dataclass, field
from itertools import product, permutations
import math


SEARCH_METHODS = ("exhaustive", "bounded", "best_bound")


def rejection_details(error):
    """Keep local solver failures distinct from physical feasibility claims."""
    from .optimization import NLPRejectedError
    exc = error
    while exc is not None:
        if isinstance(exc, NLPRejectedError):
            return dict(reason=str(error), classification='solver_rejected',
                        backend=exc.backend, status=exc.status, feasibility='undetermined')
        exc = exc.__cause__
    return dict(reason=str(error), classification='candidate_rejected')


@dataclass
class SequenceCandidate:
    types: tuple
    assignments: tuple
    keyframes: tuple
    transitions: tuple
    objective: float


@dataclass
class SequenceSearchResult:
    best: SequenceCandidate
    candidates: list
    failures: list
    pruned: list = field(default_factory=list)


def choose_sequence(
    allowed_types_by_arm,
    assignment_sequences,
    keyframe_solver,
    transition_solver,
    *,
    transition_weight=1.0,
    type_validator=None,
    require_full_geometry=True,
    transition_cost_lower_bound=None,
    search="bounded",
):
    """Compare nonlinear realizations for a finite set of discrete choices.

    Types index functional contacts. Assignments map contacts to physical arms.
    A lower bound applies to EACH interval for the specific realized endpoints.
    It does not bound other IK branches. In best_bound mode all keyframes are
    evaluated before transitions. Tie breaking always follows input order.
    """
    if search not in SEARCH_METHODS:
        raise ValueError("Unknown contact selection search")
    if not math.isfinite(transition_weight) or transition_weight < 0:
        raise ValueError("A finite nonnegative transition weight is required")
    if transition_cost_lower_bound is not None and not math.isfinite(transition_cost_lower_bound):
        raise ValueError("A finite interval bound is required")
    if search == "best_bound" and transition_cost_lower_bound is None:
        raise ValueError("Best-bound search requires an interval bound")

    allowed = tuple(tuple(opts) for opts in allowed_types_by_arm)
    assignments_list = [tuple(tuple(a) for a in seq) for seq in assignment_sequences]
    if not allowed or any(not opts or len(set(opts)) != len(opts) for opts in allowed):
        raise ValueError("Supply distinct alternatives for each contact")
    if not assignments_list or len(set(assignments_list)) != len(assignments_list):
        raise ValueError("Expected distinct assignment sequences")
    for seq in assignments_list:
        if not seq or len(seq) != len(assignments_list[0]):
            raise ValueError("All candidates require the same nonempty horizon")
        for a in seq:
            if len(a) != len(allowed) or len(set(a)) != len(a):
                raise ValueError("Assignments must cover all contacts and be injective")
    candidates, failures, pruned, queued = [], [], [], []
    incumbent = math.inf
    best_index = math.inf
    best = None
    bound = None if search == "exhaustive" else transition_cost_lower_bound

    def evaluate(item):
        nonlocal best, best_index, incumbent
        lower, index, types, assignments, keys, key_cost = item
        transitions = []
        partial = key_cost
        for k, (left, right) in enumerate(zip(keys, keys[1:])):
            remaining = len(keys) - 1 - k
            if bound is not None:
                lower = partial + transition_weight * remaining * bound
                # Include the weighted cost of every accepted interval in the
                # bound; a tie may still replace a later incumbent.
                if lower > incumbent + 1e-6:
                    pruned.append(
                        dict(
                            types=types,
                            assignments=assignments,
                            reason="Dominated cost bound for these realized keyframes; no physical infeasibility claim",
                            realized_keyframe_cost=key_cost,
                            completed_intervals=k,
                            incurred_weighted_transition_cost=partial - key_cost,
                            transition_cost_lower_bound=bound,
                            sequence_cost_lower_bound=lower,
                            incumbent_objective=incumbent,
                        )
                    )
                    return
            try:
                result = transition_solver(k, left, right, types, assignments)
                if require_full_geometry and not getattr(result, "full_geometry_checked", False):
                    raise RuntimeError("Transition lacks required full-geometry validation")
                if not math.isfinite(result.objective):
                    raise RuntimeError("Nonfinite transition objective")
            except RuntimeError as error:
                failures.append(
                    dict(
                        types=types,
                        assignments=assignments,
                        interval=k,
                        stage="transition",
                        **rejection_details(error),
                    )
                )
                return
            if bound is not None and result.objective < bound:
                # Invalid bound invalidates earlier cuts as well.
                raise ValueError("A realized transition violates the supplied lower bound")
            transitions.append(result)
            partial += transition_weight * result.objective
        value = key_cost + transition_weight * sum(t.objective for t in transitions)
        if not math.isfinite(value):
            raise ValueError("Nonfinite sequence objective")
        candidate = SequenceCandidate(types, assignments, keys, tuple(transitions), value)
        candidates.append(candidate)
        if (value, index) < (incumbent, best_index):
            best, incumbent, best_index = candidate, value, index

    pairs = ((t, a) for t in product(*allowed) for a in assignments_list)
    for index, (types, assignments) in enumerate(pairs):
        if type_validator is not None and not type_validator(types):
            failures.append(
                dict(
                    types=types,
                    assignments=assignments,
                    stage="hardware",
                    reason="Type validator rejected this combination",
                )
            )
            continue
        keys = []
        try:
            for k, assignment in enumerate(assignments):
                key = keyframe_solver(k, types, assignment, keys[-1] if keys else None)
                if not math.isfinite(key.objective):
                    raise RuntimeError("Nonfinite keyframe objective")
                keys.append(key)
        except RuntimeError as error:
            failures.append(
                dict(
                    types=types,
                    assignments=assignments,
                    keyframe=k,
                    stage="keyframe",
                    **rejection_details(error),
                )
            )
            continue
        cost = sum(key.objective for key in keys)
        item = (
            cost + transition_weight * (len(keys) - 1) * (bound or 0.0),
            index,
            types,
            assignments,
            tuple(keys),
            cost,
        )
        if search == "best_bound":
            queued.append(item)
        else:
            evaluate(item)
    for item in sorted(queued, key=lambda row: (row[0], row[1])):
        evaluate(item)
    if best is None:
        raise RuntimeError(f"no accepted sequence among {len(failures)} attempted candidates")
    return SequenceSearchResult(best, candidates, failures, pruned)


def injective_assignments(contacts, arms):
    if contacts > arms:
        return []
    return list(permutations(range(arms), contacts))
