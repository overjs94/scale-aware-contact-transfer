"""Numerical recovery is local to the coupled target stage."""
from types import SimpleNamespace
import pytest
from contact_transfer.optimization import NLPRejectedError, SolverSettings, coupled_target_attempt
from contact_transfer.sequence import choose_sequence


def test_retry_keeps_cpu_budget_and_records_the_rejection(monkeypatch):
    times = iter([0., 7.])
    monkeypatch.setattr('time.process_time', lambda: next(times))
    settings = SolverSettings(target_profile='retry-monotone', diagnostics_path='key.json',
                              options={'ipopt.max_cpu_time': 30., 'expand': False})
    calls = []
    def realize(cfg):
        calls.append(cfg)
        if len(calls) == 1:
            raise NLPRejectedError('ipopt', 'Error_In_Step_Computation')
        return SimpleNamespace(target_provenance={'optimization_vertex_count': 8})
    key = coupled_target_attempt(settings.for_target(), realize)
    assert calls[0].options['ipopt.mu_strategy'] == 'adaptive'
    assert calls[1].options == {'ipopt.mu_strategy': 'monotone',
                                'ipopt.max_cpu_time': 23., 'expand': False}
    assert calls[1].diagnostics_path == 'key.retry.json'
    assert key.target_provenance['first_attempt_status'] == 'Error_In_Step_Computation'
    assert key.target_provenance['optimization_vertex_count'] == 8
    assert settings.options == {'ipopt.max_cpu_time': 30., 'expand': False}


@pytest.mark.parametrize('profile,status,expected', [
    ('base', 'Error_In_Step_Computation', 1),
    ('retry-monotone', 'Error_In_Step_Computation', 2),
    ('retry-monotone', 'Infeasible_Problem_Detected', 1),
    ('retry-monotone', 'Maximum_CpuTime_Exceeded', 1)])
def test_failure_is_never_an_accepted_solution(profile, status, expected):
    calls = []
    def fail(settings):
        calls.append(settings)
        raise NLPRejectedError('ipopt', status)
    with pytest.raises(NLPRejectedError):
        coupled_target_attempt(SolverSettings(target_profile=profile).for_target(), fail)
    assert len(calls) == expected


def test_sequence_reports_numerically_unresolved_choices():
    def key(k, types, assignment, previous):
        if types == ('G',):
            try:
                raise NLPRejectedError('ipopt', 'Error_In_Step_Computation')
            except NLPRejectedError as exc:
                raise RuntimeError('unavailable candidate') from exc
        return SimpleNamespace(objective=0.)
    result = choose_sequence([['G','P']], [((0,),)], key, None)
    assert result.best.types == ('P',)
    failure, = result.failures
    assert failure['feasibility'] == 'undetermined'
    assert failure['status'] == 'Error_In_Step_Computation'
