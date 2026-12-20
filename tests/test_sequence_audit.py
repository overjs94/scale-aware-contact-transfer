import importlib.util
from pathlib import Path
import numpy as np
import pytest

spec=importlib.util.spec_from_file_location('report_sequences',Path('tools/report_sequences.py'))
audit=importlib.util.module_from_spec(spec)
spec.loader.exec_module(audit)


@pytest.mark.parametrize('field',['initial_sha256','steps','nx','ng','structure','method'])
def test_pair_rejects_changed_inputs(field):
    row=dict(index=0,steps=4,initial_sha256='abc',nx=9,ng=6,method='motion_cost',
             structure=dict(formulation='fixed_mode_to',unresolved_cells={}))
    a=dict(support='Panda',source={},intervals=[row])
    audit.check_pair(a,a)
    with pytest.raises(ValueError,match=field):
        audit.check_pair(a,dict(a,intervals=[dict(row,**{field:'different'})]))


def test_repeat_check_includes_impulses(tmp_path):
    a,b=tmp_path/'trial',tmp_path/'repeat'
    for d in (a,b):
        d.mkdir()
        np.savez(d/'interval0.npz',q=[.5],impulse_left=[.1])
    assert audit.compare_decisions(a,b,1)==0.
    np.savez(b/'interval0.npz',q=[.5],impulse_left=[.11])
    with pytest.raises(ValueError,match='impulse_left'):
        audit.compare_decisions(a,b,1)
