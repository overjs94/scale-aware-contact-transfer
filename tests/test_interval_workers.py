"""A parallel solve must account for every original interval exactly once."""
from pathlib import Path

import pytest


def test_worker_merge_preserves_failure_and_order(tmp_path,monkeypatch):
    monkeypatch.syspath_prepend(str(Path('tools').resolve()))
    from benchmark_sequence import _merge_chunks
    folders=[tmp_path/'a',tmp_path/'b']
    for f in folders:
        f.mkdir()
    def report(k,passed):
        row=dict(index=k,passed=passed,total_cpu_s=1.+k,total_wall_s=3.+k,objective=.3)
        return dict(keyframes=3,backend='ci-ddp',intervals=[row])
    groups=[report(1,False),report(0,True)]
    (folders[1]/'interval0.npz').write_bytes(b'trajectory')
    with pytest.raises(ValueError,match='coverage'):
        _merge_chunks(tmp_path,groups,folders,[0,1,2])
    merged=_merge_chunks(tmp_path,groups,folders,[0,1])
    assert not merged['planned'] and 'objective' not in merged
    assert merged['total_cpu_s']==3. and merged['total_wall_s']==7.
    assert [r['index'] for r in merged['intervals']]==[0,1]
    assert (tmp_path/'interval0.npz').read_bytes()==b'trajectory'
    assert not (tmp_path/'interval1.npz').exists()
