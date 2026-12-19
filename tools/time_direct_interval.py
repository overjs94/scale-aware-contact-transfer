"""Cold, paired initial CITO timing. No physical trials are counted here."""
import argparse
from pathlib import Path
from time import perf_counter, process_time

import numpy as np

from export_full_recording import load_recorded_plan
from contact_transfer.full_pipeline import scenario_solver_settings
from contact_transfer.full_recording import write_json
from contact_transfer.full_trajectory import solve_interval
from contact_transfer.implicit_ddp import ImplicitDDP


def run(root, task, index, output, method, batch_readout=False):
    output.mkdir(parents=True, exist_ok=False)
    problem, keys, intervals, _, _ = load_recorded_plan(root,task,model_directory=output/'models')
    if not 0 <= index < len(intervals) or np.allclose(keys[index].q,keys[index+1].q):
        raise ValueError('Expected a moving interval')
    settings = scenario_solver_settings()
    direct = ImplicitDDP(batch_readout=batch_readout) if method=='ci-ddp' else None
    record = dict(task=task,index=index,method=method,batch_readout=batch_readout,seed='smooth',steps=len(intervals[index].dt))
    wall,cpu = perf_counter(),process_time()
    try:
        result,_,check = solve_interval(problem,index,keys[index],keys[index+1],settings,
                                         steps=record['steps'],seed_method='smooth',
                                         interval_solver=direct,timings=record)
        record.update(total_cpu_s=process_time()-cpu,total_wall_s=perf_counter()-wall)
        if not check['passed'] or result.continuation['initial_seed']!='smooth':
            raise RuntimeError('Cold trial did not pass')
        record.update(objective=result.objective, independent=check, primal=result.primal_residual,
                      iterations=result.continuation['motion_iterations'],
                      feasibility_iterations=result.continuation.get('feasibility_initialization',{}).get('iterations',0))
        np.savez_compressed(output/'trajectory.npz', q=result.q,v=result.v,tau=result.tau,dt=result.dt,
                            **{'impulse_'+key:value for key,value in result.impulses.items()},
                            **{'aperture_'+key:value for key,value in result.apertures.items()})
    except Exception as error:
        record.update(failure=str(error),total_cpu_s=process_time()-cpu,total_wall_s=perf_counter()-wall)
        raise
    finally:
        write_json(output/'timing.json',record)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,default=Path('docs/validation/research_2026-11-24/plans'))
    parser.add_argument('--task', choices=('panel','assembly','box'), required=True)
    parser.add_argument('--index',type=int,required=True)
    parser.add_argument('--method',choices=('ipopt','ci-ddp'),required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--batch-readout',action='store_true',
                        help='Batch DDP residual and trajectory evaluation after the final solve')
    args = parser.parse_args()
    if args.batch_readout and args.method=='ipopt':
        parser.error('--batch-readout requires a DDP-based method')
    run(args.root,args.task,args.index,args.output,args.method,args.batch_readout)
