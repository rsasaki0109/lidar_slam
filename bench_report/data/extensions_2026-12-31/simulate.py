"""examples/extensions/look_alike_loops.py on the simulated drives of tools/low_overlap_loop_bench.

    python3 bench_report/data/extensions_2026-12-31/simulate.py crossing,backside,retrace,aisles,aisles_long 500-503

One JSON line per drive: the ATE [m] and loops of the backend without and with the extension, and how many of
the extension's loops are wrong (over 0.5 m or 5 deg from the truth).
"""
import json
import multiprocessing
from pathlib import Path
import sys
import tempfile

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / 'tools/low_overlap_loop_bench'), str(ROOT / 'examples/extensions')]
import run  # noqa: E402
import sim  # noqa: E402


def drive(job):
    from look_alike_loops import LookAlikeLoops
    from scipy.spatial.transform import Rotation

    from lidarslam import _core
    from lidarslam.extension import Extensions
    family, seed = job
    simulated, row = sim.make_drive(family, seed), {'family': family, 'seed': seed}
    plain = _core.BackendPipeline

    def with_extension(*args):
        pipeline = plain(*args)
        Extensions([LookAlikeLoops()]).attach(pipeline)
        return pipeline

    for name, pipeline in (('search', plain), ('extension', with_extension)):
        _core.BackendPipeline = pipeline
        try:
            with tempfile.TemporaryDirectory() as out:
                poses, edges, _ = run.backend(simulated, Path(out), {})
                csv = Path(out) / 'proposed_loop_edges.csv'
                proposed = np.loadtxt(csv, delimiter=',', skiprows=1, ndmin=2) if pipeline is not plain else []
        finally:
            _core.BackendPipeline = plain
        wrong = 0
        for loop in proposed:
            relative = np.eye(4)
            relative[:3, 3], relative[:3, :3] = loop[3:6], Rotation.from_quat(loop[6:]).as_matrix()
            metres, degrees = run.pose_error(relative, simulated.truth, int(loop[0]), int(loop[1]))
            wrong += metres > 0.5 or degrees > 5.0
        row[name] = {'ate': round(run.ate(poses, simulated.truth), 3), 'loops': len(edges),
                     'proposed_in': len(proposed), 'wrong': int(wrong)}
    return row


if __name__ == '__main__':
    first, last = map(int, sys.argv[2].split('-'))
    jobs = [(family, seed) for family in sys.argv[1].split(',') for seed in range(first, last + 1)]
    with multiprocessing.get_context('spawn').Pool(2) as pool:
        for result in pool.imap(drive, jobs):
            print(json.dumps(result), flush=True)
