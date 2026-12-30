#!/usr/bin/env python3
"""Run `python3 -m lidarslam map` on every simulated variant of a contract and judge it against the exact truth.

    python3 check_variants.py CONTRACT.json OUT_DIR [--bags BAG_ROOT] [--fail-on-change]
        [--markdown SUMMARY.md]

A variant's data is either `packed` (a compact_variant.py file in this repository, unpacked into OUT_DIR/bags) or a
`bag` under BAG_ROOT. For each variant: the odometry ATE against its truth (ate_exact.py) must not exceed baseline x
tolerance ratio; a result that differs from the baseline at all is flagged as changed (the runs are deterministic).
With --fail-on-change (the CI job, whose runner the baselines are from) a change of the contract's `change_m` or more,
better or worse, fails too: some faults lower the ATE. After an intended change, update the baselines.
The mean heading error must stay within the contract's `max_mean_heading_error_deg` of the truth, whatever the ATE does.
Exit status 1 if any variant fails or does not run."""
import argparse
import json
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ate_exact import errors, load_tum  # noqa: E402
from compact_variant import unpack  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('contract')
    ap.add_argument('out_dir')
    ap.add_argument('--bags', help='directory of the variant bags named by `bag`')
    ap.add_argument('--fail-on-change', action='store_true',
                    help='also fail when the ATE moves by the contract\'s change_m or more, in either direction')
    ap.add_argument('--markdown')
    a = ap.parse_args()
    c = json.loads(Path(a.contract).read_text())
    repo = Path(__file__).resolve().parents[2]
    ext = c['extrinsic_lidar2base_quat_xyzw_xyz']
    ratio = c['tolerance']['ratio']
    max_heading = c['tolerance'].get('max_mean_heading_error_deg')
    change = c['tolerance']['change_m'] if a.fail_on_change else None
    out = Path(a.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    rows, ok_all = [], True
    for v in c['variants']:
        run = out / v['name']
        if 'packed' in v:
            bag = out / 'bags' / v['name']
            if not bag.exists():
                unpack(repo / v['packed'], bag)
        else:
            if not a.bags:
                sys.exit(f"{v['name']}: the contract names a bag; pass --bags")
            bag = Path(a.bags) / v['bag']
        cmd = [sys.executable, '-m', 'lidarslam', 'map', str(bag),
               '--odometry-params', str(repo / c['odometry_params']), '--out', str(run),
               '-p', 'extrinsic_lidar2base_quat_xyzw_xyz:=[' + ','.join(map(str, ext)) + ']']
        for b in c['backend_params']:
            cmd += ['--backend-params', str(repo / b)]
        with open(out / f"{v['name']}.log", 'w') as log:
            code = subprocess.call(cmd, stdout=log, stderr=subprocess.STDOUT)
        est = run / 'odometry_tum.txt'
        if code != 0 or not est.exists():
            rows.append((v['name'], None, v['baseline_odometry_ate_m'], None, 'FAIL (no trajectory)'))
            ok_all = False
            continue
        err, heading = errors(load_tum(repo / v['truth']), load_tum(est), ext)
        rmse, heading = float((err ** 2).mean() ** .5), float(heading.mean())
        base = v['baseline_odometry_ate_m']
        if rmse > base * ratio:
            verdict = 'FAIL'
            ok_all = False
        elif change is not None and abs(round(rmse, 3) - base) >= change - 1e-9:
            verdict = f'FAIL (changed by {rmse - base:+.3f} m)'
            ok_all = False
        elif round(rmse, 3) != base:
            verdict = 'pass (changed)'
        else:
            verdict = 'pass'
        if max_heading is not None and not abs(heading) <= max_heading:
            verdict = ('' if verdict.startswith('pass') else verdict + ', ') + f'FAIL (heading {heading:+.2f} deg)'
            ok_all = False
        rows.append((v['name'], rmse, base, heading, verdict))
    md = [f"## Simulated variants: {c['name']}", '',
          f"Odometry ATE against the exact truth; fails above baseline x {ratio}"
          + (f', or when it moves by {change} m or more either way (if intended, update the baselines in the contract).'
             if change is not None else '.')
          + (f' The mean heading error must stay within {max_heading} deg.' if max_heading is not None else ''), '',
          '| variant | odometry ATE | baseline | mean heading error | verdict |', '|---|---:|---:|---:|---|']
    for name, rmse, base, heading, verdict in rows:
        md.append(f"| {name} | {'-' if rmse is None else f'{rmse:.3f} m'} | {base:.3f} m | "
                  f"{'-' if heading is None else f'{heading:+.2f} deg'} | {verdict} |")
    text = '\n'.join(md) + '\n'
    print(text)
    if a.markdown:
        Path(a.markdown).write_text(text)
    return 0 if ok_all else 1


if __name__ == '__main__':
    sys.exit(main())
