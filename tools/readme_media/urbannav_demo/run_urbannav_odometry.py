#!/usr/bin/env python3
# Copyright 2026 Sasaki
# All rights reserved.
#
# Software License Agreement (BSD 2-Clause Simplified License)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

r"""Run RKO-LIO with the sector consistency check over the UrbanNav-HK TST bag.

Writes one CSV row per odometry output: time, the scan's sector disagreement,
the rejected-sector mask and the pose (x, y, z, qx, qy, qz, qw). Needs the
``lidarslam`` Python package (``pip install ./core``) and the bag written by
``scripts/download_urbannav_hk.py``::

    python3 tools/readme_media/urbannav_demo/run_urbannav_odometry.py \
      ~/urbannav_dl/bag /tmp/urbannav_off.csv
    python3 tools/readme_media/urbannav_demo/run_urbannav_odometry.py \
      ~/urbannav_dl/bag /tmp/urbannav_on.csv --set sector_reject_disagreement=0.12
"""

from __future__ import annotations

import argparse
from pathlib import Path

from lidarslam.odometry import drive, load_parameters

import yaml

PARAMS = (Path(__file__).resolve().parents[3] / 'ros' / 'lidarslam' / 'param'
          / 'rko_lio_urbannav_hk.yaml')


def main(argv=None):
    """Run the odometry and write the CSV."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('bag', help='ROS 2 bag from scripts/download_urbannav_hk.py')
    parser.add_argument('out', type=Path, help='CSV to write')
    parser.add_argument('--params', default=str(PARAMS))
    parser.add_argument('--set', action='append', default=[], metavar='NAME=VALUE',
                        help='override a parameter (YAML value)')
    args = parser.parse_args(argv)
    params = load_parameters(args.params)
    params.update(point_to_plane_diagnostics=True, base_frame='base_link')
    for item in args.set:
        name, value = item.split('=', 1)
        params[name] = yaml.safe_load(value)
    count = 0
    with args.out.open('w', encoding='utf-8') as f:
        f.write('time,disagreement_m,rejected_sectors,x,y,z,qx,qy,qz,qw\n')

        def on_output(output, state):
            nonlocal count
            pose = ','.join(f'{v:.6f}' for v in output['pose'])
            f.write(f"{output['time_ns'] * 1e-9:.6f},{output['sector_disagreement']:.6f},"
                    f"{output.get('rejected_sectors', 0)},{pose}\n")
            count += 1

        drive(args.bag, params, on_output)
    print(f'wrote {count} odometry outputs to {args.out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
