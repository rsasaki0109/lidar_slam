"""IMU samples as OUT/<name>.npy: seconds, gyro (rad/s), accelerometer (as recorded).

  get_imu.py OUT --spires SEQUENCE ...      downloads raw/imu.csv of Oxford Spires sequences
  get_imu.py OUT --bags PREFIX BAG_DIR ...  reads /nclt/imu of converted NCLT bags (OUT/PREFIX<name>.npy)
"""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import sys

import numpy as np

BASE = 'https://huggingface.co/datasets/ori-drs/oxford_spires_dataset/resolve/main/sequences'


def spires(out, name):
    if (out / f'{name}.npy').is_file():
        return
    csv = out / f'{name}.csv'
    subprocess.run(['curl', '-sS', '-L', '--fail', '--retry', '5', '-m', '600', '-o', csv,
                    f'{BASE}/{name}/raw/imu.csv'], check=True)
    columns = csv.open().readline().strip().split(',')
    use = [columns.index(c) for c in ('secs', 'nsecs', 'ang_vel_x', 'ang_vel_y', 'ang_vel_z',
                                      'acc_x', 'acc_y', 'acc_z')]
    rows = np.loadtxt(csv, delimiter=',', skiprows=1, usecols=use)
    save(out, name, np.c_[rows[:, 0] + rows[:, 1] * 1e-9, rows[:, 2:]])
    csv.unlink()


def bag(out, prefix, path):
    from lidarslam.io import SensorLog
    with SensorLog(path) as log:
        rows = [(r.message.header.stamp.sec + r.message.header.stamp.nanosec * 1e-9,
                 *r.message.angular_velocity, *r.message.linear_acceleration)
                for r in log.records(['/nclt/imu'])]
    save(out, prefix + Path(path).name, np.array(rows))


def save(out, name, rows):
    rows = rows[np.argsort(rows[:, 0], kind='stable')]
    np.save(out / f'{name}.npy', rows)
    print(name, rows.shape, 'span %.0f s' % (rows[-1, 0] - rows[0, 0]),
          'median |a| %.3f' % np.median(np.linalg.norm(rows[:, 4:], axis=1)), flush=True)


out = Path(sys.argv[1])
out.mkdir(parents=True, exist_ok=True)
with ThreadPoolExecutor(3) as pool:
    if sys.argv[2] == '--spires':
        list(pool.map(lambda n: spires(out, n), sys.argv[3:]))
    else:
        list(pool.map(lambda p: bag(out, sys.argv[3], p), sys.argv[4:]))
