"""How fast the committed height profiles change (diagnostic; not preregistered): the largest change
of the offset over 30 submaps, per anchored session of each STORE.

  profile_rate.py STORE ...
"""
from pathlib import Path
import sys
import tempfile

import numpy as np

from lidarslam import height_check
from lidarslam.store import Store

for path in sys.argv[1:]:
    store = Store.open(path)
    for entry in store.sessions:
        directory = store.session_dir(entry['id'])
        if not (Path(directory) / 'store_submap_poses.npy').is_file():
            continue
        with tempfile.TemporaryDirectory() as plain:
            for f in Path(directory).iterdir():
                if f.name != 'store_submap_poses.npy':
                    (Path(plain) / f.name).symlink_to(f.resolve())
            transform = np.asarray(entry['store_from_session'], float)
            before, z = (height_check.submap_poses([d], [transform])[0][:, 2, 3]
                         for d in (plain, str(directory)))
        offset = before - z
        change = np.abs(offset[30:] - offset[:-30])
        print(path, entry['id'], 'max |offset|', round(float(np.abs(offset).max()), 3),
              'max change over 30 submaps', round(float(change.max()), 3), 'at', int(change.argmax()),
              'of', len(z))
