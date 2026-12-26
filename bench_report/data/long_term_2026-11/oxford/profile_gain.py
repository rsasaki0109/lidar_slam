"""What the height profile (as it is in the code) and the bound on it change in the vertical RMSE of
every update scored (diagnostic; not preregistered).

  profile_gain.py RESULT.json ...   (of profile_step_eval.py)
"""
import json
import sys

rows = [row for path in sys.argv[1:] for row in json.load(open(path)) if row.get('anchored')]
rows.sort(key=lambda r: r['without_vertical_rmse_m'] - r['uncorrected_vertical_rmse_m'])
for r in rows:
    print(f"{r['sequence']:36s} profile {r['without_vertical_rmse_m'] - r['uncorrected_vertical_rmse_m']:+.3f}"
          f"  bound {r['with_vertical_rmse_m'] - r['without_vertical_rmse_m']:+.3f}"
          f"  largest change {r['largest_change_m']:.3f}")
