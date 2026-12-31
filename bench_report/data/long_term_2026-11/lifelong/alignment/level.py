"""Keep a repair level: only across and in heading (roadmap "A repair that keeps the heights")."""
import numpy as np


def level(solved, start):
    """``solved`` (N x 4 x 4) with the heights, rolls and pitches of ``start``: each submap of start
    moved across to where solved has it, and turned about the vertical as far as solved did."""
    turn = np.einsum('nij,nkj->nik', solved[:, :3, :3], start[:, :3, :3])
    angle = np.arctan2(turn[:, 1, 0] - turn[:, 0, 1], turn[:, 0, 0] + turn[:, 1, 1])
    c, s, o = np.cos(angle), np.sin(angle), np.zeros(len(angle))
    turn = np.stack([c, -s, o, s, c, o, o, o, o + 1], axis=1).reshape(-1, 3, 3)
    out = start.copy()
    out[:, :3, :3] = turn @ start[:, :3, :3]
    out[:, :2, 3] = solved[:, :2, 3]
    return out
