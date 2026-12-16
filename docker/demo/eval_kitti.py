#!/usr/bin/env python3
"""KITTI odometry metric (re-implementation of the devkit's evaluate_odometry.cpp) for one sequence.

Both files are in KITTI format (12 values per line, camera frame). Translation error (%) and rotation
error (deg/m) are averaged over all sub-sequences of length 100, 200, ..., 800 m starting every 10 frames,
as on the KITTI benchmark and in the SLAMesh README (which uses LeoQLi/KITTI_odometry_evaluation_tool).
Usage: eval_kitti.py <pred.txt> <gt.txt>
"""
import sys

import numpy as np

LENGTHS = [100, 200, 300, 400, 500, 600, 700, 800]


def load(path):
    rows = [np.array(line.split(), float) for line in open(path) if line.strip()]
    return [np.vstack([r.reshape(3, 4), [0, 0, 0, 1]]) for r in rows]


def rot_err(E):
    c = np.clip(0.5 * (np.trace(E[:3, :3]) - 1.0), -1.0, 1.0)
    return np.arccos(c)


def main(pred_path, gt_path):
    pred, gt = load(pred_path), load(gt_path)
    n = min(len(pred), len(gt))
    pred, gt = pred[:n], gt[:n]
    dist = np.concatenate([[0.0], np.cumsum([np.linalg.norm(gt[i][:3, 3] - gt[i - 1][:3, 3]) for i in range(1, n)])])
    t_err, r_err = [], []
    for first in range(0, n, 10):
        for length in LENGTHS:
            last = int(np.searchsorted(dist, dist[first] + length))
            if last >= n:
                continue
            dg = np.linalg.inv(gt[first]) @ gt[last]
            dp = np.linalg.inv(pred[first]) @ pred[last]
            E = np.linalg.inv(dp) @ dg
            t_err.append(np.linalg.norm(E[:3, 3]) / length)
            r_err.append(rot_err(E) / length)
    ate = np.sqrt(np.mean([np.sum((p[:3, 3] - g[:3, 3]) ** 2) for p, g in zip(pred, gt)]))
    print('[eval] poses %d/%d, length %.1f m, segments %d' % (n, len(load(gt_path)), dist[-1], len(t_err)))
    print('[eval] translation error %.4f %%, rotation error %.4f deg/m, ATE RMSE %.3f m'
          % (100 * np.mean(t_err), np.degrees(np.mean(r_err)), ate))
    print('TRANS_ERR=%.4f' % (100 * np.mean(t_err)))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
