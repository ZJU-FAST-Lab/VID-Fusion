#!/usr/bin/env python
"""Translation RMSE (ATE) of /vid_estimator/odometry against benchmark_publisher/data/tarj8_with_gt/gt.txt.

Estimate and ground truth are associated by nearest timestamp (|dt| < 20 ms) and aligned with a
4-DoF (yaw + translation) least-squares fit, the unobservable directions of a VIO system.
"""
from __future__ import print_function

import argparse
import math

import numpy as np
import rosbag


def load_est(path, topic):
    ts, ps = [], []
    with rosbag.Bag(path) as bag:
        for _, msg, _ in bag.read_messages(topics=[topic]):
            p = msg.pose.pose.position
            ts.append(msg.header.stamp.to_sec())
            ps.append([p.x, p.y, p.z])
    return np.array(ts), np.array(ps)


def align_yaw_t(est, gt):
    mu_e, mu_g = est.mean(0), gt.mean(0)
    e, g = est - mu_e, gt - mu_g
    # yaw maximising sum g . Rz(yaw) e over the horizontal components
    a = np.sum(g[:, 0] * e[:, 0] + g[:, 1] * e[:, 1])
    b = np.sum(g[:, 1] * e[:, 0] - g[:, 0] * e[:, 1])
    yaw = math.atan2(b, a)
    c, s = math.cos(yaw), math.sin(yaw)
    rot = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return rot.dot(est.T).T + (mu_g - rot.dot(mu_e))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--est_bag', required=True)
    ap.add_argument('--gt', required=True)
    ap.add_argument('--topic', default='/vid_estimator/odometry')
    args = ap.parse_args()

    gt = np.loadtxt(args.gt, comments='#')
    t_est, p_est = load_est(args.est_bag, args.topic)
    if len(t_est) == 0:
        print('[eval] no odometry recorded')
        return 2
    idx = np.clip(np.searchsorted(gt[:, 0], t_est), 1, len(gt) - 1)
    left = np.abs(gt[idx - 1, 0] - t_est) < np.abs(gt[idx, 0] - t_est)
    idx = np.where(left, idx - 1, idx)
    keep = np.abs(gt[idx, 0] - t_est) < 0.02
    est, ref = p_est[keep], gt[idx[keep], 1:4]
    if len(est) < 10:
        print('[eval] too few associated poses: %d' % len(est))
        return 2
    aligned = align_yaw_t(est, ref)
    err = np.linalg.norm(aligned - ref, axis=1)
    length = np.sum(np.linalg.norm(np.diff(ref, axis=0), axis=1))
    print('[eval] associated poses: %d / %d, GT path length %.1f m' % (len(est), len(t_est), length))
    ate = math.sqrt(np.mean(err ** 2))
    print('[eval] translation RMSE (4-DoF aligned) = %.3f m, max %.3f m' % (ate, err.max()))
    print('[eval] paper Tab. I, flights w/ loads: VINS 0.132 / 0.102 m, VID-Fusion 0.120 / 0.103 m')
    ok = ate < 0.25  # about twice the paper's values
    print('[eval] OK' if ok else '[eval] NOT OK')
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
