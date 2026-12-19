#!/usr/bin/env python
"""Compare VID-Fusion's estimated external force with the rope force-sensor ground truth.

Reads the /vid_estimator/extForces messages recorded during the demo and the bundled
benchmark_publisher/data/line_with_force_gt/force_gt.txt, and converts the ground truth
exactly as benchmark_publisher_node.cpp does for cur_kind == 1:
    f_gt = R_force^T (f_sensor - f0_sensor) / mass,  z negated,
paired with the estimate at time t by taking the last sensor sample with t_gt - 2.8 s <= t.
Prints RMSE [norm, x, y, z] in m/s^2 (mass-normalised force, as in the paper's Fig. 4), for the
whole run and for the flight only: after touchdown the ground reaction is an external force that
the rope sensor does not measure (the paper's Fig. 4 ends when the drone lands). Touchdown is the
first time, after the drone has climbed 0.2 m, at which the estimated height returns to within
0.1 m of its initial value.
"""
from __future__ import print_function

import argparse
import bisect
import math

import numpy as np
import rosbag

R_FORCE_TMP = np.array([[0.342020143325669, 0.939692620785908, 0.0],
                        [-0.939692620785908, 0.342020143325669, 0.0],
                        [0.0, 0.0, 1.0]])
F0_SENSOR = np.array([0.119999997318, 1.379999995232, 3.019999980927])
TIME_DIFF = 2.8


def load_gt(path, mass):
    data = np.loadtxt(path, comments='#')
    t = data[:, 0]
    f = (R_FORCE_TMP.T.dot((data[:, 1:4] - F0_SENSOR).T)).T / mass
    f[:, 2] = -f[:, 2]
    return t, f


def load_est(path, topic):
    ts, fs = [], []
    with rosbag.Bag(path) as bag:
        for _, msg, _ in bag.read_messages(topics=[topic]):
            ts.append(msg.header.stamp.to_sec())
            w = msg.wrench.force
            fs.append([w.x, w.y, w.z])
    return np.array(ts), np.array(fs)


def touchdown_time(path, topic):
    z0, high = None, False
    with rosbag.Bag(path) as bag:
        for _, msg, _ in bag.read_messages(topics=[topic]):
            z = msg.pose.pose.position.z
            if z0 is None:
                z0 = z
            if z > z0 + 0.2:
                high = True
            elif high and z < z0 + 0.1:
                return msg.header.stamp.to_sec()
    return float('inf')


def rmse(a):
    return math.sqrt(float(np.mean(np.square(a)))) if len(a) else float('nan')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--est_bag', required=True)
    ap.add_argument('--gt', required=True)
    ap.add_argument('--mass', type=float, default=1.1381)
    ap.add_argument('--topic', default='/vid_estimator/extForces')
    ap.add_argument('--odom_topic', default='/vid_estimator/odometry')
    ap.add_argument('--csv', default='')
    args = ap.parse_args()

    t_gt, f_gt = load_gt(args.gt, args.mass)
    t_est, f_est = load_est(args.est_bag, args.topic)
    print('[eval] estimates: %d, ground-truth samples: %d' % (len(t_est), len(t_gt)))
    if len(t_est) == 0:
        print('[eval] no force estimates recorded')
        return 2

    shifted = list(t_gt - TIME_DIFF)
    pairs = []
    for t, f in zip(t_est, f_est):
        if t > t_gt[-1]:
            continue  # benchmark_publisher ignores estimates after the last GT sample
        k = bisect.bisect_right(shifted, t)
        if k == 0:
            continue
        pairs.append((t, f, f_gt[k - 1]))
    if not pairs:
        print('[eval] no overlap between estimate and ground-truth times')
        return 2

    t0 = pairs[0][0]
    t_land = touchdown_time(args.est_bag, args.odom_topic)
    est = np.array([p[1] for p in pairs])
    gt = np.array([p[2] for p in pairs])
    t_rel = np.array([p[0] for p in pairs]) - t0

    def report(label, sel):
        e, g = est[sel], gt[sel]
        err = e - g
        norm_err = np.linalg.norm(e, axis=1) - np.linalg.norm(g, axis=1)
        res = [rmse(norm_err), rmse(err[:, 0]), rmse(err[:, 1]), rmse(err[:, 2])]
        zero = [rmse(np.linalg.norm(g, axis=1))] + [rmse(g[:, i]) for i in range(3)]
        print('[eval] %s: %d samples, %.1f s, mean |F_gt| %.3f, max |F_gt| %.3f m/s^2'
              % (label, int(sel.sum()), t_rel[sel][-1] - t_rel[sel][0],
                 np.mean(np.linalg.norm(g, axis=1)), np.max(np.linalg.norm(g, axis=1))))
        print('[eval]   force RMSE [norm, x, y, z]      = [%.3f, %.3f, %.3f, %.3f] m/s^2' % tuple(res))
        print('[eval]   zero-force baseline RMSE        = [%.3f, %.3f, %.3f, %.3f] m/s^2' % tuple(zero))
        return res, zero

    report('whole run (incl. after landing)', np.ones(len(pairs), dtype=bool))
    flight = t_rel < (t_land - t0)
    print('[eval] touchdown detected at t = %.1f s after estimator start' % (t_land - t0))
    res, zero = report('in flight', flight)
    print('[eval]   paper Fig. 4 (in flight)        = [0.998, 0.488, 0.751, 0.442] m/s^2')
    if args.csv:
        with open(args.csv, 'w') as out:
            out.write('t_rel,fx_est,fy_est,fz_est,fx_gt,fy_gt,fz_gt\n')
            for t, f, g in pairs:
                out.write('%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n' % ((t - t0,) + tuple(f) + tuple(g)))
    # PASS when the in-flight estimate tracks the rope force much better than assuming zero force
    # and the norm RMSE is within 1.5x of the paper's value.
    ok = res[0] < 0.5 * zero[0] and res[0] < 1.5 * 0.998
    print('[eval] OK' if ok else '[eval] NOT OK')
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
