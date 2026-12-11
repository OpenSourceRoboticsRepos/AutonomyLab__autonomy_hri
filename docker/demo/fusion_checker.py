#!/usr/bin/env python
"""Checks the likelihood_grid fusion output against the synthetic scene (replication helper)."""
import math
import sys
import rospy
from geometry_msgs.msg import PoseArray, PointStamped

TX, TY = 3.0, 1.0
DX, DY = 2.0, -2.5
LW, SW, TW = 2.0, 4.0, 3.0   # human_grid_node weights (likelihood.launch)
WARMUP, DURATION = 8.0, 15.0

state = {'legs': [], 'hp': [], 'grids': {}}


def on_legs(msg):
    state['legs'].append([(p.position.x, p.position.y) for p in msg.poses])


def on_hp(msg):
    state['hp'].append((msg.point.x, msg.point.y, msg.point.z))


def on_grid(name):
    def cb(msg):
        state['grids'][name] = [(p.position.x, p.position.y, p.position.z) for p in msg.poses]
    return cb


def value_at(cells, x, y):
    best = min(cells, key=lambda c: (c[0] - x) ** 2 + (c[1] - y) ** 2)
    return best[2]


def max_near(cells, x, y, rad=0.75):
    vals = [c[2] for c in cells if (c[0] - x) ** 2 + (c[1] - y) ** 2 <= rad * rad]
    return max(vals) if vals else 0.0


def label(z):
    s = LW + SW + TW
    eps = 1e-3
    thr = (max(LW, SW, TW) + 0.01) / s
    if z < thr + eps:
        return 'NOT ENOUGH FEATURE'
    if z < (LW + TW) / s + eps:
        return 'LEG + TORSO'
    if z < (LW + SW) / s + eps:
        return 'LEG + SOUND'
    if z < (TW + SW) / s + eps:
        return 'SOUND + TORSO'
    return 'ALL'


def main():
    rospy.init_node('fusion_checker')
    rospy.Subscriber('/legs', PoseArray, on_legs)
    rospy.Subscriber('/human/maximum_probability', PointStamped, on_hp)
    for n in ('leg', 'sound', 'torso'):
        rospy.Subscriber('/%s/probability' % n, PoseArray, on_grid(n))
    rospy.sleep(WARMUP)
    state['legs'], state['hp'] = [], []
    rospy.sleep(DURATION)

    ok = True
    legs = state['legs']

    def near(frame, x, y, r=0.4):
        return any(math.hypot(a - x, b - y) < r for (a, b) in frame)
    n_t = sum(1 for f in legs if near(f, TX, TY))
    n_d = sum(1 for f in legs if near(f, DX, DY))
    print('[demo] leg_detection: %d scans; target legs found in %d, distractor legs found in %d'
          % (len(legs), n_t, n_d))
    if legs:
        print('[demo]   example detection: %s' % ', '.join('(%.2f, %.2f)' % p for p in legs[-1]))
    if not legs or n_t < 0.5 * len(legs) or n_d < 0.5 * len(legs):
        ok = False
        print('[demo]   FAIL: leg detector did not see both people')

    g = state['grids']
    for n in ('leg', 'sound', 'torso'):
        if n not in g:
            print('[demo] %s grid: no message' % n)
            ok = False
    if ok:
        tl, ts, tt = [max_near(g[n], TX, TY) for n in ('leg', 'sound', 'torso')]
        dl, ds, dt = [max_near(g[n], DX, DY) for n in ('leg', 'sound', 'torso')]
        ft = (LW * tl + SW * ts + TW * tt) / (LW + SW + TW)
        fd = (LW * dl + SW * ds + TW * dt) / (LW + SW + TW)
        print('[demo] cue grids near target     : leg %.3f  sound %.3f  torso %.3f  -> fused %.3f' % (tl, ts, tt, ft))
        print('[demo] cue grids near distractor : leg %.3f  sound %.3f  torso %.3f  -> fused %.3f' % (dl, ds, dt, fd))
        if not (dl > 0.5 and ft > fd):
            ok = False
            print('[demo]   FAIL: fusion does not separate target from distractor')

    hp = state['hp']
    if not hp:
        print('[demo] human/maximum_probability: no message')
        ok = False
    else:
        errs = [math.hypot(x - TX, y - TY) for (x, y, z) in hp]
        good = sum(1 for e in errs if e < 0.75)
        errs_s = sorted(errs)
        med = errs_s[len(errs_s) // 2]
        x, y, z = hp[-1]
        print('[demo] human_grid: %d fused maxima; %d within 0.75 m of target (median error %.2f m); '
              'last max at (%.2f, %.2f) p=%.3f [%s]' % (len(hp), good, med, x, y, z, label(z)))
        if good < 0.8 * len(hp):
            ok = False
            print('[demo]   FAIL: fused maximum not on the target person')
    print('[demo] FUSION: %s' % ('PASS' if ok else 'FAIL'))
    sys.stdout.flush()
    rospy.signal_shutdown('done')
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
