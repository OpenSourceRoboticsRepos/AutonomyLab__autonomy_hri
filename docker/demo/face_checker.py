#!/usr/bin/env python
"""Checks autonomy_human's /human output against the synthetic video's ground truth (replication helper)."""
import math
import sys
import rospy
from autonomy_human.msg import human
from geometry_msgs.msg import PointStamped

TOTAL = 24.0
st = {'gt': None, 'rows': []}


def on_gt(msg):
    st['gt'] = (msg.point.x, msg.point.y, int(msg.point.z))


def on_human(msg):
    if st['gt'] is None:
        return
    r = msg.faceROI
    cx, cy = r.x_offset + r.width / 2.0, r.y_offset + r.height / 2.0
    gx, gy, ph = st['gt']
    st['rows'].append((ph, math.hypot(cx - gx, cy - gy), msg.faceScore, msg.numFaces,
                       msg.flowScore[0], msg.flowScore[1], r.width, r.height))


def main():
    rospy.init_node('face_checker')
    rospy.Subscriber('/face_gt', PointStamped, on_gt)
    rospy.Subscriber('/human', human, on_human)
    rospy.sleep(TOTAL)
    rows = st['rows']
    ok = True
    p1 = [r for r in rows if r[0] == 1]
    p2 = [r for r in rows if r[0] == 2 and r is not None]
    print('[demo] autonomy_human published %d tracked-face messages (%d while the face moves, %d during the wave)'
          % (len(rows), len(p1), len(p2)))
    if len(p1) < 20:
        ok = False
        print('[demo]   FAIL: tracker did not lock onto the moving face')
    else:
        errs = sorted(r[1] for r in p1)
        good = sum(1 for e in errs if e < 25.0)
        print('[demo] tracking (moving face): median centre error %.1f px, %d/%d within 25 px, '
              'mean faceScore %.1f, ROI ~%dx%d px' % (errs[len(errs) // 2], good, len(errs),
                                                  sum(r[2] for r in p1) / float(len(p1)), p1[-1][6], p1[-1][7]))
        if good < 0.8 * len(errs):
            ok = False
            print('[demo]   FAIL: tracked ROI far from the face')
    if len(p2) < 20:
        ok = False
        print('[demo]   FAIL: too few messages during the wave phase')
    else:
        p2 = p2[5:]
        l = sum(r[4] for r in p2) / len(p2)
        rr = sum(r[5] for r in p2) / len(p2)
        nl = sum(1 for r in p2 if r[4] > r[5])
        print('[demo] wave phase: mean flowScore left %.2f, right %.2f (left > right in %d/%d frames)'
              % (l, rr, nl, len(p2)))
        if not (l > 2.0 * rr and l > 1.0):
            ok = False
            print('[demo]   FAIL: hand-wave flow not detected on the waving side')
    print('[demo] FACE: %s' % ('PASS' if ok else 'FAIL'))
    sys.stdout.flush()
    rospy.signal_shutdown('done')


if __name__ == '__main__':
    main()
