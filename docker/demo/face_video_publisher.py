#!/usr/bin/env python
"""Synthetic camera stream for the autonomy_human demo (replication helper).

640x480 BGR frames at 15 Hz: textured background + the face of OpenCV's lena.jpg (scaled so the face is
~70 px wide, inside the tracker's min/max face size) moving horizontally during phase 1 (0..PHASE1 s);
in phase 2 the face is still and a skin-coloured "hand" patch waves left/right next to the face on the
image left. Ground-truth face centre is published on /face_gt (geometry_msgs/PointStamped, z = phase).
"""
import math
import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped

W, H = 640, 480
FACE_W = 70
PHASE1 = 12.0


def main():
    rospy.init_node('face_video_publisher')
    img = cv2.imread('/demo/data/lena.jpg')
    casc = cv2.CascadeClassifier(rospy.get_param('~cascade'))
    gray = cv2.equalizeHist(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
    faces = casc.detectMultiScale(gray, 1.1, 3, 0, (60, 60))
    if len(faces) == 0:
        rospy.logfatal('no face found in lena.jpg')
        return
    fx, fy, fw, fh = sorted(faces, key=lambda f: -f[2])[0]
    # crop a head-and-shoulders window around the face (face occupies the middle)
    m = int(0.6 * fw)
    x0, y0 = max(fx - m, 0), max(fy - m, 0)
    x1, y1 = min(fx + fw + m, img.shape[1]), min(fy + fh + m, img.shape[0])
    s = float(FACE_W) / fw
    patch = cv2.resize(img[y0:y1, x0:x1], None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
    # face centre inside the patch
    pcx, pcy = (fx + fw / 2.0 - x0) * s, (fy + fh / 2.0 - y0) * s
    ph, pw = patch.shape[:2]
    rospy.loginfo('[face] lena face %dx%d at (%d,%d) -> patch %dx%d, face %.0f px', fw, fh, fx, fy, pw, ph, fw * s)

    rng = np.random.RandomState(0)
    bg = cv2.GaussianBlur(rng.randint(60, 200, (H, W, 3)).astype(np.uint8), (0, 0), 3)
    hand = np.zeros((50, 28, 3), np.uint8)
    hand[:] = (120, 160, 220)  # BGR skin tone
    hand += rng.randint(0, 40, hand.shape).astype(np.uint8)

    bridge = CvBridge()
    pub = rospy.Publisher('/camera/image_raw', Image, queue_size=2)
    gt_pub = rospy.Publisher('/face_gt', PointStamped, queue_size=10)
    rate = rospy.Rate(15)
    t0 = rospy.Time.now()
    while not rospy.is_shutdown():
        t = (rospy.Time.now() - t0).to_sec()
        if t < PHASE1:
            cx = 320 + 80 * math.sin(2 * math.pi * t / 8.0)
            phase = 1
        else:
            cx = 320
            phase = 2
        cy = 220
        frame = bg.copy()
        px, py = int(round(cx - pcx)), int(round(cy - pcy))
        frame[py:py + ph, px:px + pw] = patch
        if phase == 2:
            # hand waving left/right at 1.5 Hz on the image-left side of the face
            hx = int(round(cx - 1.0 * FACE_W + 0.25 * FACE_W * math.sin(2 * math.pi * 1.5 * t)))
            hy = int(cy - 30)
            frame[hy:hy + hand.shape[0], hx - hand.shape[1] // 2:hx - hand.shape[1] // 2 + hand.shape[1]] = hand
        msg = bridge.cv2_to_imgmsg(frame, 'bgr8')
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = 'camera'
        pub.publish(msg)
        gt = PointStamped()
        gt.header = msg.header
        gt.point.x, gt.point.y, gt.point.z = cx, cy, phase
        gt_pub.publish(gt)
        rate.sleep()


if __name__ == '__main__':
    main()
