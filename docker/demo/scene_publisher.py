#!/usr/bin/env python
"""Synthetic multi-modal sensor stream for the likelihood_grid fusion demo (replication helper).

Scene (robot frame base_footprint, x forward, y left):
  - target person at (TX, TY): two legs seen by the laser, a torso ROI in the 640 px / 65 deg camera
    (the camera model hard-coded in likelihood_grid/src/grid.cpp), and a HARK sound source (azimuth).
  - distractor person at (DX, DY): legs only (outside the camera field of view, silent).
  - a rectangular room (walls) as laser background.
Publishes /scan (frame 'laser', identity static TF to base_footprint), /person_detection/people
(autonomy_human/raw_detections), /HarkSource (hark_msgs/HarkSource), /husky/odom (zero twist).
"""
import math
import random
import rospy
from sensor_msgs.msg import LaserScan, RegionOfInterest
from nav_msgs.msg import Odometry
from autonomy_human.msg import raw_detections
from hark_msgs.msg import HarkSource, HarkSourceVal

LEG_R = 0.06        # leg radius [m]
LEG_SEP = 0.30      # distance between the two leg centres [m]
WALLS = (-7.0, 7.0, -6.0, 6.0)  # xmin, xmax, ymin, ymax


def ray_circle(a, cx, cy, r):
    dx, dy = math.cos(a), math.sin(a)
    b = dx * cx + dy * cy
    c = cx * cx + cy * cy - r * r
    disc = b * b - c
    if disc < 0:
        return None
    t = b - math.sqrt(disc)
    return t if t > 0 else None


def ray_walls(a):
    dx, dy = math.cos(a), math.sin(a)
    ts = []
    xmin, xmax, ymin, ymax = WALLS
    if abs(dx) > 1e-9:
        ts += [xmax / dx, xmin / dx]
    if abs(dy) > 1e-9:
        ts += [ymax / dy, ymin / dy]
    return min(t for t in ts if t > 0)


def legs_of(px, py):
    # legs side by side, perpendicular to the line of sight
    ang = math.atan2(py, px)
    ox, oy = -math.sin(ang) * LEG_SEP / 2, math.cos(ang) * LEG_SEP / 2
    return [(px + ox, py + oy), (px - ox, py - oy)]


def main():
    rospy.init_node('scene_publisher')
    tx, ty = rospy.get_param('~target_x', 3.0), rospy.get_param('~target_y', 1.0)
    dx, dy = rospy.get_param('~distractor_x', 2.0), rospy.get_param('~distractor_y', -2.5)
    sound_on = rospy.get_param('~sound', True)
    torso_on = rospy.get_param('~torso', True)

    scan_pub = rospy.Publisher('/scan', LaserScan, queue_size=5)
    torso_pub = rospy.Publisher('/person_detection/people', raw_detections, queue_size=5)
    sound_pub = rospy.Publisher('/HarkSource', HarkSource, queue_size=5)
    odom_pub = rospy.Publisher('/husky/odom', Odometry, queue_size=5)

    circles = [(x, y, LEG_R) for p in ((tx, ty), (dx, dy)) for (x, y) in legs_of(*p)]
    amin, amax, inc = math.radians(-135), math.radians(135), math.radians(0.25)
    n = int(round((amax - amin) / inc)) + 1

    # torso ROI from the inverse of grid.cpp's camera model
    t_ang = math.atan2(ty, tx)
    t_rng = math.hypot(tx, ty)
    xc = 320.0 - math.tan(t_ang) * 640.0 / (2.0 * math.tan(math.radians(32.5)))
    h = int(round((10.915365096324 - t_rng) / 0.030518179693499))
    roi = RegionOfInterest(x_offset=int(round(xc - 75)), y_offset=100, width=150, height=h)
    az = math.degrees(t_ang)
    rospy.loginfo('[scene] target (%.2f, %.2f): bearing %.1f deg, range %.2f m -> torso ROI x=%d w=150 h=%d, '
                  'sound azimuth %.1f deg; distractor legs at (%.2f, %.2f)', tx, ty, az, t_rng,
                  roi.x_offset, h, az, dx, dy)

    rate = rospy.Rate(10)
    seq = 0
    rnd = random.Random(0)
    while not rospy.is_shutdown():
        now = rospy.Time.now()
        scan = LaserScan()
        scan.header.stamp = now
        scan.header.frame_id = 'laser'
        scan.angle_min, scan.angle_max, scan.angle_increment = amin, amax, inc
        scan.range_min, scan.range_max = 0.05, 20.0
        rngs = []
        for i in range(n):
            a = amin + i * inc
            r = ray_walls(a)
            for (cx, cy, cr) in circles:
                t = ray_circle(a, cx, cy, cr)
                if t is not None and t < r:
                    r = t
            rngs.append(r + rnd.gauss(0.0, 0.003))
        scan.ranges = rngs
        scan_pub.publish(scan)

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom_pub.publish(odom)

        det = raw_detections()
        det.header.stamp = now
        det.header.frame_id = 'camera'
        if torso_on:
            det.detections = [roi]
        torso_pub.publish(det)

        snd = HarkSource()
        snd.header.stamp = now
        snd.header.frame_id = 'base_footprint'
        snd.count = seq
        if sound_on:
            v = HarkSourceVal(id=0, power=35.0, x=math.cos(t_ang), y=math.sin(t_ang), z=0.0,
                              azimuth=az, elevation=0.0)
            snd.src = [v]
        snd.exist_src_num = len(snd.src)
        sound_pub.publish(snd)
        seq += 1
        rate.sleep()


if __name__ == '__main__':
    main()
