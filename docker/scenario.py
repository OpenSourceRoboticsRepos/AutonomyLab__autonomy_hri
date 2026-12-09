#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Synthetic test driver for the autonomy_hri likelihood-grid sensor fusion.

The authors' recorded bags (/home/autolab/bags/...) are not public and the
upstream leg detector (autonomy_leg_detection) has no source, so this script
replaces the three detectors with simulated detections in exactly the message
formats the grid nodes consume:

  legs                     geometry_msgs/PoseArray       (leg detector output)
  person_detection/people  autonomy_human/raw_detections (torso ROIs, 640 px image)
  HarkSource               hark_msgs/HarkSource          (HARK MUSIC sound sources)
  husky/odom               nav_msgs/Odometry             (robot standing still)

It then reads the fused output human/maximum_probability (and, for single-cue
baselines, leg|torso|sound/probability) and scores the paper's experiments:

  A  8 people on a 7 m semicircle, 2 m apart; each distractor shows a different
     subset of {L,T,S}, only the interactor shows all three; success if the fused
     peak "favours" the interactor (closest to it for most of a 10 s window).
     Paper: 21/24 (87.5 %).
  B  two people 7 m in front, separation d; interactor L+T+S, bystander L+T.
     The simulated robot rotates in place (servo to the fused peak, sweep at
     0.3 rad/s when nothing is above threshold; no translation); success = favoured
     AND facing the interactor at the end of the window.
     Paper Fig. 6 (robot approaching): d=1 m 0 %, 1.5 m 60 %, 2-11 m 100 %, 12 m 60 %.
  R1 Experiment A with missing detections (interactor legs 40 %, torso 50 % dropped,
     sparse calls).
  R2 Experiment A with false detections (2 spurious leg hits/frame, a false torso,
     ambient sound bursts from random directions).
"""
from __future__ import print_function

import math
import os
import random
import sys
import threading
import time

import rospy
from autonomy_human.msg import raw_detections
from geometry_msgs.msg import Pose, PoseArray, PointStamped
from hark_msgs.msg import HarkSource, HarkSourceVal
from nav_msgs.msg import Odometry
from sensor_msgs.msg import RegionOfInterest

RATE = 10.0               # Hz, detector publishing rate
WINDOW = float(os.environ.get("TRIAL_SECONDS", "10"))   # paper: 10 s window
GAP = float(os.environ.get("GAP_SECONDS", "6"))         # blank period between trials (> 5 s latches)
CAM_HALF_FOV = math.radians(57.0 / 2)   # Kinect RGB, paper Sec. IV
MIC_HALF_FOV = math.radians(90.0)       # microphone array: 180 deg in front
LEG_HALF_FOV = math.radians(135.0)      # laser: 270 deg
IMG_W = 640.0
CODE_CAM_FOV = math.radians(65.0)       # camera model used in CGrid::getPose(torso)


def rot(x, y, th):
    c, s = math.cos(th), math.sin(th)
    return c * x - s * y, s * x + c * y


def angdiff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


class Person(object):
    def __init__(self, x, y, feats, interactor=False):
        self.x, self.y = x, y
        self.feats = feats
        self.interactor = interactor
        self.phase = random.uniform(0, 3.0)

    @property
    def r(self):
        return math.hypot(self.x, self.y)

    @property
    def a(self):
        return math.atan2(self.y, self.x)

    def in_robot_frame(self, th):
        if th == 0.0:
            return self
        q = Person.__new__(Person)
        q.__dict__.update(self.__dict__)
        q.x, q.y = rot(self.x, self.y, -th)
        return q

    def label(self):
        return "".join(sorted(self.feats, key="LTS".index)) or "-"


class Monitor(object):
    def __init__(self, sim=None):
        self.sim = sim
        self.latest = None
        self.lock = threading.Lock()
        self.recording = False
        self.fused = []
        self.single = {"leg": [], "torso": [], "sound": []}
        rospy.Subscriber("human/maximum_probability", PointStamped, self.cb_fused, queue_size=50)
        for k in self.single:
            rospy.Subscriber(k + "/probability", PoseArray, self.make_cb(k), queue_size=5)

    def cb_fused(self, msg):
        # peaks are robot-centric; store them in the world frame (robot heading th)
        th = self.sim.th if self.sim is not None else 0.0
        x, y = rot(msg.point.x, msg.point.y, th)
        with self.lock:
            self.latest = (msg.point.x, msg.point.y, msg.point.z)
            if self.recording:
                self.fused.append((x, y, msg.point.z))

    def make_cb(self, key):
        def cb(msg):
            if not self.recording or not msg.poses:
                return
            best = max(msg.poses, key=lambda p: p.position.z)
            th = self.sim.th if self.sim is not None else 0.0
            x, y = rot(best.position.x, best.position.y, th)
            with self.lock:
                if self.recording:
                    self.single[key].append((x, y, best.position.z))
        return cb

    def start(self):
        with self.lock:
            self.fused = []
            self.single = {"leg": [], "torso": [], "sound": []}
            self.recording = True
            self.latest = None

    def stop(self):
        with self.lock:
            self.recording = False
            return list(self.fused), dict((k, list(v)) for k, v in self.single.items())


class Sim(object):
    def __init__(self):
        self.pub_legs = rospy.Publisher("legs", PoseArray, queue_size=10)
        self.pub_torso = rospy.Publisher("person_detection/people", raw_detections, queue_size=10)
        self.pub_sound = rospy.Publisher("HarkSource", HarkSource, queue_size=10)
        self.pub_odom = rospy.Publisher("husky/odom", Odometry, queue_size=10)
        self.th = 0.0      # robot heading in the world frame (only changes with opt["turn"])
        self.omega = 0.0
        self.mon = Monitor(self)

    # ---- detectors -------------------------------------------------------
    def publish(self, people, t, opt):
        now = rospy.Time.now()
        legs = PoseArray()
        legs.header.stamp = now
        legs.header.frame_id = "laser"   # see docker/demo.launch (base_footprint crashes leg_grid_node)
        torso = raw_detections()
        torso.header.stamp = now
        torso.header.frame_id = "base_footprint"
        sound = HarkSource()
        sound.header = torso.header
        odom = Odometry()
        odom.header = torso.header
        odom.twist.twist.angular.z = self.omega

        for pw in people:
            p = pw.in_robot_frame(self.th)
            miss_l = opt.get("miss_leg", 0.0) if p.interactor else opt.get("miss_leg_all", 0.0)
            miss_t = opt.get("miss_torso", 0.0) if p.interactor else opt.get("miss_torso_all", 0.0)
            if "L" in p.feats and abs(p.a) <= LEG_HALF_FOV and 0.5 < p.r < 10.0 and random.random() >= miss_l:
                q = Pose()
                q.position.x = p.x + random.gauss(0, 0.05)
                q.position.y = p.y + random.gauss(0, 0.05)
                q.orientation.w = 1.0
                legs.poses.append(q)
            if "T" in p.feats and abs(p.a) <= CAM_HALF_FOV and random.random() >= miss_t:
                torso.detections.append(self.roi(p.r + random.gauss(0, 0.3), p.a + random.gauss(0, math.radians(1.0))))
            if "S" in p.feats and abs(p.a) <= MIC_HALF_FOV and self.calling(p, t, opt):
                sound.src.append(self.src(p.a + random.gauss(0, math.radians(5.0)), 35.0, len(sound.src)))

        # false positives
        for _ in range(opt.get("fp_legs", 0)):
            r, a = random.uniform(1.0, 9.0), random.uniform(-LEG_HALF_FOV, LEG_HALF_FOV)
            q = Pose()
            q.position.x, q.position.y = r * math.cos(a), r * math.sin(a)
            q.orientation.w = 1.0
            legs.poses.append(q)
        if opt.get("fp_torso", 0.0) > random.random():
            torso.detections.append(self.roi(random.uniform(2.0, 7.0), random.uniform(-CAM_HALF_FOV, CAM_HALF_FOV)))
        amb = opt.get("ambient")
        if amb is not None and random.random() < amb:
            sound.src.append(self.src(random.uniform(-MIC_HALF_FOV, MIC_HALF_FOV), 33.0, len(sound.src)))

        # HARK / MUSIC: report the loudest source(s) only (paper: "loudest detection")
        self.pub_legs.publish(legs)
        self.pub_torso.publish(torso)
        self.pub_sound.publish(sound)
        self.pub_odom.publish(odom)

    @staticmethod
    def calling(p, t, opt):
        # occasional calls: 0.8 s call every `period` s (random phase per person)
        period = opt.get("call_period", 2.5)
        return ((t + p.phase) % period) < 0.8

    @staticmethod
    def roi(r, a):
        """Inverse of CGrid::getPose(torso): angle <- ROI centre, range <- ROI height."""
        d = RegionOfInterest()
        h = int(round((10.915365096324 - r) / 0.030518179693499))
        xc = IMG_W / 2.0 - math.tan(a) * IMG_W / (2.0 * math.tan(CODE_CAM_FOV / 2.0))
        w = 60
        d.height = max(1, h)
        d.width = w
        d.x_offset = int(max(0, round(xc - w / 2.0)))
        d.y_offset = 100
        return d

    @staticmethod
    def src(a, power, i):
        s = HarkSourceVal()
        s.id = i
        s.power = power
        s.azimuth = math.degrees(a)
        s.x, s.y, s.z = math.cos(a), math.sin(a), 0.0
        if abs(s.y) < 1e-6:
            s.y = 1e-6
        return s

    # ---- one trial -------------------------------------------------------
    def trial(self, people, opt=None):
        opt = opt or {}
        rate = rospy.Rate(RATE)
        self.th, self.omega = 0.0, 0.0
        t0 = time.time()
        tl = t0
        self.mon.start()
        while not rospy.is_shutdown() and time.time() - t0 < WINDOW:
            now = time.time()
            if opt.get("turn"):
                # paper Sec. III-C attention control (rotation only, no translation):
                # servo towards the fused peak; if nothing is above threshold, sweep.
                self.th += self.omega * (now - tl)
                lt = self.mon.latest
                if lt is None or lt[2] <= 1e-6 or (abs(lt[0] + 10) < 1e-3 and abs(lt[1] + 10) < 1e-3):
                    self.omega = 0.3
                else:
                    self.omega = max(-0.5, min(0.5, 1.0 * math.atan2(lt[1], lt[0])))
            tl = now
            self.publish(people, now - t0, opt)
            rate.sleep()
        fused, single = self.mon.stop()
        final_th = self.th
        self.th, self.omega = 0.0, 0.0
        # blank period so the trackers / sound latch / human-grid state reset
        t1 = time.time()
        while not rospy.is_shutdown() and time.time() - t1 < GAP:
            self.publish([], 0.0, {})
            rate.sleep()
        if not people:
            return None, None
        res = score(people, fused)
        if opt.get("turn"):
            # paper Exp. B: success if the robot is facing the correct person at the end
            facing = min(range(len(people)), key=lambda i: abs(angdiff(people[i].a, final_th)))
            res["facing"] = facing
            res["heading_deg"] = math.degrees(final_th)
            res["ok"] = res["ok"] and people[facing].interactor
        return res, dict((k, score(people, v)) for k, v in single.items())


def score(people, samples):
    """Paper's 'favour' criterion: which person is closest to the detected peak
    for the longest time. Samples at the human grid's reset point (-10,-10) or
    with ~zero probability count as 'no person'."""
    if not people:
        return None
    counts = [0] * len(people)
    errs = []
    valid = 0
    for (x, y, z) in samples:
        if z <= 1e-6 or (abs(x + 10.0) < 1e-3 and abs(y + 10.0) < 1e-3):
            continue
        valid += 1
        d = [math.hypot(x - p.x, y - p.y) for p in people]
        k = min(range(len(people)), key=lambda i: d[i])
        counts[k] += 1
        if people[k].interactor:
            errs.append(d[k])
    ii = [i for i, p in enumerate(people) if p.interactor][0]
    best = max(range(len(people)), key=lambda i: counts[i]) if valid else -1
    ok = valid > 0 and counts[best] > 0 and best == ii and counts[ii] > max(
        [c for i, c in enumerate(counts) if i != ii] + [0])
    errs.sort()
    med = errs[len(errs) // 2] if errs else float("nan")
    return {"ok": ok, "best": best, "counts": counts, "n": len(samples), "valid": valid, "err": med}


def semicircle(radius=7.0, n=8, spacing=2.0):
    da = spacing / radius
    return [(radius * math.cos((k - (n - 1) / 2.0) * da), radius * math.sin((k - (n - 1) / 2.0) * da))
            for k in range(n)]


def exp_a_trials(n_trials, rng):
    pos = semicircle()
    visible = [k for k, (x, y) in enumerate(pos) if abs(math.atan2(y, x)) <= CAM_HALF_FOV]
    subsets = ["", "L", "T", "S", "LT", "LS", "TS"]
    trials = []
    for t in range(n_trials):
        ii = visible[t % len(visible)]
        others = [k for k in range(len(pos)) if k != ii]
        feats = subsets[:]
        rng.shuffle(feats)
        people = []
        for k, (x, y) in enumerate(pos):
            if k == ii:
                people.append(Person(x, y, "LTS", True))
            else:
                people.append(Person(x, y, feats[others.index(k)]))
        trials.append(people)
    return trials


def main():
    rospy.init_node("scenario", disable_signals=True)
    seed = int(os.environ.get("SEED", "2017"))
    rng = random.Random(seed)
    random.seed(seed)
    n_a = int(os.environ.get("EXP_A_TRIALS", "24"))
    b_rep = int(os.environ.get("EXP_B_REPEATS", "3"))
    n_r = int(os.environ.get("ROBUST_TRIALS", "6"))
    b_dists = [float(v) for v in os.environ.get("EXP_B_DISTANCES", "0.5,1,1.5,2,3,4,6,8,10,12").split(",")]

    sim = Sim()
    rospy.sleep(3.0)    # let the grid nodes connect
    # warm-up: subscribers connect, ApproximateTime sync starts
    sim.trial([], {})

    summary = {}

    def run_block(name, trials, opt=None):
        res = []
        single_ok = {"leg": 0, "torso": 0, "sound": 0}
        for i, people in enumerate(trials):
            r, s = sim.trial(people, opt)
            res.append(r)
            for k in single_ok:
                single_ok[k] += int(s[k]["ok"])
            ii = [j for j, p in enumerate(people) if p.interactor][0]
            print("[%s] trial %2d interactor=P%d feats=%s -> favoured=P%s %s err=%.2fm counts=%s%s single(L/T/S)=%s/%s/%s" % (
                name, i + 1, ii, " ".join("P%d:%s" % (j, p.label()) for j, p in enumerate(people)),
                r["best"] if r["best"] >= 0 else "-", "OK  " if r["ok"] else "FAIL",
                r["err"], ",".join(str(c) for c in r["counts"]),
                (" heading=%.0fdeg facing=P%d" % (r["heading_deg"], r["facing"])) if "facing" in r else "",
                int(s["leg"]["ok"]), int(s["torso"]["ok"]), int(s["sound"]["ok"])))
            sys.stdout.flush()
        n_ok = sum(int(r["ok"]) for r in res)
        errs = sorted(r["err"] for r in res if r["ok"] and not math.isnan(r["err"]))
        med = errs[len(errs) // 2] if errs else float("nan")
        summary[name] = (n_ok, len(res), med, single_ok)
        print("[%s] SUMMARY fused %d/%d (%.1f %%), median peak-to-interactor error %.2f m; single-cue baselines: legs %d, torso %d, sound %d /%d" % (
            name, n_ok, len(res), 100.0 * n_ok / max(1, len(res)), med,
            single_ok["leg"], single_ok["torso"], single_ok["sound"], len(res)))
        sys.stdout.flush()
        return n_ok, len(res)

    # Experiment A
    a_ok, a_n = run_block("A", exp_a_trials(n_a, rng))

    # Experiment B
    b_rates = {}
    for d in b_dists:
        trials = []
        for rep in range(b_rep):
            s = 1 if rep % 2 == 0 else -1
            trials.append([Person(7.0, s * d / 2.0, "LTS", True), Person(7.0, -s * d / 2.0, "LT")])
        k, n = run_block("B d=%.1fm" % d, trials, {"turn": True})
        b_rates[d] = float(k) / n

    # Robustness
    r1_ok, r1_n = run_block("R1 missing", exp_a_trials(n_r, rng),
                            {"miss_leg": 0.4, "miss_torso": 0.5, "miss_leg_all": 0.2, "miss_torso_all": 0.2,
                             "call_period": 4.0})
    r2_ok, r2_n = run_block("R2 false", exp_a_trials(n_r, rng),
                            {"fp_legs": 2, "fp_torso": 0.5, "ambient": 0.3})

    print("")
    print("[demo] ===== summary (paper value in brackets) =====")
    print("[demo] Exp A  8-person semicircle @7 m: %d/%d = %.1f %%   [paper 21/24 = 87.5 %%]" % (a_ok, a_n, 100.0 * a_ok / a_n))
    print("[demo] Exp B  success vs separation d: %s   [paper 1 m 0 %%, 1.5 m 60 %%, 2-11 m 100 %%, 12 m 60 %%]" %
          ", ".join("%.1fm %d%%" % (d, round(100 * b_rates[d])) for d in b_dists))
    print("[demo] R1 missing detections: %d/%d   R2 false detections: %d/%d" % (r1_ok, r1_n, r2_ok, r2_n))
    for k in sorted(summary):
        n_ok, n, med, single = summary[k]
        print("[demo]   %-14s fused %2d/%2d  legs-only %2d  torso-only %2d  sound-only %2d  median err %.2f m" % (
            k, n_ok, n, single["leg"], single["torso"], single["sound"], med))
    b_far = [b_rates[d] for d in b_dists if 2.0 <= d <= 11.0]
    # PASS = the paper's quantitative claims (Exp. A >= 21/24, Exp. B 100 % for 2-11 m).
    # R1/R2 are extra stress tests with no number in the paper: reported, not gated.
    passed = float(a_ok) / a_n >= 0.875 and (not b_far or min(b_far) >= 0.99)
    print("[demo] PASS criterion: Exp A >= 87.5 % and Exp B = 100 % for 2 m <= d <= 11 m (R1/R2 informational)")
    print("[demo] RESULT: %s" % ("PASS" if passed else "FAIL"))
    sys.stdout.flush()
    rospy.signal_shutdown("done")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
