#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""[Luan van - M7a] metric_logger_nhieu.py — bo do cho he NHIEU UAV (nhieu_uav.launch), MOT dong CSV moi luot.

Giong metric_logger.py (mot UAV, giu nguyen khong sua): cho ban do + odom moi UAV, doi goal_delay giay roi phat
dich CUNG LUC cho moi UAV, do suot chuyen bay, ghi mot dong CSV roi tu tat (node required -> launch ket thuc).

Chi so moi UAV (cot u<i>_...): toi dich, T_f, quang bay L, khoang cach nho nhat toi vat can tinh (d_min, KD-tree
tren /map_generator/global_cloud) va toi vat can dong (d_min_dyn, sdf_obj nhu metric_logger), goc nghieng lon nhat,
so lan lap ke hoach / that bai, thoi gian A* va toi uu. Do tu luc phat dich toi khi UAV do toi dich (nhu metric_logger).
Chi so ca dan: khoang cach TAM-TAM nho nhat giua hai UAV (suot luot, ke ca khi mot UAV da toi dich va dang treo),
cap va thoi diem cua no, so lan hai UAV cham nhau (tam-tam < 2 * uav_radius). success = moi UAV toi dich truoc
timeout, d_min va d_min_dyn cua moi UAV >= uav_radius, va khong cap UAV nao cham nhau.
[M7a doi hinh] Co ~formation (do lech vi tri tung UAV so voi trong tam doi hinh, khung the gioi): sai so doi hinh
e_F(t) = trung binh tren cac cap (i, j) cua ||(p_i - p_j)_xy - (delta_i - delta_j)||, lay mau 10 Hz tu luc phat dich toi
khi ket thuc; ghi e_F_mean, e_F_p95, e_F_max. dung_max moi UAV = khoang dung yen (toc do < 0,1 m/s) dai nhat sau cat
canh, truoc khi toi dich (ke hoach goi > 2 s la deadlock).

Tham so: ~out_csv ~map_name ~config ~trial ~n_uav ~goals ("x0,y0;x1,y1;...") ~goal_z ~timeout ~goal_tol ~uav_radius
         ~goal_delay ~takeoff_height ~formation ("dx0,dy0;dx1,dy1;..." rong = khong do doi hinh)
"""
import os, csv, math, threading
import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float64MultiArray
from visualization_msgs.msg import Marker
from plan_manage.msg import Bspline
from scipy.spatial import cKDTree
from metric_logger import sdf_obj   # cung cong thuc khoang cach toi vat can dong voi he mot UAV

U_FIELDS = ["reached", "T_f", "L", "d_min", "d_min_dyn", "tilt_max", "N_replan", "N_fail", "n_plan",
            "t_fe_mean", "t_fe_max", "t_be_mean", "t_be_max", "dung_max", "start_x", "start_y", "goal_x", "goal_y"]


def fields(n):
    f = ["map", "config", "trial", "n_uav", "success", "all_reached", "timed_out", "T_all",
         "d_uav_min", "uav_pair_min", "t_uav_min", "n_uav_hit", "d_min_all", "d_min_dyn_all", "e_F_mean", "e_F_p95", "e_F_max"]
    for i in range(n):
        f += ["u%d_%s" % (i, k) for k in U_FIELDS]
    return f + ["stamp"]


class Uav(object):
    def __init__(self, i, goal):
        self.i, self.goal = i, np.array(goal)
        self.p = None; self.start = None; self.prev = None; self.L = 0.0
        self.airborne = False; self.reached = False; self.T_f = None
        self.d_min = float("inf"); self.d_min_dyn = float("inf"); self.tilt_max = 0.0
        self.n_replan = 0; self.n_fail = 0; self.n_plan = 0; self.fe = []; self.be = []
        self.t_dung = None; self.dung_max = 0.0   # [M7a doi hinh] dung yen lien tuc dai nhat (s)


class MetricLoggerNhieu(object):
    def __init__(self):
        g = rospy.get_param
        self.out_csv = g("~out_csv", "/tmp/nhieu_uav.csv"); self.map_name = g("~map_name", "OUT")
        self.config = g("~config", "GD"); self.trial = int(g("~trial", 0)); self.n = int(g("~n_uav", 3))
        self.goal_z = float(g("~goal_z", 0.5)); self.timeout = float(g("~timeout", 70.0))
        self.goal_tol = float(g("~goal_tol", 0.6)); self.R = float(g("~uav_radius", 0.267))
        self.goal_delay = float(g("~goal_delay", 4.0)); self.takeoff_h = float(g("~takeoff_height", 0.5))
        goals = [tuple(float(v) for v in s.split(",")) for s in g("~goals", "").split(";") if s.strip()]
        assert len(goals) == self.n, "~goals phai co %d diem" % self.n
        fm = [tuple(float(v) for v in s.split(",")) for s in g("~formation", "").split(";") if s.strip()]
        self.form = np.array(fm) if len(fm) == self.n else None; self.eF = []   # [M7a doi hinh]
        self.u = [Uav(i, (gx, gy, self.goal_z)) for i, (gx, gy) in enumerate(goals)]
        self.lock = threading.Lock(); self.finished = False; self.goal_sent = False; self.t_start = None
        self.kd = None; self.objs = {}
        self.d_uav = float("inf"); self.pair = ""; self.t_uav = None; self.cham = set(); self.n_hit = 0
        self.goal_pubs = [rospy.Publisher("/uav%d/waypoint_generator/waypoints" % i, Path, queue_size=1, latch=True)
                          for i in range(self.n)]
        rospy.Subscriber("/map_generator/global_cloud", PointCloud2, self.cb_cloud, queue_size=1)
        rospy.Subscriber("/dynamic/obj", Marker, self.cb_obj, queue_size=100)
        for i in range(self.n):
            rospy.Subscriber("/uav%d/visual_slam/odom" % i, Odometry, self.cb_odom, i, queue_size=100)
            rospy.Subscriber("/uav%d/benchmark/timing" % i, Float64MultiArray, self.cb_timing, i, queue_size=50)
            rospy.Subscriber("/uav%d/planning/bspline" % i, Bspline, self.cb_bspline, i, queue_size=10)
        rospy.Timer(rospy.Duration(0.2), self.cb_tick)
        if self.form is not None: rospy.Timer(rospy.Duration(0.1), self.cb_form)   # [M7a doi hinh]
        rospy.loginfo("[metric_logger_nhieu] %d UAV, dich %s, luot %d", self.n, goals, self.trial)

    def cb_cloud(self, msg):
        if self.kd is not None: return
        pts = np.array([q[:3] for q in pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)], dtype=np.float32)
        if len(pts): self.kd = cKDTree(pts)

    def cb_obj(self, msg):
        with self.lock:
            self.objs[msg.id] = {"c": np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z]),
                                 "scale": np.array([msg.scale.x, msg.scale.y, msg.scale.z]), "type": msg.type}

    def cb_bspline(self, msg, i):
        with self.lock:
            if self.goal_sent and not self.finished: self.u[i].n_plan += 1

    def cb_timing(self, msg, i):
        with self.lock:
            if self.finished or not self.goal_sent or len(msg.data) < 3: return
            u = self.u[i]
            if msg.data[2] > 0.5: u.fe.append(msg.data[0]); u.be.append(msg.data[1]); u.n_replan += 1
            else: u.n_fail += 1

    def cb_odom(self, msg, i):
        with self.lock:
            if self.finished: return
            u = self.u[i]
            p = np.array([msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z])
            u.p = p
            if not self.goal_sent:
                if u.start is None: u.start = p.copy()
                return
            # khoang cach giua cac UAV: suot luot (ke ca UAV da toi dich dang treo)
            now = rospy.Time.now().to_sec()
            for v in self.u:
                if v.i == i or v.p is None: continue
                d = float(np.linalg.norm(p - v.p)); k = (min(i, v.i), max(i, v.i))
                if d < self.d_uav: self.d_uav, self.pair, self.t_uav = d, "%d-%d" % k, now - self.t_start
                if d < 2 * self.R:
                    if k not in self.cham:
                        self.cham.add(k); self.n_hit += 1
                        rospy.logwarn("[metric_logger_nhieu] UAV %d va UAV %d CHAM NHAU: tam-tam %.3f m", k[0], k[1], d)
                else:
                    self.cham.discard(k)
            if u.reached: return
            if u.airborne:   # [M7a doi hinh] dung yen lien tuc
                sp = math.sqrt(msg.twist.twist.linear.x ** 2 + msg.twist.twist.linear.y ** 2 + msg.twist.twist.linear.z ** 2)
                if sp < 0.1:
                    if u.t_dung is None: u.t_dung = now
                    u.dung_max = max(u.dung_max, now - u.t_dung)
                else:
                    u.t_dung = None
            if u.prev is not None: u.L += float(np.linalg.norm(p - u.prev))
            u.prev = p
            q = msg.pose.pose.orientation
            u.tilt_max = max(u.tilt_max, math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x * q.x + q.y * q.y))))))
            if not u.airborne and p[2] >= self.takeoff_h - 0.1: u.airborne = True
            if u.airborne:
                if self.kd is not None: u.d_min = min(u.d_min, float(self.kd.query(p)[0]))
                for o in self.objs.values(): u.d_min_dyn = min(u.d_min_dyn, sdf_obj(p, o))
            if np.linalg.norm(p - u.goal) < self.goal_tol:
                u.reached = True; u.T_f = now - self.t_start
                rospy.loginfo("[metric_logger_nhieu] UAV %d toi dich sau %.1f s", i, u.T_f)
                if all(v.reached for v in self.u): self._finish("moi UAV toi dich")

    def cb_form(self, _e):   # [M7a doi hinh] sai so doi hinh, 10 Hz
        with self.lock:
            if self.finished or not self.goal_sent or any(v.p is None for v in self.u): return
            e = [np.linalg.norm((self.u[i].p[:2] - self.u[j].p[:2]) - (self.form[i] - self.form[j]))
                 for i in range(self.n) for j in range(i + 1, self.n)]
            self.eF.append(float(np.mean(e)))

    def cb_tick(self, _e):
        with self.lock:
            if self.finished: return
            now = rospy.Time.now().to_sec()
            if not self.goal_sent:
                if self.kd is not None and all(v.p is not None for v in self.u):
                    if not hasattr(self, "_ready"): self._ready = now
                    elif now - self._ready >= self.goal_delay: self._send_goals()
                return
            if now - self.t_start > self.timeout: self._finish("het thoi gian")

    def _send_goals(self):
        for u, pub in zip(self.u, self.goal_pubs):
            path = Path(); path.header.frame_id = "world"; path.header.stamp = rospy.Time.now()
            ps = PoseStamped(); ps.header = path.header
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = u.goal; ps.pose.orientation.w = 1.0
            path.poses.append(ps); pub.publish(path)
            u.prev = u.p.copy() if u.p is not None else None
        self.goal_sent = True; self.t_start = rospy.Time.now().to_sec()
        rospy.loginfo("[metric_logger_nhieu] Da phat dich cho %d UAV, bat dau do.", self.n)

    def _finish(self, reason):
        if self.finished: return
        self.finished = True
        r = lambda x, k=3: round(float(x), k) if x is not None and math.isfinite(x) else ""
        timed_out = not all(v.reached for v in self.u)
        ok = (not timed_out and self.n_hit == 0 and
              all(v.d_min >= self.R and v.d_min_dyn >= self.R for v in self.u))
        row = {"map": self.map_name, "config": self.config, "trial": self.trial, "n_uav": self.n,
               "success": int(ok), "all_reached": int(not timed_out), "timed_out": int(timed_out),
               "T_all": r(max(v.T_f for v in self.u)) if not timed_out else "",
               "d_uav_min": r(self.d_uav, 4), "uav_pair_min": self.pair, "t_uav_min": r(self.t_uav, 2), "n_uav_hit": self.n_hit,
               "d_min_all": r(min(v.d_min for v in self.u), 4), "d_min_dyn_all": r(min(v.d_min_dyn for v in self.u), 4),
               "e_F_mean": r(np.mean(self.eF)) if self.eF else "", "e_F_p95": r(np.percentile(self.eF, 95)) if self.eF else "",
               "e_F_max": r(max(self.eF)) if self.eF else "",
               "stamp": rospy.Time.now().to_sec()}
        for v in self.u:
            fe = np.array(v.fe) if v.fe else np.array([0.0]); be = np.array(v.be) if v.be else np.array([0.0])
            vals = {"reached": int(v.reached), "T_f": r(v.T_f), "L": r(v.L), "d_min": r(v.d_min, 4), "d_min_dyn": r(v.d_min_dyn, 4),
                    "tilt_max": r(v.tilt_max, 1), "N_replan": v.n_replan, "N_fail": v.n_fail, "n_plan": v.n_plan,
                    "t_fe_mean": r(fe.mean()), "t_fe_max": r(fe.max()), "t_be_mean": r(be.mean()), "t_be_max": r(be.max()), "dung_max": r(v.dung_max, 2),
                    "start_x": r(v.start[0]) if v.start is not None else "", "start_y": r(v.start[1]) if v.start is not None else "",
                    "goal_x": v.goal[0], "goal_y": v.goal[1]}
            row.update({"u%d_%s" % (v.i, k): x for k, x in vals.items()})
        F = fields(self.n)
        d = os.path.dirname(self.out_csv)
        if d and not os.path.isdir(d): os.makedirs(d)
        new_file = not os.path.isfile(self.out_csv)
        if not new_file:
            with open(self.out_csv, newline="") as fc:
                if fc.readline().strip().split(",") != F:
                    rospy.logfatal("[metric_logger_nhieu] Tieu de CSV cu khong khop - hay xoa %s", self.out_csv)
                    rospy.signal_shutdown("lech luoc do CSV"); return
        with open(self.out_csv, "a", newline="") as f:
            w = csv.DictWriter(f, fieldnames=F)
            if new_file: w.writeheader()
            w.writerow(row)
        rospy.loginfo("[metric_logger_nhieu] Ket thuc (%s) | thanh cong=%d | T_all=%s | UAV-UAV min %s m (%s) | cham nhau %d",
                      reason, row["success"], row["T_all"], row["d_uav_min"], self.pair, self.n_hit)
        rospy.Timer(rospy.Duration(1.0), lambda e: rospy.signal_shutdown("xong luot chay"), oneshot=True)


if __name__ == "__main__":
    rospy.init_node("metric_logger_nhieu")
    MetricLoggerNhieu()
    rospy.spin()
