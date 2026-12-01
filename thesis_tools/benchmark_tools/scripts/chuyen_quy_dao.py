#!/usr/bin/env python3
"""[Luan van - M7a] Chuyen quy dao cua MOT UAV cho cac UAV khac.

Nghe B-spline UAV nay vua phat (planning/bspline, tuong doi -> /uavN/planning/bspline), lay mau vi tri moi
dt giay tu start_time toi het quy dao, phat nav_msgs/Path len swarm/traj (-> /uavN/swarm/traj). Moi pose mang
thoi diem TUYET DOI (start_time + t) trong header.stamp. Bo ban do cua UAV hang xom (SDFMap, tham so
sdf_map/neighbors) doc Path nay va dua UAV nay vao bo du doan P3 nhu mot vat can dong biet truoc quy dao.
Dung Path (goi nav_msgs) vi plan_env khong duoc phu thuoc goi chua message Bspline (plan_manage).
"""
import numpy as np
import rospy
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from plan_manage.msg import Bspline


def de_boor(kn, P, p, u):
    k = int(np.clip(np.searchsorted(kn, u, side="right") - 1, p, len(kn) - p - 2))
    d = [P[j + k - p].copy() for j in range(p + 1)]
    for r in range(1, p + 1):
        for j in range(p, r - 1, -1):
            a = (u - kn[j + k - p]) / (kn[j + 1 + k - r] - kn[j + k - p])
            d[j] = (1.0 - a) * d[j - 1] + a * d[j]
    return d[p]


def on_bspline(msg):
    P = np.array([[q.x, q.y, q.z] for q in msg.pos_pts])
    kn = np.array(msg.knots)
    p = msg.order
    if len(P) <= p:
        return
    dur = kn[len(kn) - p - 1] - kn[p]
    path = Path()
    path.header.frame_id = "world"
    path.header.stamp = msg.start_time
    for t in list(np.arange(0.0, dur, DT)) + [dur - 1e-6]:
        ps = PoseStamped()
        ps.header.frame_id = "world"
        ps.header.stamp = msg.start_time + rospy.Duration.from_sec(float(t))
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = de_boor(kn, P, p, kn[p] + t)
        ps.pose.orientation.w = 1.0
        path.poses.append(ps)
    pub.publish(path)


if __name__ == "__main__":
    rospy.init_node("chuyen_quy_dao")
    DT = float(rospy.get_param("~dt", 0.05))
    pub = rospy.Publisher("swarm/traj", Path, queue_size=5, latch=True)
    rospy.Subscriber("planning/bspline", Bspline, on_bspline, queue_size=10)
    rospy.spin()
