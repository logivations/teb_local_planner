#!/usr/bin/env python3
"""Extract TEB benchmark cycles from an AMR rosbag (MCAP).

One cycle per recorded /cmd_vel (= one computeVelocityCommands of the drive): robot pose in odom,
measured twist, map->odom, and the newest /global_plan (TEB's own pruned plan, map frame) and
/obstacles (odom frame) before it. Text output, read by teb_bench.

    extract_scenario.py drive.mcap drive.scn [--window START END]...

--window keeps the cycles between two unix times (several windows: e.g. the stretches one controller
drove, which the bag does not tell apart: every TEB controller publishes the same topics).
"""
import argparse
import math

from mcap_ros2.reader import read_ros2_messages


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bag")
    parser.add_argument("out")
    parser.add_argument("--window", nargs=2, type=float, action="append", metavar=("START", "END"))
    args = parser.parse_args()
    bag, out = args.bag, args.out
    topics = ["/tf", "/odometry/filtered", "/obstacles", "/global_plan", "/cmd_vel"]
    map_odom = odom_base = vel = None
    plan = obst = None
    plan_id = obst_id = 0
    written_plan = written_obst = -1
    n = 0
    with open(out, "w") as f:
        for m in read_ros2_messages(bag, topics=topics):
            t, r = m.channel.topic, m.ros_msg
            if t == "/tf":
                for x in r.transforms:
                    tr = (x.transform.translation.x, x.transform.translation.y, yaw(x.transform.rotation))
                    if x.header.frame_id == "map" and x.child_frame_id == "odom":
                        map_odom = tr
                    elif x.header.frame_id == "odom" and x.child_frame_id == "base_link":
                        odom_base = tr
            elif t == "/odometry/filtered":
                vel = (r.twist.twist.linear.x, r.twist.twist.angular.z)
            elif t == "/obstacles":
                obst, obst_id = r, obst_id + 1
            elif t == "/global_plan":
                plan, plan_id = r, plan_id + 1
            elif t == "/cmd_vel":
                if None in (map_odom, odom_base, vel, plan) or not plan.poses:
                    continue
                stamp = m.log_time_ns * 1e-9
                if args.window and not any(start <= stamp <= end for start, end in args.window):
                    continue
                f.write("CYCLE %.6f\n" % (m.log_time_ns * 1e-9))
                f.write("MAP_ODOM %.6f %.6f %.6f\n" % map_odom)
                f.write("POSE %.6f %.6f %.6f\n" % odom_base)
                f.write("VEL %.6f %.6f\n" % vel)
                if plan_id != written_plan:
                    written_plan = plan_id
                    f.write("PLAN %s %d\n" % (plan.header.frame_id, len(plan.poses)))
                    for p in plan.poses:
                        f.write("%.6f %.6f %.6f\n" % (p.pose.position.x, p.pose.position.y, yaw(p.pose.orientation)))
                if obst is not None and obst_id != written_obst:
                    written_obst = obst_id
                    f.write("OBST %s %d\n" % (obst.header.frame_id, len(obst.obstacles)))
                    for o in obst.obstacles:
                        pts = " ".join("%.6f %.6f" % (p.x, p.y) for p in o.polygon.points)
                        f.write("%d %.6f %s\n" % (len(o.polygon.points), o.radius, pts))
                n += 1
    print("cycles:", n)


if __name__ == "__main__":
    main()
