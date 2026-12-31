#!/usr/bin/env python3
"""Drives a route in a closed loop through final_3D.launch, without hardware.

Starts its own localhost master and never publishes to /cmd_vel. The simulated
Warthog has a ray-cast LiDAR (with the blocked rays and echoes of the real one)
and turns as sluggishly as in the logs of 2026-12-29/30: its wheels first have
to overcome the scrub friction. Prints one line of results; exit code 0 means
that the route was completed (if it can be) without touching an obstacle.

  python3 route_simulation.py corners
  python3 route_simulation.py person --echo --launch max_yaw_rate:=0.5
"""
import argparse
import json
import math
import os
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import numpy as np

LENGTH, WIDTH = 1.52, 1.38
LIDAR_Z, BASE_HEIGHT = 0.93, 0.30


def box(x, y, sx, sy, height=1.7):
    return (x - sx / 2, y - sy / 2, x + sx / 2, y + sy / 2, height)


# route: way points in the map frame, start: x, y, yaw, boxes: x0, y0, x1, y1, height
# moving: box size, start, velocity, time at which it starts to move
SCENES = {
    "straight": dict(route=[(0, 0), (12, 0), (24, 1), (36, 0)]),
    "corners": dict(route=[(0, 0), (12, 0), (12, 12), (24, 12), (30, 22)]),
    "sharp": dict(route=[(0, 0), (12, 0), (4, 9), (16, 11)]),
    "dense": dict(route=[(0, 0), (3, 0), (6, 0.4), (9, 1.6), (11.4, 3.4), (13, 6), (13.6, 9), (13.6, 12), (13.6, 15)]),
    "back": dict(route=[(0, 0), (12, 0), (1, 1.5)]),
    # one obstacle on the line, one beside it
    "person": dict(route=[(0, 0), (10, 0), (22, 0)], boxes=[box(5, 0.1, 0.5, 0.5), box(15, -0.4, 0.6, 0.6)]),
    # an obstacle where the corner would be cut, and one behind the corner
    "corner_box": dict(route=[(0, 0), (12, 0), (12, 14)], boxes=[box(9.6, 2.4, 0.8, 0.8), box(12.3, 7.5, 0.6, 0.6)]),
    # something stands on the way point of the corner
    "blocked_corner": dict(route=[(0, 0), (12, 0), (12, 14)], boxes=[box(12, 0, 1.0, 1.0)]),
    # 2.4 m between two walls, entered through a corner
    "passage": dict(route=[(0, 0), (10, 0), (10, 16)], boxes=[box(8.6, 9, 0.4, 6), box(11.4, 9, 0.4, 6)]),
    # 2.0 m door in a wall across the route
    "door": dict(route=[(0, 0), (16, 0)], boxes=[box(7, 3.5, 0.3, 5), box(7, -3.5, 0.3, 5)]),
    # posts on alternating sides
    "slalom": dict(route=[(0, 0), (20, 0)], boxes=[box(5, 0.5, 0.3, 0.3), box(9, -0.5, 0.3, 0.3), box(13, 0.5, 0.3, 0.3)]),
    # 1.7 m door, the body is 1.38 m wide
    "narrow": dict(route=[(0, 0), (16, 0)], boxes=[box(7, 3.35, 0.3, 5), box(7, -3.35, 0.3, 5)]),
    # back to the first way point through all others, as HOME does
    "home": dict(route=[(0, 0), (12, 0), (12, 12), (24, 12), (30, 22)], start=(30, 22, 1.03), goals=["reverse_waypoint_order:=true"]),
    # GNSS moves the map by 1 m while driving, shortly before the corner
    "gnss_step": dict(route=[(0, 0), (12, 0), (12, 14)], gnss_step=(6.0, 0.6, -0.8)),
    # someone crosses the route
    "crossing": dict(route=[(0, 0), (18, 0)], moving=((0.5, 0.5, 1.7), (7, -4), (0, 0.8), 1.0)),
    # moving obstacles timed to meet the robot, for moving_obstacle_speed; nobody makes way
    "crossing_fast": dict(route=[(0, 0), (18, 0)], moving=((0.4, 0.5, 1.7), (8.8, -12.6), (0, 1.4), 0.0)),
    "diagonal": dict(route=[(0, 0), (18, 0)], moving=((0.45, 0.45, 1.7), (13.65, -5.65), (-0.707, 0.707), 0.0)),
    "cyclist": dict(route=[(0, 0), (18, 0)], moving=((0.5, 1.7, 1.7), (8.8, -27), (0, 3.0), 0.0)),
    "head_on": dict(route=[(0, 0), (18, 0)], moving=((0.4, 0.5, 1.7), (15.3, 0.15), (-0.7, 0), 0.0)),
    "head_on_fast": dict(route=[(0, 0), (18, 0)], moving=((0.4, 0.5, 1.7), (22, 0.15), (-1.4, 0), 0.0)),
    "walker_ahead": dict(route=[(0, 0), (18, 0)], moving=((0.4, 0.5, 1.7), (4, 0.2), (0.8, 0), 0.0)),
    # a wall across the route: the way point cannot be reached, only the clearance counts
    "wall": dict(route=[(0, 0), (14, 0)], boxes=[box(8, 0, 0.3, 16)], reachable=False),
}


def clearance(x, y, yaw, boxes):
    """Distance between the body and the nearest box, 0 when they touch."""
    c, s = math.cos(yaw), math.sin(yaw)
    best = 99.0
    n = 9
    u = np.concatenate([np.linspace(-1, 1, n), np.linspace(-1, 1, n), np.full(n, 1.0), np.full(n, -1.0)])
    v = np.concatenate([np.full(n, 1.0), np.full(n, -1.0), np.linspace(-1, 1, n), np.linspace(-1, 1, n)])
    bx, by = u * LENGTH / 2, v * WIDTH / 2
    px, py = x + c * bx - s * by, y + s * bx + c * by
    for x0, y0, x1, y1, _ in boxes:
        d = np.hypot(np.maximum(np.maximum(x0 - px, px - x1), 0), np.maximum(np.maximum(y0 - py, py - y1), 0)).min()
        gx, gy = np.meshgrid(np.linspace(x0, x1, 7), np.linspace(y0, y1, 7))
        lx, ly = c * (gx - x) + s * (gy - y), -s * (gx - x) + c * (gy - y)
        if ((abs(lx) < LENGTH / 2) & (abs(ly) < WIDTH / 2)).any():
            d = 0.0
        best = min(best, float(d))
    return best


class Warthog:
    """Speed follows with a lag, turning works against the friction of the wheels."""
    def __init__(self, x, y, yaw):
        self.x, self.y, self.yaw, self.v, self.w, self.integral = x, y, yaw, 0.0, 0.0, 0.0

    def step(self, v, w, dt):
        self.v += dt * (v - self.v) / 0.35
        error = w - self.w
        self.integral += 0.35 * error * dt
        if abs(w) < 0.02:
            self.integral *= 0.96 ** (dt / 0.01)
        effort = self.integral + 0.87 * error
        turn = math.copysign(0.46 * max(0.0, abs(effort) - 0.34), effort)
        if abs(self.w) < 0.06 and abs(effort) < 0.62:
            turn = 0.1 * w
        self.w += dt * (turn - self.w) / 0.25
        self.yaw += self.w * dt
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt


class Lidar:
    def __init__(self, occlusion, echo):
        elevation = np.concatenate([[-55, -52, -49, -46, -43, -40, -36.7, -33.6, -30.7, -27.6, -24.9, -22, -19, -16],
                                    np.linspace(-14, 12, 18)])
        azimuth = np.arange(-180, 180, 0.6)
        e, a = [g.ravel() for g in np.meshgrid(elevation, azimuth, indexing="ij")]
        self.random = np.random.RandomState(1)
        r, q = np.radians(e), np.radians(a)
        self.rays = np.stack([np.cos(r) * np.cos(q), np.cos(r) * np.sin(q), np.sin(r)], axis=1)
        self.blocked = np.zeros(len(e), bool)
        for low, high, limit in occlusion:
            self.blocked |= (a >= low) & (a < high) & (e < limit)
        # The body reflects these rays; they come back from 1.2 m below the ground.
        self.echo = self.blocked & echo & (a >= -14) & (a <= -11) & (e > -37)

    def scan(self, robot, boxes):
        c, s = math.cos(robot[2]), math.sin(robot[2])
        d = np.stack([c * self.rays[:, 0] - s * self.rays[:, 1], s * self.rays[:, 0] + c * self.rays[:, 1], self.rays[:, 2]], axis=1)
        origin = np.array([robot[0], robot[1], LIDAR_Z + BASE_HEIGHT])
        with np.errstate(divide="ignore", invalid="ignore"):
            best = np.where(d[:, 2] < 0, -origin[2] / d[:, 2], np.inf)
            for x0, y0, x1, y1, height in boxes:
                t1 = (np.array([x0, y0, -1.0]) - origin) / d
                t2 = (np.array([x1, y1, height]) - origin) / d
                near, far = np.minimum(t1, t2).max(axis=1), np.maximum(t1, t2).min(axis=1)
                best = np.where((near > 0) & (near <= far), np.minimum(best, near), best)
        best[self.blocked] = np.inf
        flicker = self.echo & (self.random.rand(len(best)) < 0.5)
        best[flicker] = (LIDAR_Z + BASE_HEIGHT + 1.2) / -d[flicker, 2]
        keep = (best > 1.2) & (best < 30.0)
        return self.rays[keep] * (best[keep] + self.random.normal(0, 0.01, keep.sum()))[:, None]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("scene", choices=sorted(SCENES))
    parser.add_argument("--echo", action="store_true", help="add the LiDAR echoes caused by the robot body")
    parser.add_argument("--timeout", type=float, default=90.0, help="s for the route")
    parser.add_argument("--launch", nargs="*", default=[], help="more arguments for final_3D.launch")
    parser.add_argument("--goals", nargs="*", default=[], help="more arguments for send_goals_3D.launch")
    parser.add_argument("--seed", type=int, default=0, help="move obstacles and start a little, to repeat a scene differently")
    parser.add_argument("--name", default="")
    parser.add_argument("--log", help="write the motion to this .npz file")
    parser.add_argument("--record", help="run the recorder of final_3D.launch as well, into this folder")
    options = parser.parse_args()
    scene = dict(SCENES[options.scene])
    shift = np.random.RandomState(options.seed).uniform(-1, 1, 6) if options.seed else np.zeros(6)
    if "boxes" in scene:   # all of them together: gaps keep their width
        dx, dy = 0.3 * shift[:2]
        scene["boxes"] = [(x0 + dx, y0 + dy, x1 + dx, y1 + dy, height) for x0, y0, x1, y1, height in scene["boxes"]]
    sock = socket.socket()
    sock.bind(("127.0.0.1", 0))
    port = sock.getsockname()[1]
    sock.close()
    directory = Path(tempfile.mkdtemp(prefix="warthog_3d_route_"))
    os.environ.update(ROS_MASTER_URI="http://127.0.0.1:%d" % port, ROS_IP="127.0.0.1", ROS_HOSTNAME="127.0.0.1",
                      ROS_HOME=str(directory / "ros"), ROS_LOG_DIR=str(directory / "logs"))
    processes = []

    def launch(label, command):
        handle = open(directory / (label + ".log"), "w")
        processes.append((subprocess.Popen(command, stdout=handle, stderr=subprocess.STDOUT, start_new_session=True), handle))

    try:
        launch("master", ["roscore", "-p", str(port)])
        time.sleep(2.0)
        import rospkg
        import rospy
        import tf2_ros
        import utm
        import yaml
        from geometry_msgs.msg import PointStamped, TransformStamped, Twist
        from nav_msgs.msg import Odometry
        from sensor_msgs import point_cloud2
        from sensor_msgs.msg import Imu, NavSatFix, PointCloud2, PointField
        from std_msgs.msg import Bool, Header, Int32
        rospy.init_node("route_simulation", disable_signals=True)
        packages = rospkg.RosPack()
        table = Path(packages.get_path("warthog_campus_navigation")) / "config" / "self_occlusion.yaml"
        occlusion = yaml.safe_load(table.read_text())["self_occlusion"] if table.exists() else OCCLUSION
        lidar = Lidar(occlusion, options.echo)
        route = scene["route"]
        x, y, yaw = scene.get("start", (route[0][0], route[0][1], math.atan2(route[1][1] - route[0][1], route[1][0] - route[0][0])))
        robot = Warthog(x + 0.3 * shift[2], y + 0.3 * shift[3], yaw + 0.1 * shift[4])
        lock = threading.RLock()
        state = dict(shift=(0.0, 0.0), cmd=(0.0, 0.0), received=0.0, reached=0, done=None, false=0, terrain=0, back=0, begin=None)
        log, aims = [], []
        east, north, zone, letter = utm.from_latlon(21.0, 105.8)

        def boxes(t):
            result = list(scene.get("boxes", []))
            if "moving" in scene:
                (sx, sy, height), (mx, my), (vx, vy), start = scene["moving"]
                t = max(0.0, t - start)
                result.append(box(mx + vx * t, my + vy * t, sx, sy, height))
            return result

        def elapsed():
            return time.monotonic() - state["begin"] if state["begin"] else 0.0

        odom_pub = rospy.Publisher("/outdoor_waypoint_nav/odometry/filtered", Odometry, queue_size=5)
        imu_pub = rospy.Publisher("/imu/data_new", Imu, queue_size=5)
        cloud_pub = rospy.Publisher("/rslidar_points", PointCloud2, queue_size=2)
        fix_pub = rospy.Publisher("/outdoor_waypoint_nav/gps/fix_arrival_3D", NavSatFix, queue_size=2)
        tf = tf2_ros.TransformBroadcaster()
        static = tf2_ros.StaticTransformBroadcaster()
        fixed = []
        for parent, child, tx, ty in (("map", "odom", 0, 0), ("map", "utm", -east, -north), ("base_link", "imu_link", 0, 0)):
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = rospy.Time.now(), parent, child
            t.transform.translation.x, t.transform.translation.y, t.transform.rotation.w = tx, ty, 1.0
            fixed.append(t)
        static.sendTransform(fixed)

        def move_map(sx, sy):
            state["shift"] = (sx, sy)
            fixed[0].header.stamp = rospy.Time.now()
            fixed[0].transform.translation.x, fixed[0].transform.translation.y = sx, sy
            static.sendTransform(fixed)

        def on_command(m):
            with lock:
                state["cmd"], state["received"] = (m.linear.x, m.angular.z), time.monotonic()

        def on_state(m):   # poses that jump back in time
            stamp = m.header.stamp.to_sec()
            if stamp < state.get("stamp", 0) - 0.01:
                state["back"] += 1
            state["stamp"] = stamp

        def on_terrain(m):   # obstacle points where nothing stands
            points = np.array(list(point_cloud2.read_points(m, ("x", "y", "z", "intensity"), True)))
            state["terrain"] += 1
            if len(points):
                p = points[(points[:, 3] > 0.15) & (np.hypot(points[:, 0] - robot.x, points[:, 1] - robot.y) < 7)]
                for x0, y0, x1, y1, _ in boxes(elapsed()):
                    p = p[(p[:, 0] < x0 - 0.5) | (p[:, 0] > x1 + 0.5) | (p[:, 1] < y0 - 0.5) | (p[:, 1] > y1 + 0.5)]
                state["false"] += len(p) > 2

        rospy.Subscriber("/campus_3d/test_cmd", Twist, on_command, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber("/campus_3d/state_estimation", Odometry, on_state, queue_size=50)
        rospy.Subscriber("/campus_3d/terrain_map", PointCloud2, on_terrain, queue_size=1)
        rospy.Subscriber("/campus_3d/way_point", PointStamped, lambda m: aims.append((elapsed(), m.point.x, m.point.y)), queue_size=5)
        rospy.Subscriber("/outdoor_waypoint_nav/waypoint_reached_index", Int32, lambda m: state.update(reached=m.data), queue_size=5)
        rospy.Subscriber("/outdoor_waypoint_nav/waypoint_following_status", Bool, lambda m: state.update(done=m.data), queue_size=5)

        stop = threading.Event()

        def move():
            last, tick = time.monotonic(), 0
            while not stop.is_set():
                time.sleep(0.01)
                now = time.monotonic()
                with lock:
                    v, w = state["cmd"] if now - state["received"] < 0.5 else (0.0, 0.0)
                    robot.step(v, w, min(0.05, now - last))
                    pose = (robot.x, robot.y, robot.yaw, robot.v, robot.w)
                last = now
                tick += 1
                if tick % 2:
                    continue
                stamp = rospy.Time.now()
                t = TransformStamped(header=Header(stamp=stamp, frame_id="odom"), child_frame_id="base_link")
                t.transform.translation.x, t.transform.translation.y = pose[:2]
                t.transform.rotation.z, t.transform.rotation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
                tf.sendTransform(t)
                odom = Odometry(header=t.header, child_frame_id="base_link")
                odom.pose.pose.position.x, odom.pose.pose.position.y = pose[:2]
                odom.pose.pose.orientation = t.transform.rotation
                odom.twist.twist.linear.x, odom.twist.twist.angular.z = pose[3:]
                odom_pub.publish(odom)
                imu = Imu(header=Header(stamp=stamp, frame_id="imu_link"), orientation=t.transform.rotation)
                imu.angular_velocity.z, imu.linear_acceleration.z = pose[4], 9.81
                imu_pub.publish(imu)
                if state["begin"]:
                    log.append((elapsed(),) + pose + (v, w, clearance(*pose[:3], boxes(elapsed()))))
                if tick % 20 == 0:
                    fix = NavSatFix(header=Header(stamp=stamp, frame_id="gps_link"))
                    fix.status.status = 2
                    fix.latitude, fix.longitude = utm.to_latlon(
                        east + pose[0] + state["shift"][0], north + pose[1] + state["shift"][1], zone, letter)
                    fix.position_covariance = [0.0004, 0, 0, 0, 0.0004, 0, 0, 0, 0.001]
                    fix.position_covariance_type = 3
                    fix_pub.publish(fix)

        def scan():
            fields = [PointField(n, 4 * i, PointField.FLOAT32, 1) for i, n in enumerate(("x", "y", "z", "intensity"))]
            start = time.monotonic()
            while not stop.is_set():
                stamp = rospy.Time.now()
                with lock:
                    pose = (robot.x, robot.y, robot.yaw)
                points = lidar.scan(pose, boxes(elapsed()))
                start += 0.1   # a sweep is published when it is complete, stamped at its first point
                time.sleep(max(0.0, start - time.monotonic()))
                cloud = PointCloud2(header=Header(stamp=stamp, frame_id="rslidar"), height=1, width=len(points), fields=fields,
                                    point_step=16, row_step=16 * len(points), is_dense=True)
                cloud.data = np.hstack([points, np.zeros((len(points), 1))]).astype(np.float32).tobytes()
                cloud_pub.publish(cloud)

        threads = [threading.Thread(target=f, daemon=True) for f in (move, scan)]
        for thread in threads:
            thread.start()
        launch("final", ["roslaunch", "outdoor_waypoint_nav", "final_3D.launch", "run_lidar:=false", "run_imu:=false", "run_gps:=false",
                         "run_localization:=false", "run_startup_guard:=false", "launch_rviz:=false", "record_data:=false",
                         "run_scenario:=false", "command_output_topic:=/campus_3d/test_cmd"] + options.launch)
        if options.record:
            launch("record", ["roslaunch", "warthog_campus_navigation", "record_3D.launch", "lidar_hz:=0",
                              "output_dir:=" + os.path.abspath(options.record)])
        rospy.wait_for_message("/campus_3d/terrain_map", PointCloud2, timeout=40)
        rospy.wait_for_message("/move_base/status", rospy.AnyMsg, timeout=40)
        time.sleep(2.0)
        file = directory / "route.txt"
        file.write_text("\n".join("%.10f %.10f" % utm.to_latlon(east + px, north + py, zone, letter) for px, py in route) + "\n")
        relative = "/" + os.path.relpath(str(file), packages.get_path("outdoor_waypoint_nav"))
        state.update(false=0, terrain=0, back=0)
        launch("goals", ["roslaunch", "warthog_campus_navigation", "send_goals_3D.launch", "coordinates_file:=" + relative] +
               scene.get("goals", []) + options.goals)
        limit = time.monotonic() + 20
        while abs(state["cmd"][0]) + abs(state["cmd"][1]) < 0.02 and time.monotonic() < limit:
            time.sleep(0.02)
        state["begin"] = time.monotonic()
        while state["done"] is None and elapsed() < options.timeout:
            time.sleep(0.05)
            if "gnss_step" in scene and state["shift"] == (0.0, 0.0) and elapsed() > scene["gnss_step"][0]:
                move_map(*scene["gnss_step"][1:])
        time.sleep(0.5)
        stop.set()
        for thread in threads:
            thread.join(2.0)
        data = np.array(log)
        if options.log:
            np.savez(options.log, motion=data, aims=np.array(aims), route=np.array(route), boxes=np.array(boxes(0) or np.zeros((0, 5))))
        t, v, w, cv, cw, gap = data[:, 0], data[:, 4], data[:, 5], data[:, 6], data[:, 7], data[:, 8]
        dt = np.diff(t, prepend=t[0])
        top = max(0.01, np.abs(cw).max())
        dips, high, low, down = 0, 0.0, 0.0, False   # speed drops of 0.25 m/s that recover
        for s in np.abs(cv):
            if not down:
                high = max(high, s)
                down, low = s < high - 0.25, s
            else:
                low = min(low, s)
                if s > low + 0.25:
                    down, high, dips = False, s, dips + 1
        turning = cw[np.abs(cw) > 0.1]
        done = state["done"] is True
        ok = gap.min() > 0 and (done or not scene.get("reachable", True))
        print(json.dumps(dict(
            scene=options.scene, seed=options.seed, name=options.name, ok=bool(ok), done=done, time=round(float(t[-1]), 1), reached=state["reached"],
            length=round(float((np.abs(v) * dt).sum()), 1), turned_deg=round(float(np.degrees((np.abs(w) * dt).sum()))),
            weave=int((np.diff(np.sign(turning)) != 0).sum()), saturated_pct=round(float(100 * dt[np.abs(cw) > 0.96 * top].sum() / t[-1])),
            dips=dips, below_half_s=round(float(dt[np.abs(cv) < 0.5].sum()), 1), reverse_s=round(float(dt[cv < -0.05].sum()), 1),
            gap_m=round(float(gap.min()), 2), contact_speed=round(float(abs(v[gap <= 0][0])), 2) if gap.min() <= 0 else None, false_obstacle_pct=round(100.0 * state["false"] / max(1, state["terrain"])),
            stale_poses=state["back"])), flush=True)
        return 0 if ok else 1
    finally:
        for process, _ in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
        for process, handle in reversed(processes):
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=2)
            handle.close()


# Used when the package has no config/self_occlusion.yaml: the sectors next to the echo.
OCCLUSION = [[-34, -29, -32.2], [-29, -9, -35.2], [9, 29, -35.2]]

if __name__ == "__main__":
    sys.exit(main())
