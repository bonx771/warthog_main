#!/usr/bin/env python3
"""Hardware-free integration checks on a NEW isolated localhost ROS master.

No driver is launched and final output is /campus_3d/test_cmd, not the base.
Run after sourcing devel. Logs and temporary waypoint files stay in /tmp.
"""
import argparse
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import threading
import time
import xmlrpc.client


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--normal-gps", action="store_true",
                        help="collect and follow three points with FIX status and 4m^2 variance")
    parser.add_argument("--skip-collection", action="store_true",
                        help="use a temporary route directly to isolate navigation checks")
    parser.add_argument("--two-launches", action="store_true",
                        help="start scenario_final_3D.launch separately instead of through final_3D.launch")
    options = parser.parse_args()
    sock = socket.socket()
    sock.bind(("127.0.0.1", 0))
    port = sock.getsockname()[1]
    sock.close()
    directory = Path(tempfile.mkdtemp(prefix="warthog_3d_test_"))
    os.environ.update(ROS_MASTER_URI="http://127.0.0.1:%d" % port,
                      ROS_IP="127.0.0.1", ROS_HOSTNAME="127.0.0.1",
                      ROS_HOME=str(directory / "ros"), ROS_LOG_DIR=str(directory / "logs"))
    processes = []

    def launch(label, command):
        handle = open(directory / (label + ".log"), "w")
        process = subprocess.Popen(command, stdout=handle, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        processes.append((process, handle))
        return process

    def wait_for(label, condition, timeout=10):
        start = time.monotonic()
        while time.monotonic() - start < timeout:
            if condition():
                print("PASS:", label, flush=True)
                return
            time.sleep(0.05)
        raise AssertionError(label + " timed out; logs: " + str(directory))

    try:
        launch("master", ["roscore", "-p", str(port)])
        def master_ready():
            try:
                return xmlrpc.client.ServerProxy(os.environ["ROS_MASTER_URI"]).getPid("3d_test")[0] == 1
            except OSError:
                return False
        wait_for("isolated master", master_ready)
        import actionlib
        import rospy
        import rospkg
        import tf2_ros
        import utm
        from geometry_msgs.msg import TransformStamped, Twist, Point
        from nav_msgs.msg import Odometry, Path as NavPath
        from sensor_msgs.msg import Imu, PointCloud2, PointField, NavSatFix, Joy
        from sensor_msgs import point_cloud2
        from std_msgs.msg import Header, Bool, Int32, String
        from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
        from robot_localization.srv import ToLL, ToLLResponse, FromLL, FromLLResponse
        from std_srvs.srv import SetBool

        rospy.init_node("campus_3d_integration", disable_signals=True)
        lock = threading.RLock()
        state = dict(x=0.0, y=0.0, yaw=0.0, cmd=Twist(), cloud=True, wall=False,
                     integrate=False, ticks=0, received=0.0, guard="", reached=0,
                     finish=False, home_finish=False, local_path=False,
                     selected_lat=None, initialized=False, plan_end=None, local_end=None)
        pubs = {
            "odom": rospy.Publisher("/outdoor_waypoint_nav/odometry/filtered", Odometry, queue_size=1),
            "odom_alias": rospy.Publisher("/outdoor_waypoint_nav/odometry/filtered_odom", Odometry, queue_size=1),
            "map": rospy.Publisher("/outdoor_waypoint_nav/odometry/filtered_map", Odometry, queue_size=1),
            "imu": rospy.Publisher("/imu/data_new", Imu, queue_size=1),
            "cloud": rospy.Publisher("/rslidar_points", PointCloud2, queue_size=1),
            "gps": rospy.Publisher("/gps/fix", NavSatFix, queue_size=1),
            "ready": rospy.Publisher("/outdoor_waypoint_nav/navigation_ready_obstacle", Bool, queue_size=1, latch=True),
            "estop": rospy.Publisher("/campus_3d/emergency_stop", Bool, queue_size=1, latch=True),
            "joy": rospy.Publisher("/outdoor_waypoint_nav/keyboard_joy", Joy, queue_size=1),
            "outage": rospy.Publisher("/outdoor_waypoint_nav/final/manual_gnss_outage", Bool, queue_size=1, latch=True),
        }
        def command(msg):
            with lock:
                state["cmd"] = msg
                state["received"] = time.monotonic()
        def guard(msg):
            with lock:
                state["guard"] = msg.data
        def progress(msg):
            with lock:
                state["reached"] = msg.data
        def finished(msg):
            with lock:
                state["finish"] = msg.data
        def home_finished(msg):
            with lock:
                state["home_finish"] = msg.data
        rospy.Subscriber("/campus_3d/test_cmd", Twist, command, queue_size=1)
        rospy.Subscriber("/command_guard_3d/status", String, guard, queue_size=1)
        rospy.Subscriber("/outdoor_waypoint_nav/waypoint_reached_index", Int32, progress, queue_size=1)
        rospy.Subscriber("/outdoor_waypoint_nav/waypoint_following_status", Bool, finished, queue_size=1)
        rospy.Subscriber("/outdoor_waypoint_nav/home_navigation_status", Bool, home_finished, queue_size=1)
        def selected(msg):
            with lock:
                state["selected_lat"] = (msg.latitude, msg.longitude)
        def initialized(msg):
            with lock:
                state["initialized"] = msg.data
        rospy.Subscriber("/outdoor_waypoint_nav/gps/fix_selected", NavSatFix, selected, queue_size=1)
        rospy.Subscriber("/outdoor_waypoint_nav/final/gnss_initialized", Bool, initialized, queue_size=1)
        def path_end(msg, key):
            with lock:
                if msg.poses:
                    state[key] = (msg.poses[-1].pose.position.x, msg.poses[-1].pose.position.y)
        rospy.Subscriber("/move_base/NavfnROS/plan", NavPath, lambda m: path_end(m, "plan_end"), queue_size=1)
        rospy.Subscriber("/campus_3d/path", NavPath,
                         lambda m: path_end(m, "local_end"), queue_size=1)

        east, north, zone, letter = utm.from_latlon(21.0, 105.8)
        static = tf2_ros.StaticTransformBroadcaster()
        transforms = []
        for parent, child, x, y in [("map", "odom", 0, 0), ("map", "utm", -east, -north),
                                     ("base_link", "imu_link", 0, 0)]:
            t = TransformStamped()
            t.header.stamp = rospy.Time.now()
            t.header.frame_id = parent
            t.child_frame_id = child
            t.transform.translation.x = x
            t.transform.translation.y = y
            t.transform.rotation.w = 1
            transforms.append(t)
        static.sendTransform(transforms)
        tf = tf2_ros.TransformBroadcaster()
        def to_ll(request):
            lat, lon = utm.to_latlon(east + request.map_point.x, north + request.map_point.y, zone, letter)
            result = ToLLResponse()
            result.ll_point.latitude, result.ll_point.longitude = lat, lon
            return result
        def from_ll(request):
            x, y, _, _ = utm.from_latlon(request.ll_point.latitude, request.ll_point.longitude)
            return FromLLResponse(map_point=Point(x=x-east, y=y-north))
        services = [rospy.Service("/outdoor_waypoint_nav/toLL", ToLL, to_ll),
                    rospy.Service("/outdoor_waypoint_nav/fromLL", FromLL, from_ll)]
        del services  # rospy retains the registered service handlers.

        previous = [time.monotonic()]
        fields = [PointField("x", 0, PointField.FLOAT32, 1), PointField("y", 4, PointField.FLOAT32, 1),
                  PointField("z", 8, PointField.FLOAT32, 1), PointField("intensity", 12, PointField.FLOAT32, 1)]
        def sensors(_event):
            with lock:
                mono = time.monotonic()
                dt = min(0.10, mono-previous[0])
                previous[0] = mono
                cmd = state["cmd"]
                if state["integrate"]:
                    state["x"] += cmd.linear.x * math.cos(state["yaw"]) * dt
                    state["y"] += cmd.linear.x * math.sin(state["yaw"]) * dt
                    state["yaw"] += cmd.angular.z * dt
                x, y, yaw = state["x"], state["y"], state["yaw"]
                state["ticks"] += 1
                tick = state["ticks"]
                publish_cloud, wall = state["cloud"], state["wall"]
            stamp = rospy.Time.now()
            t = TransformStamped()
            t.header = Header(stamp=stamp, frame_id="odom")
            t.child_frame_id = "base_link"
            t.transform.translation.x, t.transform.translation.y = x, y
            t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw/2), math.cos(yaw/2)
            tf.sendTransform(t)
            odom = Odometry(header=t.header, child_frame_id="base_link")
            odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
            odom.pose.pose.orientation = t.transform.rotation
            odom.twist.twist = cmd if state["integrate"] else Twist()
            pubs["odom"].publish(odom)
            pubs["odom_alias"].publish(odom)
            odom.header.frame_id = "map"
            pubs["map"].publish(odom)
            imu = Imu(header=Header(stamp=stamp, frame_id="imu_link"))
            imu.orientation = t.transform.rotation
            imu.angular_velocity.z = cmd.angular.z
            imu.linear_acceleration.z = 9.81
            pubs["imu"].publish(imu)
            if tick % 5 == 0:
                lat, lon = utm.to_latlon(east+x, north+y, zone, letter)
                fix = NavSatFix(header=Header(stamp=stamp, frame_id="gps_link"))
                fix.status.status = 0 if options.normal_gps else 2
                fix.latitude, fix.longitude = lat, lon
                variance = 4.0 if options.normal_gps else 0.0025
                fix.position_covariance = [variance, 0, 0, 0, variance, 0, 0, 0, 4.0]
                fix.position_covariance_type = 3
                pubs["gps"].publish(fix)
                if publish_cloud:
                    points = [(i*0.15, j*0.15, -1.23, 5.0)
                              for i in range(-33, 34) for j in range(-33, 34)]
                    if wall:
                        points += [(1.0, j*0.10, z*0.10-1.23, 20.0)
                                   for j in range(-18, 19) for z in range(3, 13)]
                    pubs["cloud"].publish(point_cloud2.create_cloud(Header(stamp=stamp, frame_id="rslidar"), fields, points))
        timer = rospy.Timer(rospy.Duration(0.02), sensors)
        pubs["ready"].publish(Bool(data=True))

        final_args = ["roslaunch", "outdoor_waypoint_nav", "final_3D.launch",
            "run_lidar:=false", "run_imu:=false", "run_gps:=false", "run_localization:=false",
            "run_startup_guard:=false", "launch_rviz:=false", "record_data:=false", "enable_lidar_deskew:=false",
            "command_output_topic:=/campus_3d/test_cmd"]
        legacy_path = rospkg.RosPack().get_path("outdoor_waypoint_nav")
        route_file = directory / "waypoints.txt"
        route_x = (0, 5.0, 10.0) if options.normal_gps else (0, 2.0, 4.0)
        route_file.write_text("\n".join("%.10f %.10f" % utm.to_latlon(east+dx, north, zone, letter)
                                      for dx in route_x) + "\n")
        relative_route = "/" + os.path.relpath(str(route_file), legacy_path)
        scenario_args = ["run_keyboard:=false", "evaluation_enabled:=false", "trajectory_logging_enabled:=false",
            "waypoint_file:="+relative_route, "waypoint_arrival_radius_m:=0.45",
            "final_waypoint_arrival_radius_m:=0.35"]
        if not options.normal_gps:
            # Keep this regression's short RTK route meaningful during its
            # deliberately injected outage. Normal GPS uses the real 3m default.
            scenario_args.append("degraded_final_arrival_radius_m:=1.0")
        if options.two_launches:
            launches = [launch("final", final_args + ["run_scenario:=false"]),
                        launch("scenario", ["roslaunch", "outdoor_waypoint_nav", "scenario_final_3D.launch"] + scenario_args)]
        else:
            launches = [launch("final", final_args + scenario_args)]
        wait_for("launch stays running", lambda: all(process.poll() is None for process in launches), 5)
        client = actionlib.SimpleActionClient("/move_base", MoveBaseAction)
        if not client.wait_for_server(rospy.Duration(25)):
            raise AssertionError("move_base action server unavailable; " + str(directory))
        limit = time.monotonic() + 15   # the first cloud may still be sparse
        terrain = rospy.wait_for_message("/campus_3d/terrain_map", PointCloud2, timeout=15)
        while terrain.width <= 50 and time.monotonic() < limit:
            terrain = rospy.wait_for_message("/campus_3d/terrain_map", PointCloud2, timeout=15)
        assert terrain.header.frame_id == "odom" and terrain.width > 50
        from nav_msgs.msg import OccupancyGrid
        grid = rospy.wait_for_message("/move_base/global_costmap/costmap", OccupancyGrid, timeout=15)
        assert set(grid.data) == {0}, "global costmap must stay white"
        assert rospy.get_param("/move_base/base_local_planner") == "warthog_campus_navigation/SystemLocalPlanner"
        print("PASS: plugin loaded; full LiDAR-to-terrain pipeline publishes odom-frame clouds", flush=True)
        wait_for("GNSS initializes without RTK" if options.normal_gps else "RTK initializes",
                 lambda: state["initialized"], 45)   # final_3D.launch first waits for RTK
        if not options.two_launches:   # as the operator, press nothing before this message
            wait_for("ready message", lambda: "SẴN SÀNG" in (directory / "final.log").read_text("utf-8", "replace"), 30)

        neutral = Joy(axes=[0.0]*8, buttons=[0]*8)
        def press(button):
            msg = Joy(axes=[0.0]*8, buttons=[0]*8)
            msg.buttons[button] = 1
            pubs["joy"].publish(neutral)
            time.sleep(0.15)
            pubs["joy"].publish(msg)
            time.sleep(0.15)
            pubs["joy"].publish(neutral)

        if options.normal_gps and not options.skip_collection:
            # Use l/y/k through the real scenario wrapper, never a hand-built
            # route, and check the child launch inherited the GPS policy.
            press(4)
            wait_for("3D collector replaces only temporary route", lambda: route_file.stat().st_size == 0, 12)
            assert rospy.get_param("/outdoor_waypoint_nav/waypoint_allow_non_rtk")
            assert rospy.get_param("/outdoor_waypoint_nav/waypoint_normal_max_horizontal_stddev") == 5.0
            for index, dx in enumerate(route_x, 1):
                with lock:
                    state["x"], state["y"] = dx, 0.0
                def at_point():
                    position = state["selected_lat"]
                    if position is None:
                        return False
                    ex, ny, _, _ = utm.from_latlon(*position)
                    return math.hypot(ex-east-dx, ny-north) < 0.1
                wait_for("normal GPS accepted at collection position %d" % index, at_point, 12)
                time.sleep(1.0)  # Let the collector/TF listener receive the same pose.
                press(3)
                wait_for("normal GPS saves waypoint %d" % index,
                         lambda: len(route_file.read_text().splitlines()) >= index, 10)
            press(6)
            time.sleep(1)
            with lock:
                state["x"], state["y"] = 0.0, 0.0
            time.sleep(5)  # Recover the GNSS selector after the simulated reposition.

        goal = MoveBaseGoal()
        goal.target_pose.header = Header(stamp=rospy.Time.now(), frame_id="map")
        goal.target_pose.pose.position.x = 3
        goal.target_pose.pose.orientation.w = 1
        client.send_goal(goal)
        def moving():
            with lock:
                return state["cmd"].linear.x > 0.02 and time.monotonic()-state["received"] < 0.2
        def zero():
            with lock:
                return abs(state["cmd"].linear.x) < 1e-6 and abs(state["cmd"].angular.z) < 1e-6
        wait_for("flat-ground command", moving, 20)
        pubs["outage"].publish(Bool(data=True))
        time.sleep(1)
        wait_for("GNSS outage keeps local navigation continuous", moving, 5)
        pubs["outage"].publish(Bool(data=False))
        time.sleep(0.5)
        with lock:
            assert state["cmd"].linear.x <= 1.0 and abs(state["cmd"].angular.z) <= 0.8
            state["wall"] = True
        time.sleep(0.5)
        wait_for("near obstacle stops the full body", zero, 5)
        with lock:
            state["wall"] = False
        wait_for("removed obstacle clears and motion resumes", moving, 15)
        with lock:
            state["cloud"] = False
        time.sleep(0.6)
        wait_for("LiDAR loss forces zero despite fresh IMU/odom", zero, 3)
        with lock:
            assert state["guard"] == "stale_cloud", state["guard"]
            state["cloud"] = True
        wait_for("fresh LiDAR restores navigation", moving, 15)
        pubs["estop"].publish(Bool(data=True))
        time.sleep(0.15)
        wait_for("emergency stop", zero, 2)
        pubs["estop"].publish(Bool(data=False))
        wait_for("emergency stop release", moving, 8)
        enabled = rospy.ServiceProxy("/command_guard_3d/set_enabled", SetBool)
        assert enabled(False).success
        time.sleep(0.15)
        wait_for("output disable", zero, 2)
        assert enabled(True).success
        wait_for("output enable", moving, 8)
        client.cancel_all_goals()
        time.sleep(0.5)
        wait_for("action cancellation stops", zero, 3)

        # Exercise the real scenario controller, child sender, UTM conversion,
        # GNSS arrival and sequential 3-waypoint route, using only /tmp data.
        time.sleep(1)
        with lock:
            state["integrate"] = True
            state["finish"] = False
        send = Joy(axes=[0.0]*8, buttons=[0]*8)
        send.buttons[5] = 1
        pubs["joy"].publish(neutral)
        time.sleep(0.1)
        pubs["joy"].publish(send)
        time.sleep(0.2)
        pubs["joy"].publish(neutral)
        try:
            wait_for("three GPS waypoints through scenario/controller/sender", lambda: state["finish"], 45)
        except AssertionError:
            with lock:
                print("Route failure state:", state, flush=True)
            raise
        with lock:
            assert state["reached"] >= 3, state["reached"]
            arrival_bound = 3.15 if options.normal_gps else 0.6
            assert abs(state["x"]-route_x[-1]) < arrival_bound, state["x"]
            if options.normal_gps:
                assert state["x"] > 5.0, state["x"]  # Radius never skips the whole route.
        time.sleep(3)
        home = Joy(axes=[0.0]*8, buttons=[0]*8)
        home.buttons[0] = 1
        pubs["joy"].publish(home)
        time.sleep(0.2)
        pubs["joy"].publish(neutral)
        try:
            wait_for("HOME returns through the route to WP1", lambda: state["home_finish"], 45)
        except AssertionError:
            with lock:
                print("HOME failure state:", state, flush=True)
            raise
        with lock:
            assert math.hypot(state["x"], state["y"]) < arrival_bound, state
        print("ALL INTEGRATION CHECKS PASSED; logs:", directory, flush=True)
        timer.shutdown()
        rospy.signal_shutdown("integration test complete")
    finally:
        for process, _handle in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
        for process, handle in reversed(processes):
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=2)
            handle.close()
        print("Integration logs:", directory, flush=True)


if __name__ == "__main__":
    main()
