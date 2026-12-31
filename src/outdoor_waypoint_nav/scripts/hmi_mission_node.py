#!/usr/bin/env python3
"""Nhận waypoint từ vali, robot tự tìm đường và tự chạy.

Node này chạy TRÊN ROBOT. Vali chỉ gửi toạ độ các điểm qua /hmi/mission_command. Node gọi /mission/plan_route rồi
/mission/command ngay trên robot, đúng thứ tự panel "Waypoint Mission" trong RViz vẫn làm, nên đường đi không phải
truyền qua mạng. Node không gửi vận tốc, không mở khóa chuyển động và không sửa launch nào.

    python3 hmi_mission_node.py install   thêm node vào launch_manager.py (có sao lưu)
    python3 hmi_mission_node.py check     kiểm tra môi trường, không gửi lệnh nào
    python3 hmi_mission_node.py run       chạy node (launch_manager tự gọi)
    python3 hmi_mission_node.py rviz      in true nếu máy này có màn hình để mở RViz
"""
import argparse
import ast
import collections
import json
import math
import os
import random
import re
import shutil
import subprocess
import sys
import threading
import time

COMMAND_TOPIC = "/hmi/mission_command"
STATE_TOPIC = "/hmi/mission_state"

START, PAUSE, RESUME, CANCEL = 1, 2, 3, 4
ACTIONS = {"start": START, "pause": PAUSE, "resume": RESUME, "cancel": CANCEL}
STATE_PAUSED = 3
ACTIVE_STATES = (1, 2, 3, 4)  # READY, RUNNING, PAUSED, STOPPING

MAX_COMMAND_AGE = 5.0  # lệnh kẹt lại vì mạng rồi mới tới thì không được làm xe chạy
STATUS_TIMEOUT = 1.5
SERVICE_WAIT = 2.0
MAX_WAYPOINTS = 100

# Node dùng các trường theo thứ tự, nên chỉ chạy với đúng định nghĩa đã đối chiếu.
MD5 = {
    "MissionStatus": "cbd483dc14adf125b0b9cbc43fcceb78",
    "MissionCommand": "8e237d0e25c0361a799acf3e8a0d1488",
    "PlanRoute": "c8ea2fc950a9ee6fc4f417e4d87a8aaa",
}


def load_types():
    from waypoint_mission.msg import MissionStatus
    from waypoint_mission.srv import MissionCommand, PlanRoute

    for kind in (MissionStatus, MissionCommand, PlanRoute):
        if kind._md5sum != MD5[kind.__name__]:
            raise RuntimeError("Định nghĩa waypoint_mission/{} trên robot đã đổi, phải cập nhật node này.".format(
                kind.__name__))
    return MissionStatus, MissionCommand, PlanRoute


def field_values(message):
    return [getattr(message, name) for name in message.__slots__]


def parse_waypoints(raw):
    if not isinstance(raw, list) or not 1 <= len(raw) <= MAX_WAYPOINTS:
        raise ValueError("Cần từ 1 đến {} waypoint.".format(MAX_WAYPOINTS))
    points = []
    for item in raw:
        try:
            point = tuple(float(item[axis]) for axis in ("x", "y", "z"))
        except (KeyError, TypeError, ValueError):
            raise ValueError("Waypoint phải có x, y, z là số.")
        if not all(math.isfinite(value) for value in point):
            raise ValueError("Waypoint có toạ độ không hợp lệ.")
        points.append(point)
    return points


class MissionNode:
    def __init__(self):
        import rospy
        from geometry_msgs.msg import Point
        from std_msgs.msg import Header, String

        self.rospy, self.Point, self.Header, self.String = rospy, Point, Header, String
        MissionStatus, MissionCommand, PlanRoute = load_types()
        self.lock = threading.RLock()
        self.status = None
        self.status_at = 0.0
        self.requests = collections.OrderedDict()  # kết quả các lệnh gần nhất, gửi kèm mọi bản tin trạng thái
        self.planning = None  # request_id của START đang tìm đường
        self.started = None  # nhiệm vụ vừa gửi, /mission/status chưa kịp báo
        self.started_at = 0.0
        self.stopped_at = 0.0  # giờ vali gửi lệnh dừng/hủy mới nhất

        self.plan_route = rospy.ServiceProxy("/mission/plan_route", PlanRoute)
        self.mission_command = rospy.ServiceProxy("/mission/command", MissionCommand)
        self.state_pub = rospy.Publisher(STATE_TOPIC, String, queue_size=5, latch=True)
        rospy.Subscriber("/mission/status", MissionStatus, self.handle_status, queue_size=1)
        rospy.Subscriber(COMMAND_TOPIC, String, self.handle_command, queue_size=20)

    # --- trạng thái gửi về vali ---

    def handle_status(self, status):
        with self.lock:
            changed = self.status is None or (status.state, status.current_waypoint, status.message) != (
                self.status.state, self.status.current_waypoint, self.status.message)
            self.status, self.status_at = status, time.monotonic()
            if status.mission_id == self.started or time.monotonic() - self.started_at > 3.0:
                self.started = None
        if changed:
            self.publish_state()

    def online(self):
        return self.status is not None and time.monotonic() - self.status_at < STATUS_TIMEOUT

    def publish_state(self):
        with self.lock:
            state = {"timestamp": time.time(), "manager_online": self.online(),
                     "requests": list(self.requests.values())}
            if self.status:
                status = self.status
                is_goal = [not via for via in status.via]
                distance = status.distance_to_waypoint
                state.update({
                    "state": status.state,
                    "state_name": status.state_name,
                    "message": status.message,
                    "mission_id": status.mission_id,
                    "motion_allowed": status.motion_allowed,
                    "goals_total": sum(is_goal),
                    "goals_done": sum(is_goal[:status.current_waypoint]),
                    "distance": round(distance, 2) if math.isfinite(distance) else -1,
                })
            self.state_pub.publish(self.String(data=json.dumps(state)))

    def report(self, request_id, action, result, message):
        with self.lock:
            self.requests[request_id] = {"request_id": request_id, "action": action, "result": result,
                                         "message": message}
            self.requests.move_to_end(request_id)
            while len(self.requests) > 10:
                self.requests.popitem(last=False)
        self.rospy.loginfo("%s %s: %s %s", action, request_id, result, message)
        self.publish_state()

    # --- lệnh từ vali ---

    def handle_command(self, message):
        try:
            payload = json.loads(message.data)
            request_id, action = str(payload["request_id"]), str(payload["action"])
            sent_at = float(payload["timestamp"]) / 1000.0
        except (ValueError, KeyError, TypeError):
            self.rospy.logwarn("Lệnh nhiệm vụ không hợp lệ: %s", message.data[:200])
            return

        with self.lock:
            known = self.requests.get(request_id)
            if known and known["result"] != "stale":
                self.publish_state()  # vali gửi lại vì chưa thấy trả lời
                return
            age = time.time() - sent_at
            if not abs(age) <= MAX_COMMAND_AGE:
                self.report(request_id, action, "stale", "Lệnh lệch {:.0f} giây so với đồng hồ robot.".format(age))
                return
            try:
                if action not in ACTIONS:
                    raise ValueError("Không có lệnh {}.".format(action))
                if action == "start":
                    # Hai đường mạng có thể đảo thứ tự: START gửi trước lệnh hủy thì không được chạy nữa.
                    if sent_at <= self.stopped_at:
                        raise ValueError("Lệnh chạy này đã bị hủy.")
                    self.begin_start(request_id, payload)
                else:
                    if action != "resume":
                        self.stopped_at = max(self.stopped_at, sent_at)
                    self.report(request_id, action, "accepted", self.control(ACTIONS[action]))
            except (ValueError, self.rospy.ROSException, self.rospy.ServiceException) as problem:
                self.report(request_id, action, "rejected", str(problem))

    def require_idle(self):
        if not self.online():
            raise ValueError("Bộ quản lý nhiệm vụ trên robot không hoạt động.")
        if self.started or self.status.state in ACTIVE_STATES:
            raise ValueError("Robot đang có nhiệm vụ ({}). Hủy nhiệm vụ đó trước.".format(self.status.state_name))
        if not self.status.robot_position_valid:
            raise ValueError("Robot chưa biết vị trí của mình trên bản đồ.")

    def begin_start(self, request_id, payload):
        points = parse_waypoints(payload.get("waypoints"))
        if self.planning:
            raise ValueError("Robot đang tìm đường cho lệnh trước.")
        self.require_idle()
        if payload.get("frame_id") != self.status.header.frame_id:
            raise ValueError("Waypoint phải ở hệ toạ độ {}.".format(self.status.header.frame_id))
        self.planning = request_id
        self.report(request_id, "start", "planning", "Robot đang tìm đường.")
        threading.Thread(target=self.plan_and_start, args=(request_id, points), daemon=True).start()

    def plan_and_start(self, request_id, points):
        try:
            with self.lock:
                origin, frame_id = self.status.robot_position, self.status.header.frame_id
            self.plan_route.wait_for_service(SERVICE_WAIT)
            found, reason, _failed, route, via = field_values(self.plan_route(
                self.header(frame_id), origin, [self.Point(*point) for point in points]))
            if not found or not route:
                raise ValueError("Không tìm được đường: {}".format(reason or "bộ tìm đường không nêu lý do"))

            with self.lock:  # PAUSE/CANCEL phải chờ tới khi biết START có được nhận hay không
                if self.planning != request_id:
                    return  # đã bị rút lại khi đang tìm đường
                self.require_idle()
                mission_id = "{}-{:04x}".format(time.strftime("vali-%Y%m%d-%H%M%S"), random.getrandbits(16))
                self.send(START, mission_id, 1, list(route), list(via))
                self.started, self.started_at = mission_id, time.monotonic()
                self.report(request_id, "start", "accepted", reason or "Robot đã nhận nhiệm vụ.")
        except (ValueError, self.rospy.ROSException, self.rospy.ServiceException) as problem:
            with self.lock:
                if self.planning == request_id:
                    self.report(request_id, "start", "rejected", str(problem))
        finally:
            with self.lock:
                if self.planning == request_id:
                    self.planning = None

    def control(self, command):
        withdrawn = self.planning
        if withdrawn and command != RESUME:
            self.planning = None
            self.report(withdrawn, "start", "rejected", "Đã rút lại trước khi xe chạy.")
            return "Đã rút lại lệnh chạy."
        if self.started:
            mission_id, sequence = self.started, 2
        else:
            if not self.online():
                raise ValueError("Bộ quản lý nhiệm vụ trên robot không hoạt động.")
            if self.status.state not in ACTIVE_STATES:
                raise ValueError("Robot không có nhiệm vụ nào.")
            if command == RESUME and self.status.state != STATE_PAUSED:
                raise ValueError("Nhiệm vụ không ở trạng thái tạm dừng.")
            mission_id, sequence = self.status.mission_id, self.status.last_sequence + 1
        return self.send(command, mission_id, sequence, [], [])

    def header(self, frame_id):
        return self.Header(stamp=self.rospy.Time.now(), frame_id=frame_id)

    def send(self, command, mission_id, sequence, waypoints, via):
        self.mission_command.wait_for_service(SERVICE_WAIT)
        accepted, message = field_values(self.mission_command(
            command, mission_id, sequence, self.header(self.status.header.frame_id), self.status.map_id,
            waypoints, via))
        if not accepted:
            raise ValueError("Robot từ chối: {}".format(message))
        return message


def run(with_parent):
    import rospy

    rospy.init_node("hmi_mission_node")
    node = MissionNode()
    rospy.loginfo("Sẵn sàng nhận waypoint từ vali: %s", COMMAND_TOPIC)
    parent = os.getppid()
    while not rospy.is_shutdown():
        if with_parent and os.getppid() != parent:
            rospy.signal_shutdown("launch dẫn đường đã tắt")
            break
        node.publish_state()
        time.sleep(0.5)


def has_display():
    """RViz tắt ngay nếu không có màn hình, có thể kéo theo cả launch."""
    import ctypes

    try:
        x11 = ctypes.CDLL("libX11.so.6")
    except OSError:
        return False
    x11.XOpenDisplay.restype = ctypes.c_void_p
    x11.XCloseDisplay.argtypes = [ctypes.c_void_p]
    display = x11.XOpenDisplay(None)
    if display:
        x11.XCloseDisplay(display)
    return bool(display)


# --- cài vào launch_manager.py ---

LAUNCH_MANAGER = "~/warthog/src/outdoor_waypoint_nav/scripts/launch_manager.py"
# launch_manager mở qua SSH thì không có DISPLAY: lấy phiên màn hình mở sau cùng (X0 thường là màn hình đăng nhập).
SCREEN = ("export DISPLAY=${DISPLAY:-$(ls /tmp/.X11-unix 2>/dev/null | tail -1 | tr X :)} "
          "XAUTHORITY=${XAUTHORITY:-/run/user/$(id -u)/gdm/Xauthority}")
MAPPING = re.compile(r"&& roslaunch (?:helios_slam_mapping helios_slam_mapping|helios_slam mapping)\.launch rviz:=\w+")
NAVIGATION = re.compile(r"&& roslaunch map_localization map_localization_observe\.launch run_rviz:=\w+")


def patch_launch_manager(source, node_path):
    """Trả về nội dung mới và các dòng môi trường (phần trước roslaunch) của hai launch."""
    rviz = "$(python3 {} rviz)".format(node_path)
    replacements = (
        (MAPPING, "&& {screen} && roslaunch helios_slam mapping.launch rviz:={rviz}"),
        (NAVIGATION, "&& {screen} && {{ python3 {node} run --with-parent & "
                     "exec roslaunch map_localization map_localization_observe.launch run_rviz:={rviz}; }}"),
    )
    setups = []
    for pattern, replacement in replacements:
        texts = [item.value for item in ast.walk(ast.parse(source))
                 if isinstance(item, ast.Constant) and isinstance(item.value, str) and pattern.search(item.value)]
        if len(texts) != 1 or len(pattern.findall(source)) != 1:
            raise RuntimeError("Không thấy đúng một dòng khớp: {}".format(pattern.pattern))
        setups.append(texts[0][:pattern.search(texts[0]).start()].strip())
        new = replacement.format(screen=SCREEN, rviz=rviz, node=node_path)
        source = pattern.sub(lambda _match, text=new: text, source)
    ast.parse(source)
    return source, setups


def in_robot_env(setup, command):
    result = subprocess.run(["bash", "-lc", "{} && {}".format(setup, command)], universal_newlines=True,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=60)
    if result.returncode:
        raise RuntimeError("Lệnh này lỗi trên robot:\n  {}\n{}".format(command, result.stdout.strip()[-1500:]))
    return result.stdout.strip()


def install(path):
    path = os.path.abspath(os.path.expanduser(path))
    with open(path) as source_file:
        source = source_file.read()
    # Để cạnh launch_manager.py, không phụ thuộc file vừa chép vào thư mục home.
    node_path = os.path.join(os.path.dirname(path), os.path.basename(__file__))
    if os.path.abspath(__file__) != node_path:
        shutil.copy2(__file__, node_path)
    if node_path in source:
        print("Đã cập nhật {}. launch_manager.py có sẵn node này nên không sửa thêm.".format(node_path))
        return
    patched, (mapping_setup, navigation_setup) = patch_launch_manager(source, node_path)
    # Kiểm tra hết trước, đạt cả mới ghi file.
    in_robot_env(mapping_setup, "roslaunch --files helios_slam mapping.launch")
    in_robot_env(navigation_setup, "roslaunch --files map_localization map_localization_observe.launch")
    print(in_robot_env(navigation_setup, "python3 {} check".format(node_path)))
    screen = in_robot_env(navigation_setup, "{} && python3 {} rviz".format(SCREEN, node_path))
    print("RViz trên robot: {}".format("sẽ tự mở" if screen.endswith("true")
                                       else "KHÔNG mở vì chưa thấy màn hình; xe vẫn nhận waypoint bình thường"))
    backup = "{}.truoc_waypoint".format(path)
    shutil.copy2(path, backup)
    with open(path, "w") as target:
        target.write(patched)
    print("Đã sửa {}\nBản cũ: {}\nCho xe đứng yên rồi khởi động lại launch_manager.".format(path, backup))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("action", choices=("install", "check", "run", "rviz"))
    parser.add_argument("--with-parent", action="store_true", help="tự thoát khi launch gọi nó đã tắt")
    parser.add_argument("--launch-manager", default=LAUNCH_MANAGER)
    options = parser.parse_args()
    try:
        if options.action == "install":
            install(options.launch_manager)
        elif options.action == "check":
            load_types()
            print("Môi trường đủ để nhận waypoint.")
        elif options.action == "rviz":
            print("true" if has_display() else "false")
        else:
            run(options.with_parent)
    except (ImportError, OSError, RuntimeError, subprocess.TimeoutExpired) as problem:
        sys.exit("LỖI: {}".format(problem))


if __name__ == "__main__":
    main()
