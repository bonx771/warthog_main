#!/usr/bin/env python3
"""Finds the angle between the IMU heading and true east, so that GNSS fits IMU and wheels.

The heading of the robot comes from the IMU alone. Only the zero of the IMU is unknown:
it changes when the IMU is switched off, but navsat_transform turns GNSS into the map
with a constant (yaw_offset in navsat_params.yaml). After such a change the GNSS track
comes out turned against IMU and wheels: by 33 degrees on 2026-12-31. This node finds
the angle and gives navsat_transform a corrected IMU. Until then it publishes nothing,
so navsat_transform waits and no wrongly turned GNSS reaches the map EKF.

1. Remembered: while the computer stays on, the IMU stays on and keeps its zero. The
   angle of an earlier start, or of the gyrocompass (start_calib.launch), is used at
   once, with any GNSS or none.
2. Otherwise the robot is driven by hand: the track of the GNSS positions is laid on the
   track of IMU and wheels, as in cali_yaw_offset.py. The angle is then remembered.
While driving, the second one keeps checking the angle, and improves the remembered one.

The heading of the two GNSS antennas is not used. The EKFs use the IMU as it is: the
map keeps the direction of the IMU heading.
"""
import functools
import json
import math
import os
import threading
import time
from collections import deque

import rospkg
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from std_msgs.msg import Bool, Float64

EARTH_RADIUS = 6378137.0
PAIR_DISTANCE = 0.2          # m between two points of the tracks
TRACK_SIGMAS = 20.0          # every track is at least this many GNSS sigmas long
TRACK_LENGTH = 10.0          # m; the angle is then right within 4 degrees with RTK
FINE_LENGTH = 30.0           # m; within 1.2 degrees
# The check has to come early, a wrong angle sends the robot the wrong way. In four
# recorded drives 5 m of RTK were wrong by 7 degrees at most.
CHECK_LENGTH = 5.0
CHECK_LIMIT, CHECK_LIMIT_ORDINARY = math.radians(15.0), math.radians(25.0)
CHECK_FAILURES = 3           # in a row


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def turned(q, angle):
    """Quaternion q turned about the vertical axis of the world, in place."""
    s, c = math.sin(0.5 * angle), math.cos(0.5 * angle)
    q.x, q.y, q.z, q.w = c * q.x - s * q.y, c * q.y + s * q.x, c * q.z + s * q.w, c * q.w - s * q.z
    return q


def track_angle(pairs, length):
    """(angle that turns the odometry track onto the GNSS track, GNSS sigma), or None.

    pairs: (east, north, odometry x, y, GNSS sigma), the newest last. Uses the shortest
    piece of the track that ends now and reaches far enough for its GNSS sigma.
    """
    x, y = pairs[-1][2:4]
    sigma = 0.0
    for first in range(len(pairs) - 1, -1, -1):
        sigma = max(sigma, pairs[first][4])
        if math.hypot(pairs[first][2] - x, pairs[first][3] - y) >= max(length, TRACK_SIGMAS * sigma):
            break
    else:
        return None
    piece = pairs[first:]
    e, n, x, y = (sum(p[i] for p in piece) / len(piece) for i in range(4))
    piece = [(p[0] - e, p[1] - n, p[2] - x, p[3] - y) for p in piece]
    angle = math.atan2(sum(p[2] * p[1] - p[3] * p[0] for p in piece), sum(p[2] * p[0] + p[3] * p[1] for p in piece))
    c, s = math.cos(angle), math.sin(angle)
    error = sum((c * p[2] - s * p[3] - p[0]) ** 2 + (s * p[2] + c * p[3] - p[1]) ** 2 for p in piece)
    return (angle, sigma) if math.sqrt(error / len(piece)) <= max(0.3, sigma) else None


class Memory:
    """The angle in a file, valid until the computer restarts. start_calib.py writes it as well."""
    def __init__(self, path):
        self.path = path
        with open("/proc/sys/kernel/random/boot_id") as handle:
            self.boot = handle.read().strip()

    def load(self):
        """(angle, where it comes from) or None."""
        try:
            with open(self.path) as handle:
                data = json.load(handle)
            angle = math.radians(float(data["offset_deg"]))
            if data["boot_id"] == self.boot and math.isfinite(angle):
                return angle, "%s, %s" % (data["source"], data["time"])
        except FileNotFoundError:
            pass
        except (OSError, ValueError, KeyError, TypeError) as error:
            rospy.logwarn("[căn hướng] Không đọc được %s: %s", self.path, error)
        return None

    def save(self, angle, source):
        if not self.path:
            return
        data = dict(offset_deg=round(math.degrees(wrap(angle)), 2), source=source, time=time.strftime("%H:%M %d/%m/%Y"), boot_id=self.boot)
        try:
            with open(self.path + ".new", "w") as handle:
                json.dump(data, handle, ensure_ascii=False, indent=1)
            os.replace(self.path + ".new", self.path)
        except OSError as error:
            rospy.logwarn("[căn hướng] Không ghi được %s: %s", self.path, error)

    def forget(self):
        try:
            os.remove(self.path)
        except OSError:
            pass


def locked(method):
    """rospy calls every subscriber and timer in a thread of its own."""
    @functools.wraps(method)
    def call(self, *arguments):
        with self.lock:
            return method(self, *arguments)
    return call


class HeadingAlign:
    def __init__(self):
        self.lock = threading.RLock()
        # GNSS antenna against base_link (forward, left), estimated from the turns of four
        # recorded drives. It only makes this measurement better, the map does not use it.
        self.antenna = float(rospy.get_param("~antenna_x", 0.30)), float(rospy.get_param("~antenna_y", 0.32))
        self.precise_sigma = float(rospy.get_param("~precise_sigma_m", 0.20))
        self.max_sigma = float(rospy.get_param("~max_sigma_m", 5.0))
        # A simulation must neither use nor change the angle of the real IMU.
        self.memory = Memory(rospy.get_param("~memory_file", "" if rospy.get_param("/use_sim_time", False) else
                                             os.path.join(rospkg.get_ros_home(), "warthog_heading_offset.json")))
        navsat = rospy.get_param("~navsat_node", "navsat_transform")
        # navsat_transform adds these two itself.
        self.constant = (float(rospy.get_param(navsat + "/magnetic_declination_radians", 0.0)) +
                         float(rospy.get_param(navsat + "/yaw_offset", 0.0)))
        self.offset = None
        self.odometry = deque(maxlen=60)
        self.origin, self.pairs = None, deque(maxlen=1000)
        self.sigma, self.last_fix = None, None
        self.checked = self.fine = self.wrong = False
        self.failures = []
        self.imu_pub = rospy.Publisher("imu/navsat", Imu, queue_size=5)
        self.offset_pub = rospy.Publisher("heading_offset", Float64, queue_size=1, latch=True)
        self.wrong_pub = rospy.Publisher("heading_wrong", Bool, queue_size=1, latch=True)
        remembered = self.memory.load()
        if remembered is not None:
            self.use(remembered[0], "số đã nhớ: " + remembered[1])
        rospy.Subscriber("/imu/data_new", Imu, self.on_imu, queue_size=50, tcp_nodelay=True)
        rospy.Subscriber("/gps/fix", NavSatFix, self.on_fix, queue_size=10)
        rospy.Subscriber("odometry/filtered", Odometry, self.on_odometry, queue_size=50)
        rospy.Timer(rospy.Duration(10.0), self.report)

    @locked
    def on_imu(self, message):
        if self.offset is not None and self.imu_pub.get_num_connections():   # navsat_transform needs it only once
            turned(message.orientation, self.offset - self.constant)
            self.imu_pub.publish(message)

    @locked
    def on_odometry(self, message):
        """Position of the GNSS antenna by IMU and wheels."""
        p, yaw = message.pose.pose.position, yaw_of(message.pose.pose.orientation)
        c, s = math.cos(yaw), math.sin(yaw)
        x, y = self.antenna
        self.odometry.append((message.header.stamp.to_sec(), p.x + c * x - s * y, p.y + s * x + c * y))

    @locked
    def on_fix(self, fix):
        now = fix.header.stamp.to_sec()
        sigma = math.sqrt(max(0.0, fix.position_covariance[0], fix.position_covariance[4]))
        if fix.status.status < NavSatStatus.STATUS_FIX or not math.isfinite(fix.latitude + fix.longitude + sigma) \
                or fix.position_covariance_type == NavSatFix.COVARIANCE_TYPE_UNKNOWN:
            return
        self.sigma, self.last_fix = sigma, time.monotonic()
        if sigma > self.max_sigma or not self.odometry:
            return
        stamp, x, y = min(self.odometry, key=lambda item: abs(item[0] - now))
        if abs(stamp - now) > 0.2 or (self.pairs and math.hypot(x - self.pairs[-1][2], y - self.pairs[-1][3]) < PAIR_DISTANCE):
            return
        latitude, longitude = math.radians(fix.latitude), math.radians(fix.longitude)
        if self.origin is None:
            self.origin = latitude, longitude
        self.pairs.append((EARTH_RADIUS * math.cos(self.origin[0]) * wrap(longitude - self.origin[1]),
                           EARTH_RADIUS * (latitude - self.origin[0]), x, y, sigma))
        pairs = list(self.pairs)
        if self.offset is None:
            found = track_angle(pairs, TRACK_LENGTH)
            if found is not None:
                source = "vệt GPS khi xe chạy, sai số GPS %.2f m" % found[1]
                self.memory.save(found[0], source)
                self.use(found[0], source)
        elif not self.wrong:
            self.check(track_angle(pairs, CHECK_LENGTH))
            if not self.fine and not self.failures and sigma <= self.precise_sigma:
                self.improve(track_angle(pairs, FINE_LENGTH))

    def check(self, found):
        if found is None:
            return
        angle, sigma = found
        precise = sigma <= self.precise_sigma
        error = wrap(angle - self.offset)
        if abs(error) <= (CHECK_LIMIT if precise else CHECK_LIMIT_ORDINARY):
            self.failures = []
            if not self.checked:
                self.checked = True
                rospy.loginfo("[căn hướng] Kiểm tra khi chạy: GPS và IMU + bánh xe khớp nhau (lệch %.1f°).", math.degrees(error))
            return
        self.failures.append(error)
        if len(self.failures) < CHECK_FAILURES:
            return
        error = sum(self.failures) / len(self.failures)
        if precise:
            self.wrong = True
            self.memory.save(self.offset + error, "vệt GPS khi xe chạy, sai số GPS %.2f m" % sigma)
            self.wrong_pub.publish(Bool(True))
            rospy.logerr("[căn hướng] GPS lệch %.0f° so với IMU + bánh xe: gốc IMU đã đổi từ lần đo trước. Đã nhớ số mới (%+.1f°), "
                         "hãy tắt launch và chạy lại.", math.degrees(error), math.degrees(wrap(self.offset + error)))
        else:
            self.memory.forget()   # the next start measures again
            rospy.logerr_throttle(5.0, "[căn hướng] GPS thường lệch %.0f° so với IMU + bánh xe: gốc IMU có thể đã đổi. "
                                  "Nên dừng xe, tắt launch, chạy lại và lái tay để đo lại." % math.degrees(error))

    def improve(self, found):
        """The map of this run stays as it is; the next start uses the better angle."""
        if found is None or found[1] > self.precise_sigma:
            return
        self.fine = True
        self.memory.save(found[0], "vệt RTK dài %.0f m" % FINE_LENGTH)
        rospy.loginfo("[căn hướng] Đã nhớ số chính xác hơn cho lần chạy sau: %+.1f° (đang dùng %+.1f°).",
                      math.degrees(wrap(found[0])), math.degrees(wrap(self.offset)))

    def use(self, offset, source):
        self.offset = offset
        self.offset_pub.publish(Float64(offset))
        rospy.loginfo("\033[1;32m[căn hướng] Xong (%s): hướng thật = IMU %+.1f°.\033[0m Số cố định trong navsat_params.yaml (%+.1f°, "
                      "lệch %.1f°) không dùng.", source, math.degrees(wrap(offset)), math.degrees(wrap(self.constant)),
                      abs(math.degrees(wrap(offset - self.constant))))

    @locked
    def report(self, _event):
        if self.offset is not None:
            return
        if not self.odometry:
            state = "chưa có odometry của IMU + bánh xe"
        elif self.last_fix is None or time.monotonic() - self.last_fix > 3.0:
            state = "chưa nhận được GPS"
        elif self.sigma > self.max_sigma:
            state = "GPS quá kém (sai số %.1f m)" % self.sigma
        else:
            x, y = self.odometry[-1][1:]
            state = "đã đi được %.0f m, cần khoảng %.0f m (sai số GPS %.2f m)" % (
                max([math.hypot(p[2] - x, p[3] - y) for p in self.pairs] or [0.0]), max(TRACK_LENGTH, TRACK_SIGMAS * self.sigma), self.sigma)
        rospy.logwarn("[căn hướng] Chưa biết gốc IMU của lần bật máy này nên chưa dùng GPS. Hãy LÁI TAY xe đi thẳng một đoạn: %s. "
                      "Chỉ cần làm một lần sau mỗi lần bật máy.", state)


if __name__ == "__main__":
    rospy.init_node("heading_align")
    HeadingAlign()
    rospy.spin()
