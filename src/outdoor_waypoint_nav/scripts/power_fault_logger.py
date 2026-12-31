#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Ghi nguồn điện, driver động cơ và lệnh chạy để tìm lý do xe bị ngắt điều khiển.

Chỉ đọc topic, không gửi lệnh nào cho xe. Dùng chung cho SLAM, waypoint, remote.

  Chạy cùng xe, Ctrl+C để dừng:  rosrun outdoor_waypoint_nav power_fault_logger.py
  Phân tích bag có sẵn:          power_fault_logger.py --bag a.bag [b.bag ...]

Mỗi lần chạy tạo results/power_log/run_.../ gồm:
  samples.csv  20 dòng/giây: lệnh, tốc độ thật, điện áp, dòng, trạng thái lỗi
  events.csv   lỗi Sevcon, mất heartbeat, nút dừng, mất dữ liệu từ xe
  summary.txt  từng lần bị ngắt và nguyên nhân
"""
import argparse
import csv
import datetime
import os
import re
import sys
import threading
import time

NAN = float('nan')
SIDES = ('left', 'right')
SAMPLE_PERIOD = 0.05
GAP_SECONDS = 1.0          # odom chạy 20 Hz; im lâu hơn mức này là mất dữ liệu từ xe
LOW_VOLTAGE_WARN = 41.0    # chỉ để cảnh báo trên màn hình
EMCY_RE = re.compile(r'Received error 0x([0-9a-fA-F]+) for node (\d+)\. Error register: 0x([0-9a-fA-F]+)')

FIELDS = ['cmd_v', 'cmd_w', 'odom_v', 'odom_w',
          'left_cmd', 'left_speed', 'right_cmd', 'right_speed',
          'mcu_volt', 'mcu_amp', 'left_volt', 'left_amp', 'right_volt', 'right_amp',
          'left_heatsink', 'right_heatsink',
          'left_fault', 'right_fault', 'stop_engaged', 'rc_age', 'cmd_vel_age']


def topic_types():
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import Twist, TwistStamped
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Log
    from std_msgs.msg import Bool, Float64, Int32
    from warthog_msgs.msg import Status
    types = {'/mcu/status': Status, '/diagnostics': DiagnosticArray, '/rosout': Log,
             '/warthog_velocity_controller/cmd_vel_out': TwistStamped,
             '/warthog_velocity_controller/odom': Odometry,
             '/rc_teleop/cmd_vel': Twist, '/cmd_vel': Twist}
    for side in SIDES:
        base = '/%s_drive/' % side
        types[base + 'velocity'] = Float64
        types[base + 'status/speed'] = Float64
        types[base + 'status/battery_voltage'] = Float64
        types[base + 'status/battery_current'] = Float64
        types[base + 'status/heatsink_temperature'] = Int32
        types[base + 'status/fault'] = Bool
    return types


class Recorder(object):
    """Nhận tin nhắn (trực tiếp hoặc từ bag), ghi CSV và giữ số liệu để tổng kết."""

    def __init__(self, out_dir, live):
        self.lock = threading.RLock()
        self.live = live
        self.out_dir = out_dir
        os.makedirs(out_dir)
        self.sample_file = open(os.path.join(out_dir, 'samples.csv'), 'w', newline='')
        self.event_file = open(os.path.join(out_dir, 'events.csv'), 'w', newline='')
        self.samples = csv.writer(self.sample_file)
        self.events = csv.writer(self.event_file)
        self.samples.writerow(['t', 'unix_time'] + FIELDS)
        self.events.writerow(['t', 'unix_time', 'kind', 'detail'])
        self.now = {k: NAN for k in FIELDS}
        self.start = None
        self.last_time = None
        self.next_sample = None
        self.last_sync = 0.0
        self.last_odom = None
        self.in_gap = False
        self.last_cmd = {}
        self.diag = {}
        self.volts = []        # (t, nguồn đo, V)
        self.amps = []         # (t, dòng tổng của xe)
        self.pairs = []        # (t, V, A) trong cùng một tin /mcu/status
        self.motion = []       # (t, lệnh v, lệnh w, v thật, w thật)
        self.trips = []
        self.open_trip = None
        self.gaps = []

    def event(self, t, kind, detail):
        self.events.writerow(['%.3f' % (t - self.start), '%.3f' % t, kind, detail])
        self.event_file.flush()

    def feed(self, topic, msg, t):
        with self.lock:
            if self.start is None:
                self.start = self.next_sample = t
            self.last_time = t
            self._handle(topic, msg, t)
            if not self.live:
                self.tick(t)

    def tick(self, t):
        with self.lock:
            if self.start is None:
                return
            if self.last_odom is not None and not self.in_gap and t - self.last_odom > GAP_SECONDS:
                self.in_gap = True
                self.gaps.append([self.last_odom, None])
                self.event(t, 'DATA_GAP', 'khong con du lieu odom tu xe')
                self.say('!!! MẤT DỮ LIỆU TỪ XE (mạng hoặc warthog_node)')
            if t < self.next_sample:
                return
            self.next_sample = max(self.next_sample + SAMPLE_PERIOD, t - SAMPLE_PERIOD)
            self.now['rc_age'] = t - self.last_cmd.get('/rc_teleop/cmd_vel', NAN)
            self.now['cmd_vel_age'] = t - self.last_cmd.get('/cmd_vel', NAN)
            row = ['' if v != v else '%.3f' % v for v in (self.now[k] for k in FIELDS)]
            self.samples.writerow(['%.3f' % (t - self.start), '%.3f' % t] + row)
            if self.live and t - self.last_sync > 1.0:
                # Ghi hẳn xuống đĩa mỗi giây: máy mất điện vẫn còn dữ liệu.
                self.last_sync = t
                for f in (self.sample_file, self.event_file):
                    f.flush()
                    os.fsync(f.fileno())

    def say(self, text):
        if self.live:
            print('[%s] %s' % (datetime.datetime.now().strftime('%H:%M:%S'), text), flush=True)

    def _handle(self, topic, msg, t):
        now = self.now
        if topic == '/mcu/status':
            now['mcu_volt'], now['mcu_amp'] = msg.measured_battery, msg.current_battery
            self.volts.append((t, 'mcu', msg.measured_battery))
            self.amps.append((t, msg.current_battery))
            self.pairs.append((t, msg.measured_battery, msg.current_battery))
            stop = float(msg.stop_engaged)
            if now['stop_engaged'] == now['stop_engaged'] and stop != now['stop_engaged']:
                self.event(t, 'STOP', 'nhan' if stop else 'nha')
                if stop and self.open_trip is None:
                    self.begin_trip(t)
            now['stop_engaged'] = stop
            if stop and self.open_trip is not None and t - self.open_trip['t'] < 0.5:
                self.open_trip['estop'] = True
            self.end_trip_if_clear(t)
            if msg.measured_battery < LOW_VOLTAGE_WARN:
                self.say('Áp thấp: %.1f V, %.0f A' % (msg.measured_battery, msg.current_battery))
        elif topic == '/warthog_velocity_controller/cmd_vel_out':
            now['cmd_v'], now['cmd_w'] = msg.twist.linear.x, msg.twist.angular.z
        elif topic == '/warthog_velocity_controller/odom':
            now['odom_v'], now['odom_w'] = msg.twist.twist.linear.x, msg.twist.twist.angular.z
            self.motion.append((t, now['cmd_v'], now['cmd_w'], now['odom_v'], now['odom_w']))
            if self.in_gap:
                self.in_gap = False
                self.gaps[-1][1] = t
                self.event(t, 'DATA_BACK', 'mat %.1f s' % (t - self.last_odom))
            self.last_odom = t
        elif topic in ('/rc_teleop/cmd_vel', '/cmd_vel'):
            self.last_cmd[topic] = t
        elif topic == '/rosout':
            if msg.name.endswith('sevcon_traction_node'):
                self._sevcon_log(msg.msg, t)
        elif topic == '/diagnostics':
            for status in msg.status:
                if not status.name.startswith(('sevcon', 'warthog_node: MCU', 'warthog_node: Batt',
                                               'warthog_node: Current')):
                    continue
                state = (status.level, status.message)
                if self.diag.get(status.name, state) != state:
                    values = '; '.join('%s=%s' % (v.key, v.value) for v in status.values)
                    self.event(t, 'DIAG', '%s: %s (%s)' % (status.name, status.message, values))
                self.diag[status.name] = state
        else:
            side = 'left' if topic.startswith('/left') else 'right'
            if topic.endswith('/fault'):
                fault = float(msg.data)
                if fault != now[side + '_fault']:
                    self.event(t, 'FAULT', '%s %s' % (side, bool(fault)))
                now[side + '_fault'] = fault
                if fault and self.open_trip is None:
                    self.begin_trip(t)
                self.end_trip_if_clear(t)
            elif topic.endswith('/battery_voltage'):
                now[side + '_volt'] = msg.data
                self.volts.append((t, side, msg.data))
            elif topic.endswith('/battery_current'):
                now[side + '_amp'] = msg.data
            elif topic.endswith('/heatsink_temperature'):
                now[side + '_heatsink'] = float(msg.data)
            elif topic.endswith('/speed'):
                now[side + '_speed'] = msg.data
            else:
                now[side + '_cmd'] = msg.data

    def _sevcon_log(self, text, t):
        found = EMCY_RE.search(text)
        if found:
            code, node, register = int(found.group(1), 16), int(found.group(2)), int(found.group(3), 16)
            if code:
                self.event(t, 'EMCY', 'node %d code 0x%04x register 0x%x' % (node, code, register))
                if self.open_trip is None:
                    self.begin_trip(t)
                self.open_trip['emcy'].append((node, code, register))
        elif text.startswith('Heartbeat stopped'):
            self.event(t, 'HEARTBEAT', text)
            if self.open_trip is None:
                self.begin_trip(t)
                self.open_trip['heartbeat'] = True

    def begin_trip(self, t):
        self.open_trip = {'t': t, 'end': None, 'emcy': [], 'heartbeat': False, 'fault_seen': False,
                          'estop': self.now['stop_engaged'] == 1.0}
        self.trips.append(self.open_trip)
        self.say('!!! XE BỊ NGẮT lần %d: %.1f V, %.0f A, lệnh v=%.2f w=%.2f' % (
            len(self.trips), self.now['mcu_volt'], self.now['mcu_amp'],
            self.now['cmd_v'], self.now['cmd_w']))

    def end_trip_if_clear(self, t):
        trip = self.open_trip
        if trip is None:
            return
        faulted = self.now['left_fault'] == 1.0 or self.now['right_fault'] == 1.0
        trip['fault_seen'] = trip['fault_seen'] or faulted
        # Cờ fault chỉ cập nhật 4 lần/giây nên lên trễ hơn mã lỗi; chờ nó một chút.
        if not faulted and self.now['stop_engaged'] != 1.0 and (trip['fault_seen'] or t - trip['t'] > 2.0):
            trip['end'] = t
            self.open_trip = None
            self.say('Xe chạy lại được sau %.1f s' % (t - trip['t']))

    def close(self):
        with self.lock:
            self.sample_file.close()
            self.event_file.close()
            text = self.summary()
            with open(os.path.join(self.out_dir, 'summary.txt'), 'w', encoding='utf-8') as f:
                f.write(text)
            return text

    # ---------------------------------------------------------------- tổng kết

    def cause(self, trip, low_volt, rest_volt):
        if trip['estop'] and not trip['emcy']:
            return 'NÚT DỪNG'
        codes = {code >> 12 for _, code, _ in trip['emcy']}
        bits = 0
        for _, _, register in trip['emcy']:
            bits |= register
        if 0x3 in codes or bits & 0x4:
            if low_volt == low_volt and rest_volt == rest_volt:
                return 'SỤT ÁP' if low_volt < rest_volt else 'QUÁ ÁP'
            return 'ĐIỆN ÁP'
        if 0x2 in codes or bits & 0x2:
            return 'QUÁ DÒNG'
        if 0x4 in codes or bits & 0x8:
            return 'QUÁ NHIỆT'
        if codes:
            return 'LỖI SEVCON KHÁC'
        return 'MẤT CAN/HEARTBEAT' if trip['heartbeat'] else 'KHÔNG RÕ'

    def summary(self):
        if self.start is None:
            return 'Không nhận được dữ liệu nào từ xe. Kiểm tra ROS_MASTER_URI và mạng.\n'
        out = ['Thời gian ghi: %.0f s, bắt đầu %s' % (
            self.last_time - self.start,
            datetime.datetime.fromtimestamp(self.start).strftime('%Y-%m-%d %H:%M:%S'))]
        idle = sorted(v for _, v, a in self.pairs if a < 8.0)
        rest = idle[len(idle) // 2] if idle else NAN
        if self.pairs:
            out.append('Áp lúc nghỉ (dưới 8 A): %.1f V.  Thấp nhất: %.1f V.  Dòng lớn nhất: %.0f A' % (
                rest, min(v for _, _, v in self.volts), max(a for _, a in self.amps)))
        slope = self.fit()
        if slope:
            v0, ohm = slope
            out.append('Điện trở nguồn (pin + dây): %.3f ohm, tức mỗi 10 A tụt %.1f V' % (ohm, 10 * ohm))
        out.append('Số lần bị ngắt: %d.  Số lần mất dữ liệu từ xe: %d' % (len(self.trips), len(self.gaps)))
        for a, b in self.gaps:
            out.append('  mất dữ liệu từ %.1f s, kéo dài %s' % (
                a - self.start, '%.1f s' % (b - a) if b else 'tới hết'))
        if self.trips:
            out += ['', '%3s %8s %-18s %-14s %7s %7s %7s %7s %7s %7s' % (
                'lần', 'giây', 'nguyên nhân', 'mã/register', 'V min', 'A max', 'lệnh v', 'lệnh w', 'v thật', 'w thật')]
        for i, trip in enumerate(self.trips, 1):
            t = trip['t']
            volts = [v for x, _, v in self.volts if t - 1.2 <= x <= t + 1.0]
            amps = [a for x, a in self.amps if t - 1.2 <= x <= t + 1.0]
            low = min(volts) if volts else NAN
            motion = [m for m in self.motion if t - 1.0 <= m[0] <= t]
            peak = [max((m[k] for m in motion), key=abs, default=NAN) for k in (1, 2, 3, 4)]
            codes = '/'.join(sorted({'0x%04x' % c for _, c, _ in trip['emcy']})) or '-'
            regs = '/'.join(sorted({'0x%x' % r for _, _, r in trip['emcy']})) or '-'
            out.append('%3d %8.1f %-18s %-14s %7.1f %7.0f %7.2f %7.2f %7.2f %7.2f' % (
                i, t - self.start, self.cause(trip, low, rest), codes + ' ' + regs, low,
                max(amps) if amps else NAN, *peak))
        return '\n'.join(out) + '\n'

    def fit(self):
        """Đường thẳng V = V0 - R*I qua các cặp đo trong cùng một tin nhắn."""
        n = len(self.pairs)
        if n < 10:
            return None
        ma = sum(a for _, _, a in self.pairs) / n
        mv = sum(v for _, v, _ in self.pairs) / n
        saa = sum((a - ma) ** 2 for _, _, a in self.pairs)
        if saa / n < 25.0:      # dòng gần như không đổi thì không suy ra được điện trở
            return None
        ohm = -sum((a - ma) * (v - mv) for _, v, a in self.pairs) / saa
        return mv + ohm * ma, ohm


def default_output():
    here = os.path.dirname(os.path.realpath(__file__))
    return os.path.join(os.path.dirname(here), 'results', 'power_log')


def new_dir(base, suffix=''):
    return os.path.join(base, 'run_' + datetime.datetime.now().strftime('%Y%m%d_%H%M%S') + suffix)


def run_bags(paths, base):
    import rosbag
    topics = list(topic_types())
    for i, path in enumerate(paths):
        recorder = Recorder(new_dir(base, '_bag%d' % i), live=False)
        with rosbag.Bag(path) as bag:
            for topic, msg, stamp in bag.read_messages(topics=topics):
                recorder.feed(topic, msg, stamp.to_sec())
        print('== %s\n%s-> %s\n' % (path, recorder.close(), recorder.out_dir))


def run_live(base):
    import rospy
    rospy.init_node('power_fault_logger', anonymous=True, disable_signals=True)
    recorder = Recorder(new_dir(base), live=True)
    print('Đang ghi vào %s\nCtrl+C để dừng.' % recorder.out_dir, flush=True)
    subscribers = [rospy.Subscriber(topic, kind, lambda m, name=topic: recorder.feed(name, m, time.time()),
                                    queue_size=200, tcp_nodelay=True)
                   for topic, kind in topic_types().items()]
    began, warned = time.time(), False
    try:
        while True:
            time.sleep(0.01)
            recorder.tick(time.time())
            if not warned and time.time() - began > 5.0:
                warned = True
                ok = recorder.last_odom is not None and recorder.pairs
                recorder.say('Đã nhận dữ liệu từ xe, chạy được rồi: %.1f V' % recorder.now['mcu_volt'] if ok
                             else 'CHƯA nhận đủ dữ liệu từ xe, đừng chạy vội. ROS_MASTER_URI=%s'
                             % os.environ.get('ROS_MASTER_URI'))
    except KeyboardInterrupt:
        pass
    for subscriber in subscribers:
        subscriber.unregister()
    print('\n' + recorder.close() + '\nĐã lưu: ' + recorder.out_dir, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--bag', nargs='+', help='phân tích bag có sẵn thay vì ghi trực tiếp')
    parser.add_argument('--output', default=default_output(), help='thư mục chứa các lần ghi')
    args = parser.parse_args([a for a in sys.argv[1:] if ':=' not in a])
    if args.bag:
        run_bags(args.bag, args.output)
    else:
        run_live(args.output)


if __name__ == '__main__':
    main()
