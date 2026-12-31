#!/usr/bin/env python3
"""Keyboard control for the terminal in which final_3D.launch runs.

The keys are those of keyboard_final_control.py. That node switches the terminal
to raw mode, where Ctrl+C ends only the keyboard node. In the one terminal of
final_3D.launch the robot would then drive on, so here Ctrl+C goes to roslaunch
and stops everything.
"""
import os
import select
import sys
import termios

import rospkg
import rospy

sys.path.insert(0, os.path.join(rospkg.RosPack().get_path("outdoor_waypoint_nav"), "scripts"))
from keyboard_final_control import KeyboardFinalControl

STDIN = 0
MENU = """
r = chạy route        h = dừng ngay và về WP1      b = chạy ngược (sau khi xong route)
l = bắt đầu lấy WP    y = lấy WP / tiếp tục        k = kết thúc lấy WP
miss = giả lập mất GNSS    fix = nối lại GNSS      q = thoát bàn phím, xe vẫn chạy
? = xem lại các phím       Ctrl+C = dừng xe và tắt tất cả
"""


class KeyboardControl3D(KeyboardFinalControl):
    def _getch(self):
        if not select.select([STDIN], [], [], 0.2)[0]:
            return None
        try:
            data = os.read(STDIN, 1)
        except OSError:
            data = b""
        if not data:   # the terminal was closed
            self._running = False
            return None
        if data == b"\x1b":   # arrow keys, Home... end in letters that would count as b or h
            while select.select([STDIN], [], [], 0.02)[0] and os.read(STDIN, 16):
                pass
            return None
        if data == b"?":
            print(MENU, flush=True)
            return None
        return data.decode("utf-8", errors="ignore")

    def run(self):
        try:
            saved = termios.tcgetattr(STDIN)
        except termios.error:
            rospy.logwarn("Không có bàn phím (stdin không phải terminal). Điều khiển qua topic %s.", self.output_topic)
            return
        mode = termios.tcgetattr(STDIN)
        mode[0] &= ~termios.IXON   # Ctrl+S would freeze the output of all nodes
        mode[3] = (mode[3] | termios.ISIG) & ~(termios.ICANON | termios.ECHO)
        mode[6][termios.VMIN], mode[6][termios.VTIME] = 1, 0
        # Ctrl+Z and Ctrl+\ would stop roslaunch but not its nodes: the robot would drive on.
        mode[6][termios.VSUSP] = mode[6][termios.VQUIT] = b"\0"
        try:
            termios.tcsetattr(STDIN, termios.TCSANOW, mode)
            termios.tcflush(STDIN, termios.TCIFLUSH)   # keys typed while waiting must not start the robot
            super().run()
        finally:
            termios.tcsetattr(STDIN, termios.TCSANOW, saved)
        if not rospy.is_shutdown():
            rospy.logwarn("Đã thoát điều khiển bàn phím. Ctrl+C để dừng xe và tắt tất cả.")


if __name__ == "__main__":
    rospy.init_node("keyboard_control_3d")
    KeyboardControl3D().run()
