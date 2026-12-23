#!/usr/bin/env python3
"""Single stdin owner for waypoint keys and final GNSS miss/fix commands."""

import os
import sys

SCRIPT_DIRECTORY = os.path.dirname(os.path.realpath(__file__))
if SCRIPT_DIRECTORY not in sys.path:
    sys.path.insert(0, SCRIPT_DIRECTORY)

import rospy
from std_msgs.msg import Bool

from keyboard_to_joy import KeyboardToJoy


class KeyboardFinalControl(KeyboardToJoy):
    def __init__(self):
        super().__init__()
        self.manual_outage_topic = rospy.get_param(
            "~manual_outage_topic",
            "/outdoor_waypoint_nav/final/manual_gnss_outage",
        )
        self.manual_outage_publisher = rospy.Publisher(
            self.manual_outage_topic, Bool, queue_size=1, latch=True
        )

    def _read_word(self, first_character, expected):
        characters = [first_character]
        sys.stdout.write(first_character)
        sys.stdout.flush()
        while len(characters) < len(expected) and self._running and not rospy.is_shutdown():
            character = self._getch()
            if character is None:
                continue
            character = character.lower()
            characters.append(character)
            sys.stdout.write(character)
            sys.stdout.flush()
        sys.stdout.write("\n")
        sys.stdout.flush()
        return "".join(characters)

    def _publish_outage_command(self, active):
        self.manual_outage_publisher.publish(Bool(data=active))
        if active:
            rospy.logerr(
                "Keyboard command MISS sent: localization GNSS will be suppressed."
            )
        else:
            rospy.logwarn(
                "Keyboard command FIX sent: waiting for stable RTK before reconnection."
            )

    def run(self):
        banner = "\n".join(
            [
                "============= Final Keyboard Control =============",
                "l     -> start waypoint collection",
                "y     -> collect waypoint / continue",
                "k     -> end waypoint collection",
                "r     -> start waypoint following",
                "h     -> immediate stop and return to WP1 (no Enter)",
                "b     -> reverse only after the forward route completes",
                "s     -> heading calibration",
                "miss  -> simulate real GNSS loss (no Enter)",
                "fix   -> request stable RTK reconnection (no Enter)",
                "q     -> quit keyboard control",
                "==================================================",
            ]
        )
        sys.stdout.write("\n" + banner + "\n\n")
        sys.stdout.flush()

        while not rospy.is_shutdown() and self._running:
            key = self._getch()
            if key is None:
                continue
            key = key.lower()

            if key == "q":
                break
            if key == "m":
                command = self._read_word(key, "miss")
                if command == "miss":
                    self._publish_outage_command(True)
                else:
                    rospy.logwarn("Unknown final command: %s", command)
                continue
            if key == "f":
                command = self._read_word(key, "fix")
                if command == "fix":
                    self._publish_outage_command(False)
                else:
                    rospy.logwarn("Unknown final command: %s", command)
                continue
            if key in self.key_to_button:
                if key == "b":
                    self._stop_motion(hold_zero=True)
                else:
                    self._release_stop_hold()
                rospy.loginfo("Sent Joy button for key: %s", key)
                self._publish_button(self.key_to_button[key])

        self._stop_motion()


if __name__ == "__main__":
    rospy.init_node("keyboard_final_control")
    KeyboardFinalControl().run()
