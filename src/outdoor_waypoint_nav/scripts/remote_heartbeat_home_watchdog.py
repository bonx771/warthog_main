#!/usr/bin/env python3
"""Request HOME when the remote HMI heartbeat is absent for too long."""

import threading
import time

import rospy
from sensor_msgs.msg import Joy


class RemoteHeartbeatHomeWatchdog:
    """Convert an end-to-end heartbeat timeout into the existing keyboard H event."""

    def __init__(self):
        self.heartbeat_topic = str(
            rospy.get_param("~heartbeat_topic", "/hmi/remote_heartbeat")
        ).strip()
        self.joy_topic = str(
            rospy.get_param(
                "~joy_topic", "/outdoor_waypoint_nav/keyboard_joy"
            )
        ).strip()
        self.timeout_sec = float(rospy.get_param("~timeout_sec", 3.0))
        self.check_rate_hz = float(rospy.get_param("~check_rate_hz", 20.0))
        self.home_button_index = int(rospy.get_param("~home_button_index", 0))
        self.button_count = int(rospy.get_param("~button_count", 8))
        self.press_repeats = int(rospy.get_param("~press_repeats", 5))
        self.release_repeats = int(rospy.get_param("~release_repeats", 2))
        self.repeat_delay_sec = float(
            rospy.get_param("~repeat_delay_sec", 0.03)
        )

        if not self.heartbeat_topic:
            raise ValueError("~heartbeat_topic must not be empty")
        if not self.joy_topic:
            raise ValueError("~joy_topic must not be empty")
        if self.timeout_sec <= 0.0:
            raise ValueError("~timeout_sec must be greater than zero")
        if self.check_rate_hz <= 0.0:
            raise ValueError("~check_rate_hz must be greater than zero")
        if self.home_button_index < 0:
            raise ValueError("~home_button_index must not be negative")
        if self.button_count <= self.home_button_index:
            raise ValueError(
                "~button_count must include ~home_button_index"
            )
        if self.press_repeats <= 0 or self.release_repeats <= 0:
            raise ValueError("Joy press/release repeat counts must be positive")
        if self.repeat_delay_sec < 0.0:
            raise ValueError("~repeat_delay_sec must not be negative")

        self._lock = threading.Lock()
        self._last_heartbeat_monotonic = None
        self._heartbeat_count = 0
        self._outage_triggered = False
        self._shutdown_event = threading.Event()

        self._joy_publisher = rospy.Publisher(
            self.joy_topic, Joy, queue_size=10
        )
        # AnyMsg keeps the watchdog independent of the heartbeat payload type.
        self._heartbeat_subscriber = rospy.Subscriber(
            self.heartbeat_topic,
            rospy.AnyMsg,
            self._heartbeat_callback,
            queue_size=1,
        )

        rospy.on_shutdown(self._shutdown_event.set)
        self._watchdog_thread = threading.Thread(
            target=self._watchdog_loop,
            name="remote-heartbeat-home-watchdog",
            daemon=True,
        )
        self._watchdog_thread.start()

        rospy.loginfo(
            "Remote heartbeat HOME watchdog: heartbeat=%s timeout=%.2fs "
            "home_joy=%s button=%d. Waiting for the first heartbeat before "
            "arming.",
            self.heartbeat_topic,
            self.timeout_sec,
            self.joy_topic,
            self.home_button_index,
        )

    def _heartbeat_callback(self, _message):
        now = time.monotonic()
        with self._lock:
            first_heartbeat = self._last_heartbeat_monotonic is None
            previous_age = (
                None
                if first_heartbeat
                else now - self._last_heartbeat_monotonic
            )
            recovered_after_home = self._outage_triggered
            self._last_heartbeat_monotonic = now
            self._heartbeat_count += 1
            # A recovered heartbeat starts a fresh three-second timeout window.
            self._outage_triggered = False

        if first_heartbeat:
            rospy.loginfo(
                "Remote heartbeat received; %.2fs HOME watchdog armed.",
                self.timeout_sec,
            )
        elif recovered_after_home:
            rospy.logwarn(
                "Remote heartbeat restored after HOME failsafe; watchdog "
                "re-armed with a fresh %.2fs timeout window.",
                self.timeout_sec,
            )
        elif previous_age is not None and previous_age >= self.timeout_sec:
            # This is only possible when recovery races the timeout worker.
            rospy.logwarn(
                "Remote heartbeat restored after a %.2fs gap; timeout counter "
                "reset.",
                previous_age,
            )

    @staticmethod
    def _joy_message(button_count, pressed_button=None):
        message = Joy()
        message.axes = []
        message.buttons = [0] * button_count
        if pressed_button is not None:
            message.buttons[pressed_button] = 1
        return message

    def _publish_home_key(self):
        released_message = self._joy_message(self.button_count)
        pressed_message = self._joy_message(
            self.button_count, self.home_button_index
        )

        # Establish a known released state before creating the rising edge used
        # by joy_launch_control. This also recovers from an interrupted keyboard
        # publisher whose last Joy message happened to contain a pressed button.
        released_message.header.stamp = rospy.Time.now()
        self._joy_publisher.publish(released_message)
        if self._shutdown_event.wait(self.repeat_delay_sec):
            return

        for _ in range(self.press_repeats):
            if rospy.is_shutdown() or self._shutdown_event.is_set():
                return
            pressed_message.header.stamp = rospy.Time.now()
            self._joy_publisher.publish(pressed_message)
            if self._shutdown_event.wait(self.repeat_delay_sec):
                return

        for _ in range(self.release_repeats):
            if rospy.is_shutdown() or self._shutdown_event.is_set():
                return
            released_message.header.stamp = rospy.Time.now()
            self._joy_publisher.publish(released_message)
            if self._shutdown_event.wait(self.repeat_delay_sec):
                return

        rospy.logerr(
            "Remote heartbeat timeout: sent keyboard H/HOME as Joy button %d.",
            self.home_button_index,
        )

    def _watchdog_loop(self):
        check_period_sec = 1.0 / self.check_rate_hz
        while not rospy.is_shutdown():
            if self._shutdown_event.wait(check_period_sec):
                return

            now = time.monotonic()
            with self._lock:
                # Do not command HOME merely because the scenario started before
                # the remote HMI. A first heartbeat proves that the remote link
                # existed and arms loss detection.
                if self._last_heartbeat_monotonic is None:
                    continue
                if self._outage_triggered:
                    continue

                heartbeat_age = now - self._last_heartbeat_monotonic
                if heartbeat_age < self.timeout_sec:
                    continue

                # Latch before publishing so only one H event is generated for
                # this outage. A future heartbeat clears the latch and timer.
                self._outage_triggered = True

            rospy.logerr(
                "No remote heartbeat on %s for %.2fs (limit %.2fs); "
                "requesting immediate HOME.",
                self.heartbeat_topic,
                heartbeat_age,
                self.timeout_sec,
            )
            self._publish_home_key()


if __name__ == "__main__":
    rospy.init_node("remote_heartbeat_home_watchdog")
    RemoteHeartbeatHomeWatchdog()
    rospy.spin()
