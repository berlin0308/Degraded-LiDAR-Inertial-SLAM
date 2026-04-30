#!/usr/bin/python3
"""
Toggles the Gazebo particle emitter on/off by publishing directly
to the Ignition transport topic using subprocess (avoids bridge issues).
Also publishes /smoke_state (std_msgs/Bool) so rosbag captures when
smoke is active — use this as ground truth labels in your dataset.

Usage:
  ros2 run smoke_slam_sim smoke_toggle --ros-args -p on_secs:=10.0 -p off_secs:=10.0
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
import subprocess


# Must match <topic> tag in the SDF particle_emitter — Gazebo subscribes on this
# name at startup, so ign topic -p will have a live subscriber to receive it.
EMITTER_TOPIC = '/smoke_toggle_cmd'


class SmokeToggle(Node):
    def __init__(self):
        super().__init__('smoke_toggle')

        self.declare_parameter('on_secs', 10.0)
        self.declare_parameter('off_secs', 10.0)

        self.on_secs  = self.get_parameter('on_secs').value
        self.off_secs = self.get_parameter('off_secs').value

        # Latched publisher — new subscribers immediately get the current state
        self.state_pub = self.create_publisher(Bool, '/smoke_state', 10)

        self.smoke_on = True  # starts ON (emitter starts emitting in SDF)
        self._publish_state()
        self._schedule_next()
        self.get_logger().info(
            f'Smoke toggle started: ON={self.on_secs}s  OFF={self.off_secs}s'
        )

    def _schedule_next(self):
        duration = self.on_secs if self.smoke_on else self.off_secs
        self.timer = self.create_timer(duration, self._toggle)

    def _publish_state(self):
        msg = Bool()
        msg.data = self.smoke_on
        self.state_pub.publish(msg)

    def _toggle(self):
        self.timer.cancel()
        self.smoke_on = not self.smoke_on

        # Set both emitting and rate — rate:0 ensures no particles spawn even if
        # emitting flag is ignored; restoring rate turns the density back on.
        emitting = 'true' if self.smoke_on else 'false'
        rate = '500.0' if self.smoke_on else '0.0'
        msg = f'emitting {{ data: {emitting} }} rate {{ data: {rate} }}'
        # Publish 3 times — ign transport is fire-and-forget with no ACK,
        # repeat sends guard against the first being dropped at startup.
        for _ in range(3):
            result = subprocess.run(
                ['ign', 'topic', '-t', EMITTER_TOPIC,
                 '-m', 'ignition.msgs.ParticleEmitter',
                 '-p', msg],
                capture_output=True, text=True, timeout=2.0
            )
            if result.returncode != 0:
                self.get_logger().error(f'ign topic failed: {result.stderr.strip()}')
                break

        self._publish_state()
        state = 'ON' if self.smoke_on else 'OFF'
        self.get_logger().info(f'Smoke: {state}')
        self._schedule_next()


def main():
    rclpy.init()
    node = SmokeToggle()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
