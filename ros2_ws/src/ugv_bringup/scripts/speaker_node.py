#!/usr/bin/env python3
"""Play the rover's local WAV prompt once when the requested odometry is live."""

from functools import partial
import math
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import Trigger


class SpeakerNode(Node):
    def __init__(self):
        super().__init__('speaker_node')
        sound = Path(get_package_share_directory('ugv_bringup')) / 'sounds' / 'initialization.wav'
        self.wav = self.declare_parameter('wav_file', str(sound)).value
        self.device = self.declare_parameter('device', 'plughw:CARD=Device,DEV=0').value
        self.create_service(Trigger, '~/play', self.replay)
        self.inputs = []
        self.last_valid = {}
        self.attempts = 0
        if self.declare_parameter('auto_announce', True).value:
            topics = self.declare_parameter(
                'odom_topics', ['odom/raw', 'odom/laser', 'vins/odometry']).value
            for topic in topics:
                sub = self.create_subscription(
                    Odometry, topic, partial(self.observe, topic), qos_profile_sensor_data)
                self.inputs.append(sub)
            self.timer = self.create_timer(0.1, self.check_ready)
            self.get_logger().info('Waiting for odometry on ' + ', '.join(topics))

    def observe(self, topic, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        norm_sq = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
        if all(map(math.isfinite, values)) and abs(norm_sq - 1.0) < 0.01:
            self.last_valid[topic] = time.monotonic()
        else:
            self.last_valid.pop(topic, None)

    def check_ready(self):
        # VINS publishes odometry only after entering NON_LINEAR. Require the
        # earlier streams to still be live at that point, regardless of order.
        if len(self.last_valid) != len(self.inputs) or not self.inputs:
            return
        if time.monotonic() - min(self.last_valid.values()) > 1.0:
            return
        self.attempts += 1
        ok, _ = self.play()
        if not ok and self.attempts < 3:
            self.timer.timer_period_ns = 1_000_000_000
            return
        self.timer.cancel()
        for sub in self.inputs:
            self.destroy_subscription(sub)
        self.inputs.clear()

    def play(self):
        # Only this dedicated node waits for aplay. Never invoke a shell.
        try:
            result = subprocess.run(
                ['aplay', '-q', '-D', self.device, '--', self.wav],
                stderr=subprocess.PIPE, text=True, timeout=8)
            if result.returncode:
                raise RuntimeError(result.stderr.strip() or f'aplay exited {result.returncode}')
        except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
            self.get_logger().error(f'Speaker playback failed on {self.device}: {exc}')
            return False, str(exc)
        message = f'Played {self.wav} on {self.device}'
        self.get_logger().info(message)
        return True, message

    def replay(self, request, response):
        response.success, response.message = self.play()
        return response


def main():
    rclpy.init()
    node = SpeakerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
