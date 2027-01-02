#!/usr/bin/env python3
"""Serialize the rover's local WAV prompts on one ALSA device."""

from functools import partial
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Trigger


class SpeakerNode(Node):
    def __init__(self):
        super().__init__('speaker_node')
        sounds = Path(get_package_share_directory('ugv_bringup')) / 'sounds'
        self.device = self.declare_parameter('device', 'plughw:CARD=Device,DEV=0').value
        self.auto = self.declare_parameter('auto_announce', True).value
        self.prompts = {name: str(sounds / f'{name}_initialization.wav')
                        for name in ('radio', 'odometry', 'navigation')}
        # Keep the existing manual playback service and its file override.
        self.prompts['play'] = self.declare_parameter(
            'wav_file', str(sounds / 'initialization.wav')).value
        self.create_service(Trigger, '~/radio', partial(self.play, self.prompts['radio']))

    def start(self):
        # Even if odometry is already live, finish the radio cue before
        # advertising the remaining services to launch clients.
        if self.auto:
            self.announce_startup()
        for name in ('odometry', 'navigation', 'play'):
            self.create_service(Trigger, f'~/{name}', partial(self.play, self.prompts[name]))

    def announce_startup(self):
        client = self.create_client(Trigger, '~/radio')
        try:
            if not client.wait_for_service(timeout_sec=3.0):
                self.get_logger().warning('Radio announcement service unavailable')
                return
            # Called before the main spin, never from a service callback.
            future = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
            if not future.done():
                self.get_logger().warning('Radio announcement timed out')
        finally:
            self.destroy_client(client)

    def play(self, path, request, response):
        # The default mutually exclusive callback group queues simultaneous requests.
        try:
            result = subprocess.run(
                ['aplay', '-q', '-D', self.device, '--', path],
                stderr=subprocess.PIPE, text=True, timeout=8)
            if result.returncode:
                raise RuntimeError(result.stderr.strip() or f'aplay exited {result.returncode}')
        except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
            response.success = False
            response.message = f'Speaker playback failed on {self.device}: {exc}'
            self.get_logger().error(response.message)
        else:
            response.success = True
            response.message = f'Played {path} on {self.device}'
            self.get_logger().info(response.message)
        return response


def main():
    rclpy.init()
    node = SpeakerNode()
    try:
        node.start()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
