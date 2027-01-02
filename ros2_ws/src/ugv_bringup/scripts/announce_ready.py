#!/usr/bin/env python3
"""One-shot launch client for the rover's odometry and navigation cues."""

import argparse
from functools import partial
import math
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import Trigger


class OdometryReady:
    def __init__(self, node, topics):
        self.last_valid = dict.fromkeys(topics)
        for topic in self.last_valid:
            node.create_subscription(
                Odometry, topic, partial(self.observe, topic), qos_profile_sensor_data)

    def observe(self, topic, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        norm_sq = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
        valid = all(map(math.isfinite, values)) and abs(norm_sq - 1.0) < 0.01
        self.last_valid[topic] = time.monotonic() if valid else None

    def ready(self):
        # VINS first publishes in NON_LINEAR. Other streams must still be live.
        cutoff = time.monotonic() - 1.0
        return bool(self.last_valid) and all(
            t is not None and t >= cutoff for t in self.last_valid.values())


def trigger(node, client, timeout):
    future = client.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        future.cancel()
        return None
    return future.result()


def wait_navigation(node):
    managers = [node.create_client(Trigger, f'/lifecycle_manager_{role}/is_active')
                for role in ('localization', 'navigation')]
    while rclpy.ok():
        for manager in managers:
            if not manager.service_is_ready():
                break
            reply = trigger(node, manager, 1.0)
            if reply is None or not reply.success:
                break
        else:
            return
        time.sleep(0.5)


def announce(node, service, topics):
    speaker = node.create_client(Trigger, service)
    deadline = time.monotonic() + 12.0
    while rclpy.ok() and not speaker.service_is_ready():
        if time.monotonic() >= deadline:
            node.get_logger().warning(f'{service} unavailable, skipping announcement')
            return
        rclpy.spin_once(node, timeout_sec=0.2)
    if not rclpy.ok():
        return
    if topics:
        streams = OdometryReady(node, topics)
        while rclpy.ok() and not streams.ready():
            rclpy.spin_once(node, timeout_sec=0.2)
    else:
        wait_navigation(node)
    if rclpy.ok():
        reply = trigger(node, speaker, 20.0)
        if reply is None or not reply.success:
            node.get_logger().warning(reply.message if reply else f'{service} timed out')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('service', choices=['/speaker_node/odometry', '/speaker_node/navigation'])
    parser.add_argument('topics', nargs='*')
    args = parser.parse_args()
    if bool(args.topics) != (args.service == '/speaker_node/odometry'):
        parser.error('Only the odometry prompt requires one or more odometry topics')
    rclpy.init()
    node = Node('announce_' + args.service.split('/')[-1])
    try:
        announce(node, args.service, args.topics)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
