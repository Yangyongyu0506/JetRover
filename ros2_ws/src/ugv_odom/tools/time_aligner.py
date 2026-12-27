#!/usr/bin/env python3
"""Sample independent poses at the effective LD06 scan time, without extrapolation."""

from collections import deque
from copy import deepcopy
from functools import partial
import math

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


MS = 1_000_000
TOPICS = {'base': 'odom/raw', 'laser': 'odom/laser',
          'vins': 'vins/imu_propagate', 'optimized': 'vins/odometry'}


def stamp(msg):
    t = msg.header.stamp
    return t.sec * 10**9 + t.nanosec


def quaternion(q):
    return q.x, q.y, q.z, q.w


def valid(msg):
    p = msg.pose.pose
    return (all(math.isfinite(x) for x in (p.position.x, p.position.y, p.position.z))
            and abs(math.hypot(*quaternion(p.orientation)) - 1.) < .01)


def sample(history, t, max_gap):
    """Interpolate within a short bracket. Keep the nearer sample's covariance."""
    for i, (right, b) in enumerate(history):
        if right == t:
            return deepcopy(b)
        if right < t:
            continue
        if not i:
            return None
        left, a = history[i-1]
        if (right-left > max_gap or a.header.frame_id != b.header.frame_id
                or a.child_frame_id != b.child_frame_id):
            return None
        u = (t-left)/(right-left)
        result = deepcopy(a if u < .5 else b)
        for getter in (lambda m: m.pose.pose.position, lambda m: m.twist.twist.linear,
                       lambda m: m.twist.twist.angular):
            start, end, out = getter(a), getter(b), getter(result)
            for axis in 'xyz':
                setattr(out, axis, (1-u)*getattr(start, axis) + u*getattr(end, axis))
        # Shortest-arc normalized interpolation over a few milliseconds.
        q, r = [quaternion(m.pose.pose.orientation) for m in (a, b)]
        sign = -1 if sum(x*y for x, y in zip(q, r)) < 0 else 1
        blended = [(1-u)*x + u*sign*y for x, y in zip(q, r)]
        norm = math.hypot(*blended)
        for axis, x in zip('xyzw', blended):
            setattr(result.pose.pose.orientation, axis, x/norm)
        return result
    return None


class Alignment:
    def __init__(self, laser_ms=-75., prediction_ms=25., max_age_ms=250.):
        self.offset = {'base': 0, 'laser': round(laser_ms*MS),
                       'vins': round(prediction_ms*MS), 'optimized': 0}
        self.max_age = round(max_age_ms*MS)
        self.reset()

    def reset(self):
        self.history = {'base': deque(maxlen=32), 'vins': deque(maxlen=128)}
        self.last = {}
        self.pending = None
        self.now = 0

    def feed(self, key, msg, now):
        if now < self.now:
            self.reset()
        self.now = now
        raw = stamp(msg)
        t = raw + self.offset[key]
        if (raw <= 0 or not -50*MS <= now-raw <= self.max_age
                or t <= self.last.get(key, 0)):
            return None
        # Reject a diverged estimate even when delivery and quaternion are valid.
        # Use the same vehicle envelope as the offline fusion filter (m/s).
        v = msg.twist.twist.linear
        if not valid(msg) or (key in ('optimized', 'vins') and
                              not math.hypot(v.x, v.y, v.z) <= 2.0):
            if key in ('optimized', 'vins'):
                self.history['vins'].clear()
                self.last.pop('optimized', None)
                self.pending = None
            return None
        self.last[key] = t
        if key == 'laser':
            self.pending = (t, msg)
        elif key in self.history:
            self.history[key].append((t, msg))
        if self.pending is None:
            return None
        target, laser = self.pending
        if now-target > self.max_age:
            self.pending = None
            return None
        # A live IMU alone cannot certify that the visual optimizer is updating.
        if ('optimized' not in self.last or now-self.last['optimized'] > self.max_age
                or any(not h or h[-1][0] < target for h in self.history.values())):
            return None
        self.pending = None
        group = {'laser': deepcopy(laser)}
        for src, history in self.history.items():
            group[src] = sample(history, target, 60*MS if src == 'base' else 40*MS)
            if group[src] is None:
                return None
        for value in group.values():
            value.header.stamp.sec, value.header.stamp.nanosec = divmod(target, 10**9)
        return group


class TimeAligner(Node):
    def __init__(self):
        super().__init__('odom_time_aligner')
        self.align = Alignment(
            self.declare_parameter('laser_offset_ms', -75.).value,
            self.declare_parameter('prediction_offset_ms', 25.).value,
            self.declare_parameter('max_age_ms', 250.).value)
        self.outputs = {k: self.create_publisher(Odometry, 'odom/aligned/'+k, 2)
                        for k in ('base', 'laser', 'vins')}
        for key, topic in TOPICS.items():
            self.create_subscription(Odometry, topic, partial(self.receive, key),
                                     qos_profile_sensor_data)
        self.last_output = self.get_clock().now().nanoseconds
        self.create_timer(2., self.watch)

    def receive(self, key, msg):
        now = self.get_clock().now().nanoseconds
        group = self.align.feed(key, msg, now)
        if group:
            for src, value in group.items():
                self.outputs[src].publish(value)
            self.last_output = now

    def watch(self):
        now = self.get_clock().now().nanoseconds
        if now-self.last_output > 2*10**9:
            ages = ', '.join(f'{k}={(now-self.align.last[k])//MS} ms'
                             if k in self.align.last else f'{k}=missing' for k in TOPICS)
            self.get_logger().warning('No aligned odometry. Input ages ' + ages,
                                      throttle_duration_sec=10.)


def main():
    rclpy.init()
    node = TimeAligner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
