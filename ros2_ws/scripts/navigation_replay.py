"""Replay only recorded navigation inputs and compare TF to the frozen mapping trajectory."""

from collections import Counter
import math
from pathlib import Path
import time

from cartographer_ros_msgs.msg import TrajectoryStates
from cartographer_ros_msgs.srv import GetTrajectoryStates, TrajectoryQuery
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster
from ugv_nav.cartographer_initial_pose import planar
from ugv_slam.offline_map import messages, recorded_mounts


def localization_process(trial):
    """Select only this launch's localization executable, excluding the player."""
    try:
        import psutil
    except ImportError:
        trial.note('缺少 python3-psutil，跳过进程资源采样')
        return None
    target = 'cartographer_node' if trial.backend == 'cartographer' else 'amcl'
    launch = psutil.Process(trial.children[0].pid)
    matches = [p for p in launch.children(recursive=True) if Path(p.exe()).name == target]
    if len(matches) != 1:
        raise RuntimeError(f'Expected one {target} process under launch, found {len(matches)}')
    return matches[0]


def resource_sample(process):
    """Capture cumulative CPU time for all threads and resident memory."""
    cpu = process.cpu_times()
    return time.monotonic(), cpu.user + cpu.system, process.memory_info().rss / 2**20


def report_resources(trial, process, readings):
    """Use wall time and whole one-second windows for CPU load percentiles."""
    times, cpu, rss = np.asarray(readings).T
    average = 100 * (cpu[-1] - cpu[0]) / (times[-1] - times[0])
    dt = np.diff(times)
    windows = 100 * np.diff(cpu)[dt >= .9] / dt[dt >= .9]
    high = f' · 1 s 窗口 P95 {np.percentile(windows, 95):.1f}%' if len(windows) else ''
    trial.note(f'{Path(process.exe()).name} · 仅回放期间 · CPU 平均 {average:.1f}%{high}'
               '（100% 为一个核心）')
    trial.note(f'进程常驻内存 RSS · 中位 {np.median(rss):.1f} MiB · 采样峰值 {max(rss):.1f} MiB')


class Replay:
    """Use identical measurements and an identical map-frame start for both localizers."""

    def __init__(self, bag, seconds, rate):
        self.bag, self.seconds, self.rate = bag, seconds, rate
        self.reference = None
        self.start_pose = None

    def load_reference(self, trial):
        states = trial.call('/get_trajectory_states', GetTrajectoryStates).trajectory_states
        frozen = [i for i, s in zip(states.trajectory_id, states.trajectory_state)
                  if s == TrajectoryStates.FROZEN]
        if len(frozen) != 1:
            raise ValueError('Select a map containing one recorded trajectory')
        result = trial.call('/trajectory_query', TrajectoryQuery, trajectory_id=frozen[0])
        poses = result.trajectory
        self.start_pose = poses[0].pose
        self.reference = np.array([(Time.from_msg(p.header.stamp).nanoseconds * 1.e-9,
                                    *planar(p.pose)) for p in poses])
        self.reference[:, 3] = np.unwrap(self.reference[:, 3])

    def run(self, trial):
        node = trial.node
        # No recorded /cmd_vel, goal or global correction may enter this domain.
        kinds = {'/tf': TFMessage, '/odom': Odometry, '/scan': LaserScan}
        writers = {topic: node.create_publisher(kind, topic, 20) for topic, kind in kinds.items()}
        clock = node.create_publisher(Clock, '/clock', 10)
        mounts = StaticTransformBroadcaster(node)
        mounts.sendTransform(recorded_mounts(self.bag, False).transforms)
        trial.wait('map and /initialpose', lambda: trial.maps and
                   trial.initial.get_subscription_count(), 30)
        trial.wait('localization active', lambda: trial.call(
            '/lifecycle_manager_localization/is_active', Trigger).success)
        if trial.backend == 'cartographer':
            self.load_reference(trial)
        if self.reference is None:
            raise RuntimeError('Missing reference trajectory from Cartographer')
        start = next(messages(self.bag, kinds))[2]
        if abs(start * 1.e-9 - self.reference[0, 0]) > 3.:
            raise ValueError('Recording timestamps do not match the home pose graph')
        initial = PoseWithCovarianceStamped()
        # The initial pose adapter uses a simulated-time timer. Give it one
        # tick before the first sensor sample, even at accelerated rates.
        carto = trial.backend == 'cartographer'
        initial.header.stamp = Time(nanoseconds=start - (200_000_000 if carto else 0)).to_msg()
        initial.header.frame_id = 'map'
        initial.pose.pose = self.start_pose
        for i in (0, 7, 35):
            initial.pose.covariance[i] = .025**2
        clock.publish(Clock(clock=initial.header.stamp))
        trial.pump(.3)
        trial.initial.publish(initial)
        trial.pump(.3)
        if carto:
            clock.publish(Clock(clock=Time(nanoseconds=start).to_msg()))
            trial.wait('Cartographer scan and odometry subscriptions', lambda: all(
                writers[name].get_subscription_count() for name in ('/scan', '/odom')))
        else:
            trial.wait('AMCL scan subscription', writers['/scan'].get_subscription_count)
        stamps = []

        def record_corrections(msg):
            for tf in msg.transforms:
                if tf.header.frame_id == 'map' and tf.child_frame_id == 'odom':
                    stamps.append(Time.from_msg(tf.header.stamp).nanoseconds)

        node.create_subscription(TFMessage, '/tf', record_corrections, 100)
        delays = []
        missed = longest = recovered = 0
        pending, missing = [], []
        counts = Counter()
        samples = []
        tick = start + 2_000_000_000
        process = localization_process(trial)
        resources = [resource_sample(process)] if process else []
        begin = time.monotonic()
        next_sample = begin + 1.
        for topic, data, stamp in messages(self.bag, kinds):
            elapsed = (stamp - start) * 1.e-9
            if self.seconds and elapsed > self.seconds:
                break
            msg = deserialize_message(data, kinds[topic])
            if topic == '/tf':
                msg.transforms = [tf for tf in msg.transforms if tf.header.frame_id == 'odom'
                                  and tf.child_frame_id == 'base_footprint']
                if not msg.transforms:
                    continue
            # Scale the wall-time schedule only. Keep /clock, sensor and TF
            # timestamps on the same original timeline, without cumulative sleeps.
            deadline = begin + elapsed / self.rate
            while (remaining := deadline - time.monotonic()) > 0.:
                rclpy.spin_once(node, timeout_sec=remaining)
            delays.append(1000 * max(0., time.monotonic() - deadline))
            clock.publish(Clock(clock=Time(nanoseconds=stamp).to_msg()))
            writers[topic].publish(msg)
            counts[topic] += 1
            rclpy.spin_once(node, timeout_sec=0.)
            if process and time.monotonic() >= next_sample:
                resources.append(resource_sample(process))
                next_sample += 1.
            while stamp >= tick:
                if any(p.poll() is not None for p in trial.children):
                    raise RuntimeError('Localization process exited during playback')
                # Compare both TF chains at the same time after processing latency.
                at = Time(nanoseconds=tick - 1_000_000_000)
                # Retry absent samples for up to four more bag seconds. Keep
                # the original availability statistics and pose metrics intact.
                retry = []
                for past in pending:
                    if trial.tf.can_transform('map', 'base_footprint', past):
                        recovered += 1
                    elif at.nanoseconds - past.nanoseconds < 4_000_000_000:
                        retry.append(past)
                pending = retry
                if trial.tf.can_transform('map', 'base_footprint', at):
                    tf = trial.tf.lookup_transform('map', 'base_footprint', at).transform
                    p, q = tf.translation, tf.rotation
                    samples.append((at.nanoseconds * 1.e-9, p.x, p.y,
                                    2 * math.atan2(q.z, q.w)))
                    missed = 0
                else:
                    pending.append(at)
                    if not missed:
                        frames = [f'{a} → {b}' for a, b in (
                            ('map', 'odom'), ('odom', 'base_footprint'))
                            if not trial.tf.can_transform(a, b, at)]
                        missing.append(((at.nanoseconds - start) * 1.e-9, ', '.join(frames)))
                    missed += 1
                    longest = max(missed, longest)
                tick += 200_000_000
        wall = time.monotonic() - begin
        if process:
            resources.append(resource_sample(process))
            report_resources(trial, process, resources)
        trial.note(f'{self.bag.name} · {elapsed:.1f} s · {dict(counts)}')
        trial.note(f'实测 {elapsed/wall:.2f}× · 耗时 {wall:.1f} s · '
                   f'发包延迟 P95 {np.percentile(delays, 95):.1f} ms（墙钟）')
        if len(stamps) < 2:
            raise RuntimeError('Insufficient map -> odom updates')
        gaps = np.diff(np.unique(stamps)) * 1.e-9
        trial.note(f'map → odom 更新 {len(stamps)} 次 · 最大时间戳间隔 {gaps.max():.3f} s')
        if not samples or not all(counts.values()) or set(counts) != set(kinds):
            raise RuntimeError('Insufficient inputs or no map -> base_footprint TF')
        if node.count_publishers('/cmd_vel') or node.count_publishers('/cmd_vel_nav'):
            raise RuntimeError('Unexpected velocity source during replay')
        times, x, y, yaw = np.asarray(samples).T
        ref = self.reference
        dx = x - np.interp(times, ref[:, 0], ref[:, 1])
        dy = y - np.interp(times, ref[:, 0], ref[:, 2])
        da = yaw - np.interp(times, ref[:, 0], ref[:, 3])
        angular = np.degrees(np.abs(np.arctan2(np.sin(da), np.cos(da))))
        position = np.hypot(dx, dy)
        ticks = (tick - start - 2_000_000_000) // 200_000_000
        trial.note(f'5 Hz 对齐（滞后 1 s 查询）· {len(times)} / {ticks} 个有效 TF 样本 · '
                   f'最长连续缺失 {longest * .2:.1f} s · 无速度发布者')
        if missing:
            starts = '、'.join(f'{t:.1f} s ({frames})' for t, frames in missing[:5])
            trial.note(f'共 {len(missing)} 段查询缺失，起点（最多列出 5 段）· {starts}')
            trial.note(f'在后续最多 4 s 内复查 · {recovered} 个恢复，'
                       f'{ticks - len(times) - recovered} 个到复查截止仍缺失')
        for label, values, unit in (('位置', position, 'm'), ('朝向', angular, '°')):
            median, p95, worst = np.percentile(values, [50, 95, 100])
            trial.note(f'{label}差异 · 中位 {median:.3f} {unit} · '
                       f'P95 {p95:.3f} {unit} · 最大 {worst:.3f} {unit}'
                       f'（录包第 {times[values.argmax()] - start * 1.e-9:.1f} 秒）')
        if times[-1] < start*1.e-9 + elapsed - 2.:
            raise RuntimeError('Localization TF stopped before playback ended')
        if ticks > len(times) + recovered:
            raise RuntimeError('Some localization TF samples were still missing after rechecking')
