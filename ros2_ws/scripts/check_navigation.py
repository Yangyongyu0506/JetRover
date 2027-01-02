#!/usr/bin/env python3
"""Exercise the installed Nav2 launch files in private ROS domains without hardware.

Run from a sourced Rover workspace. Only the public input interfaces are simulated.
The localization TF, path, actions and velocity commands come from the deployed nodes.
"""

from contextlib import ExitStack, contextmanager
from datetime import datetime
from html import escape
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import traceback

from action_msgs.msg import GoalStatus, GoalStatusArray
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from cartographer_ros_msgs.msg import TrajectoryStates
from cartographer_ros_msgs.srv import GetTrajectoryStates
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from nav_msgs.srv import GetMap
from nav2_msgs.srv import GetCostmap
import numpy as np
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.action import get_action_names_and_types
from rclpy.duration import Duration
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener
from ugv_nav.maps import map_yaml
import yaml

ROOT = Path(__file__).resolve().parents[2]
# Two clear positions on home. Start with a nonidentity map -> odom transform.
START = (.12, -.12, 1.05)
GOALS = [(1.2, -.19, -.65), (.22, -.14, 2.40)]


def require(condition, detail):
    if not condition:
        raise AssertionError(detail)


def pose_msg(pose, xyz):
    x, y, yaw = xyz
    pose.position.x, pose.position.y = x, y
    pose.orientation.z = math.sin(yaw / 2)
    pose.orientation.w = math.cos(yaw / 2)


def xytheta(transform):
    p, q = transform.translation, transform.rotation
    return p.x, p.y, 2. * math.atan2(q.z, q.w)


def error(actual, target):
    return (math.dist(actual[:2], target[:2]),
            abs(math.remainder(actual[2] - target[2], math.tau)))


def executable(package, name):
    return str(Path(get_package_prefix(package)) / 'lib' / package / name)


@contextmanager
def process(args, log, shutdown_timeout=15):
    """Stop only this test's own subprocesses, also when an assertion fails."""
    child = subprocess.Popen(args, stdin=subprocess.DEVNULL, stdout=log,
                             stderr=subprocess.STDOUT, start_new_session=True)
    try:
        yield child
    finally:
        if child.poll() is None:
            # Non-interactive ros2 launch forwards SIGINT to its own children.
            # Signalling the whole group here would interrupt their cleanup twice.
            child.send_signal(signal.SIGINT)
        try:
            child.wait(timeout=shutdown_timeout)
        except subprocess.TimeoutExpired:
            os.killpg(child.pid, signal.SIGKILL)
            child.wait()
            raise


class VirtualRover:
    """Integrate Twist output. Simulate the LD06 in acquisition order and raw odometry."""

    def __init__(self, node, tf):
        self.node, self.tf = node, tf
        self.raw = node.create_publisher(Odometry, '/odom/raw', 10)
        self.lidar = node.create_publisher(LaserScan, '/scan', 10)
        self.grid = None
        self.x = self.y = self.yaw = self.v = self.w = 0.
        self.cmd = []
        self.last = time.monotonic()
        self.scanned = 0.
        node.create_subscription(Twist, '/cmd_vel', self.command, 10)
        node.create_timer(.02, self.step)

    def command(self, msg):
        self.v, self.w = msg.linear.x, msg.angular.z
        require(-.15001 <= self.v <= .30001 and abs(self.w) <= 1.00001 and msg.linear.y == 0,
                f'Unexpected velocity {msg}')
        self.cmd.append((self.v, self.w))

    def world(self):
        x, y, a = START
        return (x + math.cos(a)*self.x - math.sin(a)*self.y,
                y + math.sin(a)*self.x + math.cos(a)*self.y, a + self.yaw)

    def load(self, grid):
        self.info = grid.info
        self.grid = np.asarray(grid.data).reshape(grid.info.height, grid.info.width)
        self.mount = xytheta(self.tf.lookup_transform(
            'base_footprint', 'base_lidar_link', Time()).transform)
        self.steps = np.arange(.05, 12., self.info.resolution / 2)
        self.bearings = np.linspace(math.tau, 0., 450)
        self.age = np.linspace(.1, 0., len(self.bearings))

    def step(self):
        now = time.monotonic()
        dt, self.last = now - self.last, now
        heading = self.yaw + self.w * dt / 2
        self.x += self.v * dt * math.cos(heading)
        self.y += self.v * dt * math.sin(heading)
        self.yaw += self.w * dt
        stamp = self.node.get_clock().now()
        odom = Odometry()
        odom.header.stamp = stamp.to_msg()
        odom.header.frame_id, odom.child_frame_id = 'odom', 'base_footprint'
        pose_msg(odom.pose.pose, (self.x, self.y, self.yaw))
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = self.v, self.w
        self.raw.publish(odom)
        if self.grid is not None and now - self.scanned >= .095:
            self.scanned = now
            self.scan(stamp)

    def scan(self, stamp):
        # Ray march against the grid actually returned by map_server.
        x, y, yaw = self.world()
        dx, dy, heading = self.mount
        a = yaw - self.w * self.age
        ox = x + (dx - self.v*self.age)*np.cos(a) - dy*np.sin(a)
        oy = y + (dx - self.v*self.age)*np.sin(a) + dy*np.cos(a)
        theta = a + heading + self.bearings
        origin = self.info.origin.position
        ix = ((ox[:, None] + np.cos(theta)[:, None]*self.steps - origin.x) /
              self.info.resolution).astype(int)
        iy = ((oy[:, None] + np.sin(theta)[:, None]*self.steps - origin.y) /
              self.info.resolution).astype(int)
        valid = (ix >= 0) & (ix < self.info.width) & (iy >= 0) & (iy < self.info.height)
        hit = valid & (self.grid.take(iy*self.info.width + ix, mode='clip') == 100)
        ranges = np.where(hit.any(axis=1), self.steps[hit.argmax(axis=1)], np.nan)
        scan = LaserScan()
        scan.header.frame_id = 'base_lidar_link'
        scan.header.stamp = (stamp - Duration(seconds=.1)).to_msg()
        scan.angle_min, scan.angle_max = math.tau, 0.
        scan.angle_increment = -math.tau / (len(ranges) - 1)
        scan.scan_time, scan.time_increment = .1, .1 / (len(ranges) - 1)
        scan.range_min, scan.range_max = .02, 25.
        scan.ranges = ranges.tolist()
        self.lidar.publish(scan)


def flatten(data, prefix=''):
    for key, value in data.items():
        if isinstance(value, dict):
            yield from flatten(value, prefix + key + '.')
        else:
            yield prefix + key, value


class Trial:
    def __init__(self, node, backend, children, note, simulate=True):
        self.node, self.backend, self.children, self.note = node, backend, children, note
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node)
        self.initial = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.goals, self.plans, self.raw_commands = {}, [], []
        self.maps = []
        transient = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, '/map', self.maps.append, transient)
        if not simulate:
            return
        self.robot = VirtualRover(node, self.tf)
        self.goal = node.create_publisher(PoseStamped, '/goal_pose', 1)
        node.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                                 self.status, 10)
        node.create_subscription(NavPath, '/plan', self.plans.append, 10)
        node.create_subscription(Twist, '/cmd_vel_nav', self.raw_commands.append, 10)

    def status(self, msg):
        for g in msg.status_list:
            self.goals[bytes(g.goal_info.goal_id.uuid)] = g.status

    def wait(self, label, condition, timeout=15.):
        deadline = time.monotonic() + timeout
        while not condition():
            for p in self.children:
                require(p.poll() is None, f'Exited during {label}: {p.args}')
            require(time.monotonic() < deadline, f'Timeout: {label}, goals={self.goals}')
            rclpy.spin_once(self.node, timeout_sec=.02)

    def pump(self, duration):
        end = time.monotonic() + duration
        self.wait('spin', lambda: time.monotonic() >= end, duration + 1.)

    def call(self, name, kind, **fields):
        client = self.node.create_client(kind, name)
        try:
            self.wait(name, client.service_is_ready)
            reply = client.call_async(kind.Request(**fields))
            self.wait(name, reply.done)
            return reply.result()
        finally:
            self.node.destroy_client(client)

    def localized(self):
        return self.tf.can_transform('map', 'base_footprint', Time())

    def estimate(self):
        return xytheta(self.tf.lookup_transform('map', 'base_footprint', Time()).transform)

    def check_params(self, only):
        share = Path(get_package_share_directory('ugv_nav'))
        params = yaml.safe_load((share / 'config/nav2.yaml').read_text())
        params['map_server']['ros__parameters']['yaml_filename'] = str(map_yaml(share, 'home'))
        count, failures = 0, []
        for name, cfg in params.items():
            if (name == 'amcl' and self.backend != 'amcl') or (
                    only and name not in ('map_server', 'amcl')):
                continue
            if name in cfg:
                cfg = cfg[name]
                name += '/' + name
            expected = dict(flatten(cfg['ros__parameters']))
            actual = self.call('/' + name + '/get_parameters', GetParameters,
                               names=list(expected)).values
            for (key, value), item in zip(expected.items(), actual):
                got = parameter_value_to_python(item)
                if isinstance(value, list) and got is not None:
                    got = list(got)
                if got != value:
                    failures.append(f'{name}.{key}={got!r}, wanted {value!r}')
                count += 1
        require(not failures, 'Parameter mismatches: ' + ', '.join(failures))
        self.note(f'{count} 项已加载的 ROS 参数与配置一致，包括地图文件路径')

    def check_graph(self, only, compose):
        def endpoints(topic, pubs):
            query = (self.node.get_publishers_info_by_topic if pubs
                     else self.node.get_subscriptions_info_by_topic)
            return {ep.node_name for ep in query(topic)}

        def expect(topic, expected, pubs=False, exact=False):
            names = endpoints(topic, pubs)
            require(expected == names if exact else expected <= names,
                    f'{topic} publishers={pubs} expected {expected}, got {names}')

        nodes = set(self.node.get_node_names())
        require(not nodes.intersection({'serial_node', 'LD06', 'rf2o_laser_odometry',
                                        'foxglove_bridge', 'slam_toolbox', 'rviz2'}), nodes)
        require(('nav2_container' in nodes) == (compose and not only), 'Composition mode')
        amcl = self.backend == 'amcl'
        require(('amcl' in nodes) == amcl and ('cartographer_node' in nodes) != amcl, nodes)
        expect('/initialpose', {'amcl' if amcl else 'cartographer_initial_pose'}, exact=True)
        expect('/map', {'map_server'}, True, True)
        expect('/odom', {'odom_interface'}, True, True)
        expect('/scan', {'amcl' if amcl else 'cartographer_node'})
        if not amcl:
            expect('/odom', {'cartographer_node'})
        self.note('单一地图服务器与定位源，TF 链 map → odom → base_footprint → base_lidar_link')
        if only:
            require('bt_navigator' not in nodes and not endpoints('/cmd_vel', True),
                    'Localization-only mode started control nodes')
            return
        expect('/scan', {'local_costmap', 'global_costmap'})
        expect('/odom', {'bt_navigator', 'controller_server'})
        expect('/goal_pose', {'bt_navigator'}, exact=True)
        expect('/cmd_vel_nav', {'controller_server', 'behavior_server'}, True, True)
        expect('/cmd_vel_nav', {'velocity_smoother'})
        expect('/cmd_vel', {'velocity_smoother'}, True, True)
        self.note('/goal_pose → bt_navigator，控制和恢复 → /cmd_vel_nav → 平滑 → /cmd_vel')
        actions = dict(get_action_names_and_types(self.node))
        for name, kind in [('navigate_to_pose', 'NavigateToPose'),
                           ('compute_path_to_pose', 'ComputePathToPose'),
                           ('follow_path', 'FollowPath'), ('spin', 'Spin'),
                           ('backup', 'BackUp'), ('wait', 'Wait')]:
            require(actions.get('/' + name) == ['nav2_msgs/action/' + kind], (name, actions))
        services = dict(self.node.get_service_names_and_types())
        for grid in ('local_costmap', 'global_costmap'):
            key = f'/{grid}/clear_entirely_{grid}'
            require(services.get(key) == ['nav2_msgs/srv/ClearEntireCostmap'], key)
        self.note('核对 6 个导航与恢复动作类型、两张代价地图的清除服务和生命周期服务')

    def check_grid_origin(self, grid):
        """Join /tf_static late like a 3D viewer, before sending the initial pose."""
        transforms = []
        sub = self.node.create_subscription(
            TFMessage, '/tf_static',
            lambda msg: transforms.extend(tf for tf in msg.transforms
                                          if tf.child_frame_id == 'map_grid_origin'),
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        try:
            self.wait('latched map_grid_origin TF', lambda: transforms)
        finally:
            self.node.destroy_subscription(sub)
        origin = grid.info.origin
        for tf in transforms:
            require(tf.header.frame_id == 'map', tf)
            p, q = tf.transform.translation, tf.transform.rotation
            expected, rotation = origin.position, origin.orientation
            distance = math.dist((p.x, p.y, p.z), (expected.x, expected.y, expected.z))
            dot = q.x*rotation.x + q.y*rotation.y + q.z*rotation.z + q.w*rotation.w
            require(distance < 1.e-6 and abs(abs(dot) - 1.) < 1.e-6,
                    f'Grid TF {tf.transform} disagrees with map origin {origin}')
        self.note('晚订阅 /tf_static 收到 map → map_grid_origin，与地图原点及朝向一致')

    def initialize(self):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.node.get_clock().now().to_msg()
        pose_msg(msg.pose.pose, START)
        for i in (0, 7, 35):
            msg.pose.covariance[i] = .025**2
        self.initial.publish(msg)
        self.wait('map TF after /initialpose', self.localized)
        self.pump(1.)
        distance, yaw = error(self.estimate(), START)
        require(distance <= .10 and yaw <= .15, f'Initial pose error {distance}, {yaw}')
        self.note(f'初始定位偏差 {100*distance:.1f} cm，{math.degrees(yaw):.1f}°')
        if self.backend == 'cartographer':
            response = self.call('/get_trajectory_states', GetTrajectoryStates)
            states = response.trajectory_states
            live = [i for i, s in zip(states.trajectory_id, states.trajectory_state)
                    if s == TrajectoryStates.ACTIVE]
            require(len(live) == 1 and TrajectoryStates.FROZEN in states.trajectory_state, states)
            return live[0]

    def drive(self, target):
        seen = set(self.goals)
        self.plans.clear()
        self.raw_commands.clear()
        self.robot.cmd.clear()
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.node.get_clock().now().to_msg()
        pose_msg(msg.pose, target)
        start = time.monotonic()
        self.goal.publish(msg)
        self.wait('/goal_pose accepted', lambda: set(self.goals) - seen)
        goal, = set(self.goals) - seen
        self.wait('navigation result', lambda: self.goals[goal] >= GoalStatus.STATUS_SUCCEEDED, 50)
        require(self.goals[goal] == GoalStatus.STATUS_SUCCEEDED, f'Goal {self.goals[goal]}')
        elapsed = time.monotonic() - start
        self.pump(.65)
        require(any(p.header.frame_id == 'map' and p.poses for p in self.plans), 'Missing plan')
        require(self.raw_commands and self.robot.cmd[-1] == (0., 0.), 'No final stop')
        speed = max(v for v, _ in self.robot.cmd)
        turn = max(abs(w) for _, w in self.robot.cmd)
        require(speed > 0. and turn > 0., 'No linear or angular motion')
        require(any(0. < abs(w) < .2 for _, w in self.robot.cmd), 'No small turn commands')
        dist, angle = error(self.robot.world(), target)
        loc, yaw = error(self.estimate(), target)
        self.note(f'目标 {target}  成功并停车 · {elapsed:.1f} s · {len(self.plans)} 次规划 · '
                  f'峰值 {speed:.2f} m/s、{turn:.2f} rad/s · 定位终差 {100*loc:.1f} cm、'
                  f'{math.degrees(yaw):.1f}° · 模拟真值终差 {100*dist:.1f} cm、'
                  f'{math.degrees(angle):.1f}°')

    def run(self, only, compose):
        self.wait('external TF + map + /initialpose listener',
                  lambda: self.maps and self.initial.get_subscription_count() and
                  self.tf.can_transform('odom', 'base_lidar_link', Time()), 35)
        grid = self.call('/map_server/map', GetMap).map
        require(grid.header.frame_id == 'map' and grid.data == self.maps[-1].data,
                'Service and latched grid disagree')
        self.check_grid_origin(grid)
        if self.backend == 'cartographer':
            states = self.call('/get_trajectory_states', GetTrajectoryStates).trajectory_states
            require(states.trajectory_id and set(states.trajectory_state) == {
                TrajectoryStates.FROZEN}, f'Expected only frozen trajectories: {states}')
            self.note('初始位姿前仅载入冻结轨迹')
        self.robot.load(grid)
        self.pump(1.)
        require(not self.tf.can_transform('map', 'odom', Time()) and
                not self.localized() and not self.robot.cmd, 'Unexpected startup pose or motion')
        self.note(f'{grid.info.width} × {grid.info.height} 地图，/map 与 /map_server/map 一致，'
                  '初始位姿前无 map → odom 或速度指令')
        first = self.initialize()
        if self.backend == 'cartographer':
            require(first != self.initialize(), 'No new trajectory on reinitialization')
            self.note('重复 /initialpose 后保留冻结轨迹，仅一条新定位轨迹运行')
        for role in (['localization'] if only else ['localization', 'navigation']):
            service = f'/lifecycle_manager_{role}/is_active'
            self.wait(service, lambda: self.call(service, Trigger).success, 30)
        self.pump(.6)
        self.check_graph(only, compose)
        self.check_params(only)
        if not only:
            for kind, frame, width, height, resolution in (
                    ('global', 'map', grid.info.width, grid.info.height, grid.info.resolution),
                    ('local', 'odom', 120, 120, .025)):
                costmap = self.call(f'/{kind}_costmap/get_costmap', GetCostmap).map
                meta = costmap.metadata
                require(costmap.header.frame_id == frame and
                        (meta.size_x, meta.size_y) == (width, height) and
                        math.isclose(resolution, meta.resolution, abs_tol=1e-6), meta)
                self.note(f'{kind} 实际代价地图 {width} × {height} · {resolution:.3f} m/格')
            for target in GOALS:
                self.drive(target)


def exercise(backend, mode, domain, log, note, replay):
    """Use a fresh loopback-only domain, free of any other ROS participants."""
    only, compose = mode == 'localization', mode == 'composition'
    os.environ.update(ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1')
    rclpy.init(args=[])
    node = rclpy.create_node('rover_navigation_check')
    try:
        until = time.monotonic() + 1.5
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.05)
        require(node.get_node_names() == [node.get_name()], f'ROS domain {domain} is not empty')
        launch = ['ros2', 'launch', 'ugv_nav', f'nav2_{backend}.launch.py']
        shutdown_timeout = 15
        if replay:
            # At high rates Cartographer can still be optimizing constraints
            # when the bag ends. Allow only this offline launch to drain them.
            if backend == 'cartographer':
                launch.append('sigterm_timeout:=600')
                shutdown_timeout = 615
            commands = [launch + ['mode:=localization', 'use_sim_time:=true']]
        else:
            urdf = Path(get_package_share_directory('ugv_bringup')) / 'urdf/ugv_rover.urdf'
            if only:
                launch.append('mode:=localization')
            elif not compose:
                launch.append('use_composition:=False')
            commands = [[executable('robot_state_publisher', 'robot_state_publisher'), str(urdf)],
                        [executable('ugv_bringup', 'odom_interface')], launch]
        with ExitStack() as stack:
            children = [stack.enter_context(process(cmd, log, shutdown_timeout))
                        for cmd in commands]
            trial = Trial(node, backend, children, note, simulate=not replay)
            if replay:
                replay.run(trial)
                stopping = time.monotonic()
                print('  回放结束，等待定位进程退出', flush=True)
            else:
                trial.run(only, compose)
        if replay:
            note(f'定位进程关停耗时 {time.monotonic() - stopping:.1f} s')
        require(all(p.returncode == 0 for p in children), [p.returncode for p in children])
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--backend', choices=['amcl', 'cartographer'], action='append')
    parser.add_argument('--mode', choices=['composition', 'processes', 'localization'],
                        action='append')
    parser.add_argument('--bag', type=Path, help='Replay the home mapping bag')
    parser.add_argument('--seconds', type=int, default=90, help='Replay seconds, 0 for full bag')
    parser.add_argument('--rate', type=float, default=1., help='Bag playback speed multiplier')
    args = parser.parse_args()
    if not math.isfinite(args.rate) or args.rate <= 0. or (args.rate != 1. and not args.bag):
        parser.error('--rate requires --bag and a finite, positive multiplier')
    replay = None
    heading = 'Nav2 双定位软件闭环验收'
    description = (f'使用 home 栅格模拟顺时针雷达与差速运动，起点为 {START}，坐标单位为 m、m、rad。'
                   '真实定位节点提供全局 TF，Nav2 从 /goal_pose 生成规划与速度，虚拟底盘积分后经 '
                   'odom_interface 反馈。')
    if args.bag:
        if args.mode or args.seconds < 0 or args.backend not in (None, ['cartographer']):
            parser.error('--bag requires nonnegative --seconds and the Cartographer reference. '
                         'Omit --mode and use --backend cartographer or both by default.')
        from navigation_replay import Replay
        replay = Replay(args.bag, args.seconds, args.rate)
        args.mode, args.backend = ['replay'], args.backend or ['cartographer', 'amcl']
        heading = f'Nav2 建图录包定位对照 · {args.rate:g}×'
        description = ('使用冻结轨迹起点和建图录包。保留原始时间戳，'
                       '只输入雷达、里程计、车体 TF 和时钟，不回放控制指令或全局定位。'
                       '通过表示定位 TF 最迟在复查时可用，进程正常关停。倍速结果仅用于筛查。差异以同一录包生成的'
                       '冻结建图轨迹为参考，不能当作独立真值或实车精度。')
    now = datetime.now()
    run = ROOT / 'data' / now.strftime('navigation-%Y%m%d-%H%M%S-%f')
    run.mkdir(parents=True)
    revision = subprocess.check_output(['git', 'rev-parse', '--short', 'HEAD'],
                                       cwd=ROOT, text=True).strip()
    results = []
    failures = 0
    for mode in args.mode or ['composition', 'processes', 'localization']:
        for backend in args.backend or ['amcl', 'cartographer']:
            title = f'{backend.upper()} · {mode}'
            print(title, flush=True)
            rows = []

            def note(detail):
                print('  ' + detail, flush=True)
                rows.append('<li>' + escape(detail) + '</li>')

            passed = False
            log = run / f'{backend}-{mode}.log'
            with tempfile.TemporaryDirectory(dir='/tmp') as tmp, log.open('w') as stream:
                os.environ.update(TMPDIR=tmp, ROS_LOG_DIR=tmp)
                try:
                    exercise(backend, mode, 90 + len(results), stream, note, replay)
                    stream.flush()
                    issues = [line for line in log.read_text(errors='replace').splitlines()
                              if 'process has died' in line or 'escalating to' in line]
                    require(not issues, [line.split(', cmd ')[0] for line in issues[:3]])
                    passed = True
                    note('所有进程正常退出')
                except Exception as exc:
                    failures += 1
                    traceback.print_exc()
                    note(str(exc))
                    print('Log:', log, flush=True)
            state = '通过' if passed else '失败'
            results.append(
                f'<section><h2>{title} · {state}</h2><ul>{"".join(rows)}</ul></section>')
    report = run / 'report.html'
    content = f"""<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>{heading} · {len(results)-failures}/{len(results)} 通过</title>
<style>body{{margin:3em auto;max-width:900px;padding:0 1em;color:#152d3b;background:#f4f7fa;
font:16px/1.7 system-ui,sans-serif}}h1,h2{{line-height:1.35}}h2{{font-size:1.15rem;color:#15705c}}
section{{padding:.4em 1.3em;background:white;margin:1em auto;border-radius:.7em}}
li{{margin:.4em 0;overflow-wrap:anywhere}}small{{color:#586d80}}</style>
<small>Jetson · ROS 2 Humble · {revision} · {now:%Y-%m-%d %H:%M:%S}</small>
<h1>{heading}</h1><b>{len(results)-failures} / {len(results)} 组通过</b>
<p>{description}未接入车体或 Foxglove。每次使用独立本机 ROS 域。</p>
{''.join(results)}</html>"""
    report.write_text(content, encoding='utf-8')
    print(report)
    return int(failures > 0)


if __name__ == '__main__':
    raise SystemExit(main())
