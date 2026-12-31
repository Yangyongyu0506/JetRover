"""Build a Cartographer state and ROS occupancy map from a stopped rover recording."""

import argparse
from collections import Counter
import os
from pathlib import Path
import subprocess
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rclpy.serialization import deserialize_message, serialize_message
import rosbag2_py as bag
from tf2_msgs.msg import TFMessage


TOPICS = {
    '/tf': 'tf2_msgs/msg/TFMessage',
    '/tf_static': 'tf2_msgs/msg/TFMessage',
    '/odom': 'nav_msgs/msg/Odometry',
    '/scan': 'sensor_msgs/msg/LaserScan',
    '/imu/data_raw': 'sensor_msgs/msg/Imu',
}
MOUNTS = {
    'base_link': 'base_footprint',
    'base_lidar_link': 'base_link',
    'base_imu_link': 'base_link',
}


def storage(path):
    """Use the uncompressed SQLite3 format produced by record.sh."""
    return bag.StorageOptions(uri=str(path), storage_id='sqlite3')


def messages(source, topics):
    """Restrict every pass to its required inputs, even for a full driving bag."""
    reader = bag.SequentialReader()
    reader.open(storage(source), bag.ConverterOptions('', ''))
    types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    for name in topics:
        if types.get(name) != TOPICS[name]:
            raise ValueError(f'Expected {name} with type {TOPICS[name]}')
    reader.set_filter(bag.StorageFilter(topics=list(topics)))
    while reader.has_next():
        yield reader.read_next()


def recorded_mounts(source, imu):
    """Collect latched extrinsics before the first scan, including late discoveries."""
    required = dict(MOUNTS)
    if not imu:
        del required['base_imu_link']
    found = {}
    for _, data, _ in messages(source, ['/tf_static']):
        for tf in deserialize_message(data, TFMessage).transforms:
            child = tf.child_frame_id
            if child not in required:
                continue
            if (tf.header.frame_id != required[child] or
                    (child in found and found[child].transform != tf.transform)):
                raise ValueError(f'Conflicting static transform for {child}')
            found[child] = tf
    missing = required.keys() - found.keys()
    if missing:
        raise ValueError(f'Missing fixed transforms for {sorted(missing)}')
    return TFMessage(transforms=list(found.values()))


def prepare_bag(source, target, imu):
    """Normalize names for Humble offline_node while keeping sensor timestamps intact."""
    mounts = recorded_mounts(source, imu)
    names = {'/tf': '/tf', '/scan': '/scan', '/odom': '/odom'}
    if imu:
        # Humble's offline reader looks for /imu even with a ROS topic remap.
        names['/imu/data_raw'] = '/imu'
    writer = bag.SequentialWriter()
    writer.open(storage(target), bag.ConverterOptions('', ''))
    writer.create_topic(bag.TopicMetadata('/tf_static', TOPICS['/tf_static'], 'cdr'))
    for src, dst in names.items():
        writer.create_topic(bag.TopicMetadata(dst, TOPICS[src], 'cdr'))
    counts = Counter()
    try:
        for name, data, time_ns in messages(source, names):
            if not counts:
                writer.write('/tf_static', serialize_message(mounts), time_ns)
                counts['/tf_static'] += 1
            if name == '/tf':
                msg = deserialize_message(data, TFMessage)
                # Never feed a previous global correction back to the mapper.
                local = [t for t in msg.transforms if t.child_frame_id == 'base_footprint']
                if not local:
                    continue
                if len(local) != 1 or local[0].header.frame_id != 'odom':
                    raise ValueError('Expected one odom -> base_footprint transform')
                if len(msg.transforms) != 1:
                    data = serialize_message(TFMessage(transforms=local))
            writer.write(names[name], data, time_ns)
            counts[name] += 1
    finally:
        # Closing the Humble writer finalizes metadata.yaml before the C++ reader opens it.
        del writer
    missing = names.keys() - counts.keys()
    if missing:
        raise ValueError(f'No messages for {sorted(missing)}')
    return counts


def check_grid(path):
    """Reject an empty or uniform PGM even if the converter returned success."""
    with path.open('rb') as grid:
        if grid.readline().strip() != b'P5':
            raise ValueError('Expected a binary PGM map')
        line = grid.readline()
        while line.startswith(b'#'):
            line = grid.readline()
        width, height = map(int, line.split())
        if grid.readline().strip() != b'255' or width <= 0 or height <= 0:
            raise ValueError('Invalid map dimensions or intensity scale')
        pixels = grid.read()
        if len(pixels) != width * height or pixels.count(pixels[:1]) == len(pixels):
            raise ValueError('Truncated or uniform map. Check the sensor frames and coverage')


def run_mapper(source, output, imu, domain):
    """Run the native offline optimizer and export a relocatable map without hardware."""
    if not (source / 'metadata.yaml').is_file():
        raise ValueError(f'Expected a finalized bag directory at {source}')
    if output.exists():
        raise FileExistsError(f'Choose a new output directory. Already exists: {output}')
    config = Path(get_package_share_directory('ugv_slam')) / 'config'
    binaries = Path(get_package_prefix('cartographer_ros')) / 'lib/cartographer_ros'
    profile = 'cartographer_imu.lua' if imu else 'cartographer.lua'
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent, prefix='.carto-') as work:
        root = Path(work)
        inputs = root / 'inputs'
        counts = prepare_bag(source, inputs, imu)
        print(f'{profile} inputs {dict(counts)}', flush=True)
        result = root / 'map'
        result.mkdir()
        env = dict(os.environ, ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID=str(domain),
                   ROS_LOG_DIR=str(root / 'ros_logs'), TMPDIR=work)
        commands = [
            [binaries / 'cartographer_offline_node',
             '-configuration_directory', config, '-configuration_basenames', profile,
             '-bag_filenames', '../inputs', '-use_bag_transforms', 'true',
             '-save_state_filename', 'map.pbstream', '--ros-args', '-p', 'use_sim_time:=true'],
            [binaries / 'cartographer_pbstream_to_ros_map', '-pbstream_filename', 'map.pbstream',
             '-map_filestem', 'map', '-resolution', '0.05'],
        ]
        log = result / 'cartographer.log'
        with log.open('w') as stream:
            for command in commands:
                status = subprocess.run(command, cwd=result, env=env, stdout=stream,
                                        stderr=subprocess.STDOUT)
                if status.returncode:
                    raise RuntimeError(f'{command[0].name} failed ({status.returncode})\n'
                                       + log.read_text(errors='replace')[-1600:])
        for name in ('map.pbstream', 'map.yaml', 'map.pgm'):
            if not (result / name).stat().st_size:
                raise ValueError(f'Empty output {name}')
        check_grid(result / 'map.pgm')
        result.rename(output)
    print(f'Map saved to {output}')


def main():
    """Run offline SLAM against a recording with the public odometry and TF."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path, help='Directory printed by record.sh --map')
    parser.add_argument('-o', '--output', type=Path, help='New directory for the state and map')
    parser.add_argument('--imu', action='store_true', help='Also use the chassis IMU')
    parser.add_argument('--domain', type=int, default=88, help='Unused localhost ROS domain')
    args = parser.parse_args()
    source = args.bag.expanduser().resolve()
    output = args.output or source.with_name(source.name + ('-imu-map' if args.imu else '-map'))
    try:
        run_mapper(source, output.expanduser().resolve(), args.imu, args.domain)
    except (OSError, RuntimeError, ValueError) as exc:
        parser.exit(1, f'Offline mapping failed. {exc}\n')


if __name__ == '__main__':
    main()
