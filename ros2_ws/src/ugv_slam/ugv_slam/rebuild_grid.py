"""Render a new grid from the recorded LD06 scans along a frozen Cartographer path."""

import argparse
import math
import os
from pathlib import Path
from string import Template
import subprocess
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from ugv_slam.offline_map import check_grid, messages, recorded_mounts
import yaml


def writer_config(template, imu, min_range, max_range, resolution):
    """Render numeric Lua settings and match the original tracking frame."""
    if not 0 <= min_range < max_range or not math.isfinite(max_range):
        raise ValueError('Expected finite distances with 0 <= min-range < max-range')
    if not math.isfinite(resolution) or resolution <= 0:
        raise ValueError('Resolution must be positive and finite')
    return Template(template).substitute(
        tracking_frame='base_imu_link' if imu else 'base_footprint',
        min_range=min_range, max_range=max_range, resolution=resolution)


def check_source(source, imu):
    """Reject mismatched sensor inputs before opening the native writer."""
    info = yaml.safe_load((source / 'metadata.yaml').read_text(encoding='utf-8'))
    topics = info['rosbag2_bagfile_information']['topics_with_message_count']
    streams = {row['topic_metadata']['name'] for row in topics
               if row['topic_metadata']['type'] in (
                   'sensor_msgs/msg/LaserScan', 'sensor_msgs/msg/MultiEchoLaserScan',
                   'sensor_msgs/msg/PointCloud2') and row['message_count']}
    if streams != {'/scan'}:
        raise ValueError('Use the original --map bag with /scan as the only range stream')
    recorded_mounts(source, imu)
    first = next(messages(source, ['/scan']), None)
    scan = deserialize_message(first[1], LaserScan) if first else None
    if scan is None or scan.header.frame_id != 'base_lidar_link':
        raise ValueError('Expected /scan in base_lidar_link')


def rebuild(source, state, output, imu, min_range, max_range, resolution):
    """Write only a new PGM/YAML pair and log. Never update the input state."""
    if output.exists() or output.is_symlink():
        raise FileExistsError(f'Choose a new output directory. Already exists: {output}')
    if not state.is_file() or not state.stat().st_size:
        raise ValueError(f'Missing or empty Cartographer state: {state}')
    cfg = Path(get_package_share_directory('ugv_slam')) / 'config/rebuild_grid.lua.in'
    settings = writer_config(cfg.read_text(), imu, min_range, max_range, resolution)
    check_source(source, imu)
    writer = (Path(get_package_prefix('cartographer_ros')) /
              'lib/cartographer_ros/cartographer_assets_writer')
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent, prefix='.grid-') as work:
        tmp = Path(work)
        result = tmp / 'result'
        result.mkdir()
        config = tmp / 'grid.lua'
        config.write_text(settings)
        log = result / 'assets_writer.log'
        cmd = [writer, '-configuration_directory', tmp, '-configuration_basename', config.name,
               '-pose_graph_filename', state, '-bag_filenames', source, '-use_bag_transforms=true',
               '-output_file_prefix', './', '-logtostderr=true']
        env = dict(os.environ, ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='88',
                   ROS_LOG_DIR=str(tmp / 'logs'), TMPDIR=work)
        with log.open('w') as stream:
            stream.write(f'Bag {source}\nState {state}\n{settings}\n')
            stream.flush()
            status = subprocess.run(cmd, cwd=result, env=env, stdout=stream,
                                    stderr=subprocess.STDOUT)
        if status.returncode:
            raise RuntimeError(f'Assets writer failed ({status.returncode})\n'
                               + log.read_text(errors='replace')[-1600:])
        check_grid(result / 'map.pgm')
        meta = yaml.safe_load((result / 'map.yaml').read_text())
        if (meta['image'] not in ('map.pgm', './map.pgm') or
                not math.isclose(meta['resolution'], resolution, abs_tol=1e-6)):
            raise ValueError('Unexpected exported map metadata')
        result.rename(output)
    print(f'Grid saved to {output}. Use the new YAML and PGM together.')


def main():
    """Reuse a single-trajectory state and the corresponding compact recording."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path, help='Original record.sh --map bag directory')
    parser.add_argument('--state', type=Path, required=True, help='Matching map.pbstream')
    parser.add_argument('-o', '--output', type=Path, required=True, help='New output directory')
    parser.add_argument('--imu', action='store_true', help='State built with offline_map --imu')
    parser.add_argument('--min-range', type=float, default=0.15, help='Minimum range (m)')
    parser.add_argument('--max-range', type=float, default=5.0, help='Maximum range (m)')
    parser.add_argument('--resolution', type=float, default=0.05, help='Grid cell size (m)')
    args = parser.parse_args()
    try:
        rebuild(args.bag.expanduser().resolve(), args.state.expanduser().resolve(),
                args.output.expanduser().absolute(), args.imu, args.min_range,
                args.max_range, args.resolution)
    except (OSError, RuntimeError, KeyError, ValueError, yaml.YAMLError) as exc:
        parser.exit(1, f'Grid rebuild failed. {exc}\n')


if __name__ == '__main__':
    main()
