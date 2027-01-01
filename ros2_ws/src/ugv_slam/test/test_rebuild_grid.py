"""Tests for the frozen-trajectory exporter."""

from pathlib import Path
from subprocess import CompletedProcess
from unittest.mock import patch

import pytest
from ugv_slam.rebuild_grid import rebuild, writer_config
import yaml


def test_writer_options():
    """Check both tracking frames and reject invalid range and cell sizes."""
    template = '$tracking_frame $min_range $max_range $resolution'
    for imu, frame in [(False, 'base_footprint'), (True, 'base_imu_link')]:
        config = writer_config(template, imu, 0.15, 3.0, 0.05)
        assert config == f'{frame} 0.15 3.0 0.05'
    for params in [(-1, 5, .05), (2, 1, .05), (0, float('inf'), .05), (0, 5, 0)]:
        with pytest.raises(ValueError):
            writer_config(template, False, *params)


def test_protect_input(tmp_path):
    """Reject existing output and a missing state before touching any data."""
    with pytest.raises(FileExistsError):
        rebuild(tmp_path, tmp_path / 'state', tmp_path, False, .15, 5., .05)
    with pytest.raises(ValueError, match='state'):
        rebuild(tmp_path, tmp_path / 'state', tmp_path / 'out', False, .15, 5., .05)


def test_frozen_export(tmp_path):
    """Test output isolation, CLI arguments and cleanup without ROS processes."""
    state = tmp_path / 'map.pbstream'
    state.write_bytes(b'fixed')
    output = tmp_path / 'candidate'
    share = Path(__file__).resolve().parents[1]

    def write_grid(command, cwd, **kwargs):
        assert command[0].name == 'cartographer_assets_writer'
        assert command[command.index('-pose_graph_filename') + 1] == state
        assert command[command.index('-bag_filenames') + 1] == tmp_path
        assert '-use_bag_transforms=true' in command
        config = command[command.index('-configuration_directory') + 1] / 'grid.lua'
        assert 'max_range = 4.0' in config.read_text()
        assert 'base_footprint' in config.read_text()
        (cwd / 'map.pgm').write_bytes(b'P5\n2 1\n255\n\x00\xff')
        (cwd / 'map.yaml').write_text(yaml.safe_dump({'image': './map.pgm', 'resolution': .05}))
        return CompletedProcess(command, 0)

    with patch('ugv_slam.rebuild_grid.check_source'), \
            patch('ugv_slam.rebuild_grid.get_package_prefix', return_value='/opt/ros/humble'), \
            patch('ugv_slam.rebuild_grid.get_package_share_directory', return_value=share), \
            patch('ugv_slam.rebuild_grid.subprocess.run', side_effect=write_grid):
        rebuild(tmp_path, state, output, False, .15, 4., .05)
    assert state.read_bytes() == b'fixed'
    assert (output / 'map.pgm').is_file() and (output / 'map.yaml').is_file()
    assert not (output / 'map.pbstream').exists()
    assert not list(tmp_path.glob('.grid-*'))
