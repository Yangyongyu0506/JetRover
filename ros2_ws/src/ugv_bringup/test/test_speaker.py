"""Test the initialization cue without opening an audio device."""

from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock, patch

from nav_msgs.msg import Odometry
import pytest
import rclpy

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from speaker_node import SpeakerNode  # noqa: E402


@pytest.fixture
def speaker():
    rclpy.init(args=[])
    node = SpeakerNode()
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def test_wait_for_all_live_sources_once(speaker):
    speaker.play = Mock(return_value=(True, 'ok'))
    msg = Odometry()
    msg.pose.pose.orientation.w = 1.0
    speaker.observe('odom/raw', msg)
    speaker.observe('odom/laser', msg)
    speaker.check_ready()
    speaker.play.assert_not_called()
    speaker.last_valid['odom/raw'] -= 2
    speaker.observe('vins/odometry', msg)
    speaker.check_ready()
    speaker.play.assert_not_called()
    msg.pose.pose.position.x = float('nan')
    speaker.observe('odom/raw', msg)
    speaker.check_ready()
    speaker.play.assert_not_called()
    msg.pose.pose.position.x = 0.0
    speaker.observe('odom/raw', msg)
    speaker.check_ready()
    speaker.check_ready()
    speaker.play.assert_called_once()
    assert speaker.timer.is_canceled()


def test_playback_failure_is_bounded(speaker):
    msg = Odometry()
    msg.pose.pose.orientation.w = 1.0
    for topic in ('vins/odometry', 'odom/laser', 'odom/raw'):
        speaker.observe(topic, msg)
    with patch('speaker_node.subprocess.run', side_effect=OSError('no device')) as run:
        for _ in range(4):
            speaker.check_ready()
        assert run.call_count == 3
        assert speaker.timer.is_canceled()
        assert not speaker.replay(None, SimpleNamespace()).success
