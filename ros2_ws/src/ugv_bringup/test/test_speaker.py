"""Test the installed cues and ROS service callbacks without opening a sound card."""

from pathlib import Path
import sys
from unittest.mock import Mock, patch
import wave

from nav_msgs.msg import Odometry
import pytest
import rclpy
from std_srvs.srv import Trigger

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from announce_ready import OdometryReady, trigger, wait_navigation  # noqa: E402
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


def test_live_odometry():
    topics = ['/odom', '/odom/laser', '/vins/odometry']
    streams = OdometryReady(Mock(), topics)
    msg = Odometry()
    msg.pose.pose.orientation.w = 1.0
    for topic in topics[:2]:
        streams.observe(topic, msg)
    assert not streams.ready()
    streams.last_valid['/odom'] -= 2
    streams.observe(topics[2], msg)
    assert not streams.ready()
    streams.observe('/odom', msg)
    assert streams.ready()
    msg.pose.pose.position.x = float('nan')
    streams.observe('/odom', msg)
    assert not streams.ready()


def test_navigation_needs_both_managers():
    node = Mock()
    managers = [Mock(), Mock()]
    node.create_client.side_effect = managers
    replies = [Trigger.Response(success=s) for s in (False, True, False, True, True)]
    with patch('announce_ready.trigger', side_effect=replies) as call, \
            patch('announce_ready.rclpy.ok', side_effect=[True]*3 + [False]), \
            patch('announce_ready.time.sleep'):
        wait_navigation(node)
    assert [c.args[1] for c in node.create_client.call_args_list] == [
        '/lifecycle_manager_localization/is_active', '/lifecycle_manager_navigation/is_active']
    assert [c.args[1] for c in call.call_args_list] == [managers[i] for i in (0, 0, 1, 0, 1)]


def test_startup_and_services(speaker):
    with patch('speaker_node.subprocess.run', return_value=Mock(returncode=0)) as run:
        speaker.start()
        for name in ('odometry', 'navigation', 'play'):
            client = speaker.create_client(Trigger, '~/' + name)
            assert client.wait_for_service(timeout_sec=2)
            assert trigger(speaker, client, 3).success
        paths = [Path(c.args[0][-1]) for c in run.call_args_list]
        assert [p.name for p in paths] == [
            'radio_initialization.wav', 'odometry_initialization.wav',
            'navigation_initialization.wav', 'initialization.wav']
        for path in paths[:3]:
            with wave.open(str(path)) as audio:
                assert (audio.getnchannels(), audio.getsampwidth(), audio.getframerate()) == (
                    1, 2, 16000)
                assert 1 < audio.getnframes() / audio.getframerate() < 8
                assert any(audio.readframes(audio.getnframes()))


def test_playback_failure_and_mute(speaker):
    speaker.auto = False
    with patch('speaker_node.subprocess.run', side_effect=OSError('no device')) as run:
        speaker.start()
        run.assert_not_called()
        reply = speaker.play(speaker.prompts['radio'], Trigger.Request(), Trigger.Response())
        assert not reply.success and 'no device' in reply.message
        assert run.call_args.kwargs['timeout'] == 8
