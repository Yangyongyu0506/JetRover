"""Regression checks for live map edits and packaged launch paths."""

from pathlib import Path
import tempfile
import unittest

from ugv_nav.maps import map_root, map_state, map_with_origin, map_yaml


class MapPathsTest(unittest.TestCase):
    """Exercise source, merged, isolated, and standalone layouts."""

    def setUp(self):
        """Prepare an editable map independent of the user's map cache."""
        root = tempfile.TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.ws = Path(root.name)
        self.share = self.ws / 'install' / 'ugv_nav' / 'share' / 'ugv_nav'
        self.source = self.ws / 'src' / 'ugv_nav'
        self.home = self.source / 'map' / 'home'
        self.home.mkdir(parents=True)
        (self.source / 'package.xml').touch()
        (self.home / 'map.pgm').write_bytes(b'P5\n1 1\n255\n\xff')
        (self.home / 'map.yaml').write_text('image: map.pgm\norigin: [0, 0, 0]\n')

    def test_source_wins(self):
        """Use the same source map after editors atomically replace its image."""
        for share in (self.share, self.ws / 'install/share/ugv_nav', self.source):
            self.assertEqual(map_yaml(share, 'home'), self.home / 'map.yaml')

    def test_portable(self):
        """Resolve the package share without a source workspace."""
        self.assertEqual(map_root(self.ws / 'share/ugv_nav'), self.ws / 'share/ugv_nav/map')

    def test_missing_or_empty(self):
        """Fail before starting Nav2 without a readable map pair."""
        with self.assertRaises(FileNotFoundError):
            map_yaml(self.share, 'kitchen')
        (self.home / 'map.pgm').write_bytes(b'')
        with self.assertRaises(FileNotFoundError):
            map_yaml(self.share, 'home')

    def test_no_paths(self):
        """Reject hidden backups, absolute paths, and traversal."""
        for name in ('', '..', '.mapedit_backup', '/tmp', '../home', 'home/old'):
            with self.assertRaises(ValueError):
                map_yaml(self.share, name)

    def test_require_local_image(self):
        """Catch metadata pointing at another map or a stale export."""
        (self.home / 'map.yaml').write_text('image: ../old/map.pgm\n')
        with self.assertRaises(ValueError):
            map_yaml(self.share, 'home')
        (self.home / 'map.yaml').write_text('image: ./map.pgm\norigin: [0, 0, 0]\n')
        self.assertEqual(map_yaml(self.share, 'home'), self.home / 'map.yaml')

    def test_grid_origin(self):
        """Keep translation and yaw from each selected map, including negative values."""
        metadata = self.home / 'map.yaml'
        metadata.write_text('image: map.pgm\norigin: [-2.125, 3, -0.34]\n')
        self.assertEqual(map_with_origin(self.share, 'home'), (metadata, (-2.125, 3., -.34)))

    def test_bad_grid_origin(self):
        """Reject missing, malformed and nonfinite maps before publishing any TF."""
        for origin in ('null', '123', '[1, 2]', '[0, 0, .nan]', '[.inf, 0, 0]',
                       '[0, false, 0]', '[0, 0, invalid]', '[0, 0, 0, 0]'):
            with self.subTest(origin=origin), self.assertRaisesRegex(ValueError, 'origin'):
                (self.home / 'map.yaml').write_text(f'image: map.pgm\norigin: {origin}\n')
                map_with_origin(self.share, 'home')

    def test_frozen_state(self):
        """Require the adjacent, nonempty state only for Cartographer."""
        metadata = map_yaml(self.share, 'home')
        state = self.home / 'map.pbstream'
        with self.assertRaises(FileNotFoundError):
            map_state(metadata)
        state.touch()
        with self.assertRaises(FileNotFoundError):
            map_state(metadata)
        state.write_bytes(b'state')
        self.assertEqual(map_state(metadata), state)
