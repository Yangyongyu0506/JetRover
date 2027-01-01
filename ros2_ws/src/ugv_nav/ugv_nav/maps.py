"""Resolve a named private map in a JetRover workspace or standalone install."""

from pathlib import Path

import yaml


def map_root(share):
    """Prefer the editable tree, including for colcon builds without symlinks."""
    share = Path(share)
    for parent in share.parents:
        if parent.name == 'install':
            source = parent.parent / 'src' / 'ugv_nav'
            if (source / 'package.xml').is_file():
                return source / 'map'
            break
    return share / 'map'


def map_yaml(share, name):
    """Require a directory name and a matching, relocatable Nav2 image."""
    if not name or name.startswith('.') or '/' in name or '\\' in name:
        raise ValueError('map_name must be a single directory name under ugv_nav/map')
    folder = map_root(share) / name
    metadata = folder / 'map.yaml'
    image = folder / 'map.pgm'
    for path in (metadata, image):
        if not path.is_file() or not path.stat().st_size:
            raise FileNotFoundError(f'Missing or empty navigation map file: {path}')
    with metadata.open(encoding='utf-8') as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict) or data.get('image') not in ('map.pgm', './map.pgm'):
        raise ValueError(f'{metadata} must reference the adjacent map.pgm')
    return metadata


def map_state(metadata):
    """Require a matching Cartographer state only for pure localization."""
    state = metadata.with_name('map.pbstream')
    if not state.is_file() or not state.stat().st_size:
        raise FileNotFoundError(f'Missing or empty Cartographer state: {state}')
    return state
