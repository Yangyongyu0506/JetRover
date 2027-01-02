"""Resolve a named private map in a JetRover workspace or standalone install."""

import math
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


def map_with_origin(share, name):
    """Resolve the Nav2 image and its grid origin in map coordinates."""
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
    origin = data.get('origin')
    try:
        if (not isinstance(origin, list) or len(origin) != 3 or
                any(isinstance(v, bool) for v in origin)):
            raise ValueError
        pose = tuple(float(v) for v in origin)
        if not all(map(math.isfinite, pose)):
            raise ValueError
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f'{metadata} requires a finite origin [x, y, yaw]') from exc
    return metadata, pose


def map_yaml(share, name):
    """Return the validated metadata path for the selected map."""
    return map_with_origin(share, name)[0]


def map_state(metadata):
    """Require a matching Cartographer state only for pure localization."""
    state = metadata.with_name('map.pbstream')
    if not state.is_file() or not state.stat().st_size:
        raise FileNotFoundError(f'Missing or empty Cartographer state: {state}')
    return state
