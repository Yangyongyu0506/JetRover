"""Localize the Rover on a static grid with AMCL and navigate via Nav2."""

from ugv_nav.stack import include_nav2, rover_navigation


def amcl(metadata, args):
    """Start the map server and AMCL together under their lifecycle manager."""
    return [include_nav2('localization_launch.py', dict(args, map=str(metadata)))]


def generate_launch_description():
    """Wait for a map-frame /initialpose before navigating."""
    return rover_navigation(amcl)
