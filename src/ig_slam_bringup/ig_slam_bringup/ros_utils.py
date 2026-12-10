"""Shared ROS 2 node helpers for Information Gain SLAM."""

import sys
from typing import Optional

from rclpy.parameter import Parameter


def default_sim_time_overrides() -> Optional[list]:
    """Default use_sim_time to True for standalone runs without launch/CLI overrides."""
    has_override = any(arg == '--params-file' or 'use_sim_time' in arg for arg in sys.argv)
    return None if has_override else [Parameter('use_sim_time', Parameter.Type.BOOL, True)]
