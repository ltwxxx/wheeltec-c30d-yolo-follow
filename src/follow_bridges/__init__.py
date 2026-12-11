"""Expose the canonical ROS package to the flat source application."""
from pathlib import Path

_package = Path(__file__).resolve().parents[2] / "ros2_ws/src/follow_bridges/follow_bridges"
if _package.is_dir():
    __path__.append(str(_package))
