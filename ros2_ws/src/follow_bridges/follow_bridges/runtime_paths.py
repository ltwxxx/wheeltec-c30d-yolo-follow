"""Resolve application resources in a ROS install or source checkout."""
import os
from pathlib import Path

try:
    from ament_index_python.packages import get_package_share_directory
except ModuleNotFoundError:
    get_package_share_directory = None


def resource_root():
    override = os.environ.get("WHEELTEC_FOLLOW_RESOURCE_ROOT")
    if override:
        return Path(override)
    package_root = Path(__file__).resolve().parent.parent
    if (package_root / "follow_settings.json").is_file():
        return package_root
    try:
        return Path(get_package_share_directory("follow_bridges")) / "resources"
    except Exception:
        for source_root in (package_root, package_root.parent):
            if (source_root / "config" / "follow_settings.json").is_file():
                return source_root
        raise RuntimeError("无法定位 follow_bridges 资源目录")


def config_path(name):
    override = os.environ.get("WHEELTEC_FOLLOW_CONFIG")
    if override:
        return Path(override)
    root = resource_root()
    installed = root / "config" / name
    return installed if installed.is_file() else root / name
