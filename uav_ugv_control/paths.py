from pathlib import Path
from typing import Optional

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError

PACKAGE_NAME = 'uav_ugv_control'
DEFAULT_MODEL_NAME = 'ppo_random_obstacles_trajectory.zip'


def get_package_dir(package_name: str = PACKAGE_NAME) -> Path:
    """Return the package share directory via ament_index, with source-tree fallback."""
    try:
        return Path(get_package_share_directory(package_name))
    except PackageNotFoundError:
        if package_name == PACKAGE_NAME:
            return Path(__file__).resolve().parents[1]
        raise


def resolve_model_path(
    model_path: Optional[str] = None,
    model_name: str = DEFAULT_MODEL_NAME,
    package_name: str = PACKAGE_NAME,
) -> Path:
    """Resolve a model archive path from an explicit path or ament_index share/models."""
    if model_path:
        return Path(model_path).expanduser().resolve()
    return get_package_dir(package_name) / 'models' / model_name
