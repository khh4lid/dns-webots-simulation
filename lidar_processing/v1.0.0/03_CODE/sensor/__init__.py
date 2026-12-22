"""Self-contained LiDAR processing for the DNS navigation stack.

Owner: hy (LiDAR processing, sensor validation, integration).

This package deliberately imports no code from ``dns`` or from Spencer's
``navigation.py``, so it can be reviewed and tested without Webots, without the
PPO repository and without a GPU. It implements the documented interface and
carries a version string so Khaled can pin exactly what was integrated.

See ``README.md`` and ``../docs/team/SENSOR_PROCESSING_HY.md``.
"""
from .lidar_processing import (
    LidarConfig,
    range_image_to_beams,
    pack_sectors,
    process_range_image,
    validate_sector_frame,
    spencer_parity,
    __version__,
)

__all__ = [
    "LidarConfig",
    "range_image_to_beams",
    "pack_sectors",
    "process_range_image",
    "validate_sector_frame",
    "spencer_parity",
    "__version__",
]
