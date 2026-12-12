#!/usr/bin/env python3
"""LVIO benchmark patch to R2LIVE, applied in the Dockerfile before the build (see ../NOTES.md).

Lidar_offset_to_IMU (src/fast_lio/include/common_lib.h) is a compile-time constant (shipped: Livox Avia).
It becomes the value of the environment variable LVIO_LIDAR_OFFSET_TO_IMU ("x y z", the LiDAR origin
in the IMU frame, m), read once at start-up, so one image serves every dataset. Default: the Ouster
os_sensor origin in os_imu (COCO). The same patch as ../../r3live/lvio/patch_r3live.py (r3live inherited
this constant from R2LIVE).
Usage: patch_r2live.py <r2live package dir>
"""
import sys
from pathlib import Path

root = Path(sys.argv[1])

header = root / 'src/fast_lio/include/common_lib.h'
text = header.read_text()
prefix = 'static const Eigen::Vector3d Lidar_offset_to_IMU('
lines = [line for line in text.splitlines() if line.startswith(prefix)]
assert len(lines) == 1, f'{header}: expected one line starting with "{prefix}", found {len(lines)}'
new = '''#include <cstdio>
#include <cstdlib>
// LVIO benchmark: LiDAR origin in the IMU frame from LVIO_LIDAR_OFFSET_TO_IMU ("x y z"), default Ouster (COCO).
inline Eigen::Vector3d lvio_lidar_offset_to_imu()
{
    double x = -0.006253, y = 0.011775, z = -0.007645;
    const char *value = std::getenv("LVIO_LIDAR_OFFSET_TO_IMU");
    if (value && std::sscanf(value, "%lf %lf %lf", &x, &y, &z) != 3)
    {
        std::fprintf(stderr, "LVIO_LIDAR_OFFSET_TO_IMU must hold 3 numbers, got '%s'\\n", value);
        std::abort();
    }
    return Eigen::Vector3d(x, y, z);
}
static const Eigen::Vector3d Lidar_offset_to_IMU = lvio_lidar_offset_to_imu();'''
header.write_text(text.replace(lines[0], new, 1))
print('patched', header)
