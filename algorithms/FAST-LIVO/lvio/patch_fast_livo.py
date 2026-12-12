#!/usr/bin/env python3
"""LVIO benchmark patch to FAST-LIVO (v1), applied in the Dockerfile before the build (see ../NOTES.md).

TUM trajectory output (pose_output_en, src/laserMapping.cpp). Upstream (commit dcebf84) writes the CAMERA pose
T_cam_world (world -> camera) to Log/camera_pose.txt, stamped with the scan START (lidar_beg_time), right after
the LIO update, whose state is at the scan END. The patch writes the IMU pose in the world frame (state.rot_end,
state.pos_end: the filter state) stamped with lidar_end_time, to Log/trajectory_imu.txt: one pose per LIO
update, the same role as FAST-LIVO2's own TUM file. Nothing else changes.
Usage: patch_fast_livo.py <FAST-LIVO source dir>
"""
import re
import sys
from pathlib import Path

src = Path(sys.argv[1]) / 'src/laserMapping.cpp'
text = src.read_text()


def replace(lines, new):
    """Replace the consecutive source lines `lines` (compared without surrounding whitespace; upstream has
    trailing spaces) by `new`. Exactly one match is required."""
    global text
    pattern = r'[ \t]*' + r'[ \t]*\n[ \t]*'.join(re.escape(line) for line in lines) + r'[ \t]*(?=\n)'
    found = len(re.findall(pattern, text))
    assert found == 1, f'{src}: expected exactly one block of:\n' + '\n'.join(lines) + f'\n(found {found})'
    text = re.sub(pattern, lambda _: new, text, count=1)


replace(['fout_tum.open(DEBUG_FILE_DIR("camera_pose.txt"),ios::out);'],
        '    fout_tum.open(DEBUG_FILE_DIR("trajectory_imu.txt"),ios::out); // LVIO benchmark: was camera_pose.txt')
replace(['SE3 T_cam_world = lidar_selector->new_frame_->T_f_w_;',
         'Eigen::Vector3d t = T_cam_world.translation();',
         'Eigen::Quaterniond q(T_cam_world.rotation_matrix());',
         'fout_tum << std::fixed << std::setprecision(6)',
         '<< LidarMeasures.lidar_beg_time << " "'],
        '            // LVIO benchmark: IMU pose after the LIO update at the scan end (was T_cam_world at lidar_beg_time)\n'
        '            Eigen::Vector3d t = state.pos_end;\n'
        '            Eigen::Quaterniond q(state.rot_end);\n'
        '            fout_tum << std::fixed << std::setprecision(9)\n'
        '                    << lidar_end_time << " "')
src.write_text(text)
print('patched', src)
