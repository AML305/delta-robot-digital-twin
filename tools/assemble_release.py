#!/usr/bin/env python3
"""Copy the large/binary release files from the original project folder.

The text sources of this repository are already in place. This script adds
the files that are too large or binary to curate by hand (data CSVs, STEP/STL
CAD, STM32 HAL drivers, figures, pretrained model). It only READS the source
folder and only WRITES inside --dest. Nothing is deleted or renamed in place.

Usage (dry run first, then copy):
    python tools/assemble_release.py --src "E:/.../60. Delta robot" --dest . --dry-run
    python tools/assemble_release.py --src "E:/.../60. Delta robot" --dest .

--src  : the original folder that contains "1. Data" and the group folder.
--dest : the root of this repository (the folder that holds README.md).
Add --with-large to also copy the 168 MB full SolidWorks archive.
Add --with-videos to also copy the three test videos (about 604 MB).
Both go to release_assets/ (not tracked by git), for a GitHub Release or Zenodo.
"""
import argparse
import glob
import hashlib
import os
import shutil
import sys

PKG = '1. Data/Delta_Robot_matlab+ros2+stm32/Code matlab/RobotDelta_FINAL_20261003/RobotDelta_FINAL_20261003'
STM = '1. Data/Delta_Robot_matlab+ros2+stm32/code_STM/codeTest'
WS = '1. Data/Delta_Robot_Package/Delta_Robot_Package/Delta_Robot_Package/delta_ws'
GRP = '1. Nhóm Tiến Quyến Thủy'

# (source glob relative to --src, destination folder relative to --dest, rename or None)
COPY = [
    # Real-robot cycle data used in the paper (snapshot 2026-10-03 package, CSVs logged 09-15 Oct 2026)
    (PKG + '/SIMULINK/AI_CSV_Data/Valid/Cycle_*.csv', 'data/real_robot/valid', None),
    (PKG + '/SIMULINK/AI_CSV_Data/Rejected/Cycle_*.csv', 'data/real_robot/rejected', None),
    (PKG + '/SIMULINK/AI_CSV_Data/Valid/AI_TEST_PREDICTIONS.csv', 'results/ai_csv_models', None),
    # Pretrained TCN error model (training run 2026-10-03, 10 cycles)
    (PKG + '/AI_Error_Model.mat', 'models', 'AI_Error_Model_TCN_20261003.mat'),
    # Training figures
    (PKG + '/AI_CONTINUOUS_RESULTS/Train_20261003_094248/*.png', 'results/ai_tcn/Train_20261003_094248', None),
    (PKG + '/AI_CONTINUOUS_RESULTS/Train_20261007_095839/*.png', 'results/ai_tcn/Train_20261007_095839', None),
    (PKG + '/REFERENCE_PIPELINES/OFFLINE_AI_V2/AI_RESULTS/*.png', 'results/offline_ai_v2', None),
    # Simscape CAD geometry (must sit next to the Simulink model)
    (PKG + '/SIMULINK/*.STEP', 'matlab/SIMULINK', None),
    # Offline helix model used by matlab/main.m
    ('1. Data/run_results/DeltaRobot_Simscape_Helix.slx', 'matlab/run_results', None),
    # Simscape helix results shown in the paper
    ('1. Data/run_results/helix_center_tracking.csv', 'results/simscape_helix', None),
    ('1. Data/run_results/helix_3d_tracking.png', 'results/simscape_helix', None),
    ('1. Data/run_results/helix_xyz_vs_time.png', 'results/simscape_helix', None),
    ('1. Data/run_results/verification_joint_tracking.png', 'results/simscape_helix', None),
    # ROS 2 meshes
    (WS + '/src/delta_description/meshes/*.STL', 'ros2_ws/src/delta_description/meshes', None),
    # STM32 HAL/CMSIS drivers (STMicroelectronics, BSD-3-Clause / Apache-2.0, see their LICENSE.txt)
    (STM + '/Drivers/**/*', 'firmware/stm32/Drivers', 'TREE'),
    (PKG + '/STM32/STM32_FINAL_R2_STABLE_100HZ/STM32_FINAL_R2_STABLE_100HZ/main_R1_to_R2.diff', 'firmware/stm32/docs', None),  # noqa: E501
    # Hardware
    (GRP + '/8_Bản vẽ 3D/2_Mạch điều khiển/PCB_DELTA.step', 'hardware/pcb/3d', None),
    (GRP + '/7_Bản vẽ 2D/File_Giacong1(cắt laser).PDF', 'hardware/mechanical/drawings_2d', 'laser_cut_parts.pdf'),
    (GRP + '/7_Bản vẽ 2D/Giacongthanhbidong.PDF', 'hardware/mechanical/drawings_2d', 'machined_rods.pdf'),
    (GRP + '/7_Bản vẽ 2D/file_Giacong(chấn).PDF', 'hardware/mechanical/drawings_2d', 'sheet_metal_bending.pdf'),
    (GRP + '/7_Bản vẽ 2D/xuất bản vẽ đồ án.PDF', 'hardware/mechanical/drawings_2d', 'assembly_drawings.pdf'),
]
LARGE = [
    (GRP + '/8_Bản vẽ 3D/1_Robot/FULL ROBOT DELTA.rar', 'release_assets', 'robot_delta_solidworks_full.rar'),
]
# Test videos recorded on 16 July 2026 (before firmware R2); see docs/VIDEOS.md
VIDEOS = [
    (GRP + '/5_Video/Pick & place.mp4', 'release_assets/videos', 'delta_pick_and_place.mp4'),
    (GRP + '/5_Video/Điều khiển robot bằng phần mềm.mp4', 'release_assets/videos', 'delta_software_control.mp4'),
    (GRP + '/5_Video/kiểm tra sai số trục Z.mp4', 'release_assets/videos', 'delta_z_axis_error_test.mp4'),
]


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--src', required=True)
    ap.add_argument('--dest', required=True)
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--with-large', action='store_true')
    ap.add_argument('--with-videos', action='store_true')
    a = ap.parse_args()
    src, dest = os.path.abspath(a.src), os.path.abspath(a.dest)
    if os.path.commonpath([src, dest]) == src and not a.dry_run:
        print('Refusing: --dest is inside --src. Put the release outside the original folder.')
        return 2
    plan = COPY + (LARGE if a.with_large else []) + (VIDEOS if a.with_videos else [])
    missing, n, total = 0, 0, 0
    rows = []
    for pattern, dst_dir, rename in plan:
        if rename == 'TREE':
            base = os.path.join(src, pattern.split('/**')[0])
            files = [p for p in glob.glob(os.path.join(src, pattern), recursive=True) if os.path.isfile(p)]
        else:
            base = None
            files = sorted(glob.glob(os.path.join(src, pattern)))
        if not files:
            print('MISSING  ', pattern)
            missing += 1
            continue
        for f in files:
            if base:
                rel = os.path.relpath(f, base)
                out = os.path.join(dest, dst_dir, rel)
            else:
                out = os.path.join(dest, dst_dir, rename or os.path.basename(f))
            size = os.path.getsize(f)
            n += 1
            total += size
            if not a.dry_run:
                os.makedirs(os.path.dirname(out), exist_ok=True)
                shutil.copy2(f, out)
                rows.append((os.path.relpath(out, dest).replace(os.sep, '/'), size, sha256(out)))
    print(f'{n} files, {total/1e6:.1f} MB, {missing} missing patterns' + (' (dry run)' if a.dry_run else ''))
    if rows:
        with open(os.path.join(dest, 'release_assets_SHA256SUMS.txt'), 'w', encoding='utf-8') as fh:
            for p, s, h in sorted(rows):
                fh.write(f'{h}  {p}\n')
    return 1 if missing else 0


if __name__ == '__main__':
    sys.exit(main())
