#!/usr/bin/env python3
"""Static release check (no MATLAB, no ROS, no robot). Run from the repo root:

    python tools/verify_release.py            # source tree only
    python tools/verify_release.py --assets   # also require files added by assemble_release.py
"""
import argparse
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
fails = []


def check(name, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + name + (f'  ({detail})' if detail and not ok else ''))
    if not ok:
        fails.append(name)


def read(rel):
    with open(os.path.join(ROOT, rel), encoding='utf-8', errors='replace') as f:
        return f.read()


REQUIRED = [
    'README.md', 'LICENSE', 'CITATION.cff', 'CHANGELOG.md',
    'firmware/stm32/Core/Src/main.c', 'firmware/stm32/Core/Inc/main.h',
    'firmware/stm32/Core/Inc/delta_kinematics.h', 'firmware/stm32/codeTest.ioc',
    'firmware/stm32/MDK-ARM/codeTest.uvprojx',
    'ros2_ws/src/delta_msgs/msg/DigitalTwinState.msg',
    'ros2_ws/src/delta_bridge/delta_bridge/encoder_uart_node.py',
    'matlab/SETUP_PROJECT.m', 'matlab/VERIFY_GEOMETRY_SYNC.m',
    'matlab/MATLAB/Delta_Forward_Kinematics.m', 'matlab/MATLAB/Delta_Inverse_Kinematics.m',
    'matlab/SIMULINK/banDiChuyen_ROS_FINAL01_10_26_AI_CONTINUOUS_CYCLE.slx',
    'matlab/SIMULINK/banDiChuyen_tichhop1_smiData.mat',
    'hardware/pcb/kicad/PCB_DELTA2.kicad_pro',
]
ASSETS = {
    'data/real_robot/valid': ('.csv', 29), 'data/real_robot/rejected': ('.csv', 18),
    'matlab/SIMULINK': ('.STEP', 6), 'ros2_ws/src/delta_description/meshes': ('.STL', 11),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--assets', action='store_true')
    a = ap.parse_args()

    for r in REQUIRED:
        check('exists ' + r, os.path.isfile(os.path.join(ROOT, r)))

    # Geometry must agree across MATLAB, STM32 and ROS 2.
    fk = read('matlab/MATLAB/Delta_Forward_Kinematics.m')
    ws = read('matlab/MATLAB/workspace_robotdelta.m')
    hdr = read('firmware/stm32/Core/Inc/delta_kinematics.h')
    py = read('ros2_ws/src/delta_digital_twin/delta_digital_twin/kinematics.py')
    for label, pat_m, pat_c, pat_p in [
        ('R_base 94.0', r'Wb\s*=\s*94\b', r'#define R_BASE 94\.0f', r'Wb: float = 94\.0'),
        ('R_end 37.5', r'Up\s*=\s*37\.5', r'#define R_END 37\.5f', r'Up: float = 37\.5'),
        ('L1 180.28', r'\bL\s*=\s*180\.28', r'#define L1 180\.28f', r'L: float = 180\.28'),
        ('L2 382.0', r'\bl\s*=\s*382\b', r'#define L2 382\.0f', r'lower_length: float = 382\.0'),
    ]:
        check('geometry ' + label, bool(re.search(pat_m, fk) and re.search(pat_m, ws)
                                        and re.search(pat_c, hdr) and re.search(pat_p, py)))

    # UART baud must agree: firmware, protocol doc, ROS 2 bridge.
    main_c = read('firmware/stm32/Core/Src/main.c')
    proto = read('firmware/stm32/Core/Inc/trajectory_protocol.h')
    bridge = read('ros2_ws/src/delta_bridge/delta_bridge/encoder_uart_node.py')
    check('UART 460800 firmware', 'huart1.Init.BaudRate = 460800' in main_c)
    check('UART 460800 protocol doc', '460800 / 8N1' in proto and '115200' not in proto)
    check('UART 460800 bridge', "declare_parameter('baudrate', 460800)" in bridge)

    # No machine-specific absolute paths or build/cache junk in tracked text.
    bad_path = re.compile(
        r"(['\"])[A-Za-z]:\\\\(?!Program Files)|/mnt/[cdg]/|Dropbox[\\/]|0\. Phenikaa Uni")
    junk_ext = ('.slxc', '.asv', '.pyc', '.o', '.axf', '.crf', '.d', '.lst', '.map', '.htm')
    for dp, dn, fn in os.walk(ROOT):
        dn[:] = [d for d in dn if d not in ('.git', 'Drivers', 'slprj', '__pycache__')]
        for f in fn:
            p = os.path.join(dp, f)
            rel = os.path.relpath(p, ROOT).replace(os.sep, '/')
            if f.endswith(junk_ext) or ' - Copy' in f or f.startswith('~$') or 'uvguix' in f:
                check('no junk ' + rel, False)
            if f.endswith(('.m', '.py', '.sh', '.md', '.xml', '.yaml', '.launch', '.txt', '.c', '.h')) \
                    and not rel.startswith('tools/'):
                txt = read(rel)
                m = bad_path.search(txt)
                if m:
                    check('no absolute path in ' + rel, False, m.group(0))

    if a.assets:
        for d, (ext, n) in ASSETS.items():
            path = os.path.join(ROOT, d)
            cnt = len([f for f in os.listdir(path) if f.endswith(ext)]
                      ) if os.path.isdir(path) else 0
            check(f'asset {d} has {n} {ext}', cnt == n, f'found {cnt}')
        check('asset STM32 HAL drivers', os.path.isfile(os.path.join(
            ROOT, 'firmware/stm32/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c')))

    print('\nRESULT:', 'PASS' if not fails else f'FAIL ({len(fails)})')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
