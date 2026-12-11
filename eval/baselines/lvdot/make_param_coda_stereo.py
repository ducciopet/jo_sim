#!/usr/bin/env python3
"""LV-DOT parameter file for a CODa window whose RGB-D is the stereo-derived one (make_input_lvdot_stereo.py): same as make_param_coda.py (ZED) except that the camera
is the rectified left stereo camera cam0 (1224x1024, intrinsics from its projection matrix) and base_link -> camera = base_link <- os1 (ground fit) composed with the
inverse of R0 * E(os1 -> cam0) (the rectified frame). Every detection threshold keeps the value of the lab runs (= upstream).
usage: make_param_coda_stereo.py <window dir> <CODa root> <out.yaml>"""
import json
import re
import sys

import numpy as np
import yaml

win, root, out = sys.argv[1:4]
src = open(__file__.replace('make_param_coda_stereo.py', 'detector_param_jo.yaml')).read()
side = json.load(open(f'{win}_gt.json'))
T_bv, seq = np.array(side['T_base_velodyne']), side['seq']
cal = f'{root}/calibrations/{seq}'
E0 = np.array(yaml.safe_load(open(f'{cal}/calib_os1_to_cam0.yaml'))['extrinsic_matrix']['data']).reshape(4, 4)
i0 = yaml.safe_load(open(f'{cal}/calib_cam0_intrinsics.yaml'))
R0 = np.eye(4); R0[:3, :3] = np.array(i0['rectification_matrix']['data']).reshape(3, 3)
P = np.array(i0['projection_matrix']['data']).reshape(3, 4)
T_bc = T_bv @ np.linalg.inv(R0 @ E0)


def mat(name, T, note):
    rows = [', '.join(f'{v:.6f}' for v in r) for r in T]
    pad = ' ' * (len(name) + 3)
    return f'{name}: [{rows[0]},   # CODa: {note}\n' + ',\n'.join(pad + r for r in rows[1:]) + ']'


def sub(pattern, repl):
    global src
    src, n = re.subn(pattern, repl, src, flags=re.S | re.M)
    assert n == 1, pattern


import os
OS = float(os.environ.get('LVDOT_OUT_SCALE', '1.0'))   # input-side image scale (see make_input_lvdot_stereo.py): intrinsics and image size scaled the same way
W_O, H_O = (round(i0['image_width'] * OS), round(i0['image_height'] * OS))
intr = f'[{P[0, 0] * W_O / i0["image_width"]}, {P[1, 1] * H_O / i0["image_height"]}, {P[0, 2] * W_O / i0["image_width"]}, {P[1, 2] * H_O / i0["image_height"]}]'
sub(r'^depth_intrinsics:.*?$', f'depth_intrinsics: {intr} # CODa: rectified left stereo camera cam0 (stereo depth aligned to it)')
sub(r'^color_intrinsics:.*?$', f'color_intrinsics: {intr} # CODa: rectified left stereo camera cam0')
sub(r'^image_cols:.*?$', f"image_cols: {W_O} # CODa")
sub(r'^image_rows:.*?$', f"image_rows: {H_O} # CODa")
sub(r'^body_to_camera_depth:.*?\]', mat('body_to_camera_depth', T_bc, 'base_link -> rectified cam0 (ground fit + R0*calib_os1_to_cam0)'))
sub(r'^body_to_camera_color:.*?\]', mat('body_to_camera_color', T_bc, 'same frame as the depth'))
sub(r'^body_to_lidar:.*?\]', mat('body_to_lidar', T_bv, 'base_link -> os1 (ground fit)'))
sub(r'^ground_height:.*?$', 'ground_height: 0.2 # CODa: LV-DOT default (odom origin = base_link on the ground)')
sub(r'^roof_height:.*?$', 'roof_height: 2.0 # CODa: LV-DOT default')
sub(r'^# LV-DOT detector_param.yaml.*?$', '# LV-DOT detector_param.yaml with only the sensor I/O adapted (JO lab robot, then CODa stereo-derived RGB-D: lines marked CODa).')
open(out, 'w').write(src)
