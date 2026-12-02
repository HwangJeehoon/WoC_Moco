"""Joint acceleration scales of predictsim_mtp (commit 302f006) for the 19
gait2354 coordinates.

Reproduces utilities.getIK (deg -> rad except pelvis translations, 4th-order
zero-lag Butterworth 6 Hz: butter(2, w) + filtfilt padtype='odd', padlen=6)
and bounds.getBoundsAcceleration (cubic InterpolatedUnivariateSpline second
derivative at the IK samples; left/right share ub/lb; r = |ub - lb|,
ub += 3r, lb -= 3r; scale = max(|ub|, |lb|)) on the reference IK file
OpenSimModel/templates/IK/IK_average_walking_HGC_mtp.mot.

The values are copied into src/moco_WoC/moco_WoC_gaitObjective.m
(spec, accelerationScales). Usage:
    python compute_predictsim_accel_scales.py <IK_average_walking_HGC_mtp.mot>
"""
import sys

import numpy as np
import scipy.interpolate as interpolate
from scipy import signal

COORDINATES = [
    'pelvis_tilt', 'pelvis_list', 'pelvis_rotation',
    'pelvis_tx', 'pelvis_ty', 'pelvis_tz',
    'hip_flexion_l', 'hip_adduction_l', 'hip_rotation_l',
    'hip_flexion_r', 'hip_adduction_r', 'hip_rotation_r',
    'knee_angle_l', 'knee_angle_r', 'ankle_angle_l', 'ankle_angle_r',
    'lumbar_extension', 'lumbar_bending', 'lumbar_rotation']


def read_ik(path):
    with open(path) as f:
        lines = f.read().splitlines()
    start = next(i for i, line in enumerate(lines) if 'endheader' in line)
    labels = lines[start + 1].split()
    data = np.array([[float(v) for v in line.split()]
                     for line in lines[start + 2:] if line.strip()])
    return labels, data


def main(path):
    labels, data = read_ik(path)
    time = data[:, labels.index('time')]
    qs = np.column_stack([
        data[:, labels.index(c)] * (1 if c in ('pelvis_tx', 'pelvis_ty', 'pelvis_tz')
                                    else np.pi / 180) for c in COORDINATES])
    fs = 1 / np.mean(np.diff(time))
    b, a = signal.butter(4 / 2, 6 / (fs / 2), 'low')
    qs = signal.filtfilt(b, a, qs, axis=0, padtype='odd',
                         padlen=3 * (max(len(b), len(a)) - 1))
    qdd = {c: interpolate.InterpolatedUnivariateSpline(time, qs[:, k], k=3)
           .derivative(n=2)(time) for k, c in enumerate(COORDINATES)}
    print('%d samples, %.6f-%.6f s, fs %.4f Hz' % (len(time), time[0], time[-1], fs))
    for c in COORDINATES:
        if c.endswith(('_l', '_r')):
            pair = [qdd[c[:-1] + 'l'], qdd[c[:-1] + 'r']]
            ub, lb = max(map(np.max, pair)), min(map(np.min, pair))
        else:
            ub, lb = np.max(qdd[c]), np.min(qdd[c])
        r = abs(ub - lb)
        ub, lb = ub + 3 * r, lb - 3 * r
        print("    '%s', %.10g" % (c, max(abs(ub), abs(lb))))


if __name__ == '__main__':
    main(sys.argv[1])
