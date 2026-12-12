#!/usr/bin/env python3
"""Synthetic regressions for truth transforms, scale fitting and quality gates."""
import copy
import math
import unittest
import numpy as np
from mocap_calibration_core import analyze, rotation_rpy, steady_execution


def quaternion(yaw):
    return [0., 0., math.sin(yaw/2), math.cos(yaw/2)]


def fixture(kind='x', wheel_factor=1.2, offset=(.2, .1, .3), marker_yaw=30.):
    t = np.arange(0., 14.01, .05)
    progress = np.clip((t-2.)/10., 0., 1.)
    x = progress if kind == 'x' else np.zeros_like(t)
    yaw = 2*math.pi*progress if kind == 'yaw' else np.zeros_like(t)
    rows, odom, imu = [], [], []
    vx, wz = np.gradient(x, .05), np.gradient(yaw, .05)
    for i, now in enumerate(t):
        r = rotation_rpy([0, 0, math.degrees(yaw[i])])
        marker = np.array([x[i], 0, 0])+r@np.array(offset)
        rows.append([now+100., now+100.01, *marker, *quaternion(yaw[i]+math.radians(marker_yaw))])
        odom.append([now+100., now+100.01, x[i]*wheel_factor, 0, yaw[i]*wheel_factor,
                     vx[i]*wheel_factor, 0, wz[i]*wheel_factor])
        imu.append([now+100., now+100.01, *quaternion(yaw[i]+.4), 0, 0, wz[i]+.01])
    config = {'base_to_marker_xyz_m': list(offset), 'base_to_marker_rpy_deg': [0, 0, marker_yaw],
              'base_to_imu_rpy_deg': [0, 0, 0], 'mocap_stamp_offset_s': 0,
              'world_z_up_confirmed': True, 'extrinsics_confirmed': True, 'time_alignment_confirmed': True}
    return {k: np.asarray(v) for k, v in [('mocap', rows), ('odom', odom), ('imu', imu)]}, config


class CalibrationTest(unittest.TestCase):
    def test_lever_arm_and_full_turn_unwrap(self):
        data, config = fixture('yaw')
        result, aligned = analyze(data, config, 'yaw_positive', {'odom_z_scale_positive': .71})
        self.assertTrue(result['valid_for_calibration'], result['problems'])
        self.assertAlmostEqual(result['mocap_delta']['yaw_deg'], 360., places=5)
        self.assertLess(np.max(np.linalg.norm(aligned[:, 1:3], axis=1)), 1e-10)
        self.assertAlmostEqual(result['proposals']['odom_z_scale_positive']['suggested'], .71/1.2, places=5)

    def test_existing_coefficient_is_not_applied_twice(self):
        data, config = fixture()
        result, _ = analyze(data, config, 'x_positive', {'odom_x_scale': .9})
        self.assertTrue(result['valid_for_calibration'], result['problems'])
        self.assertAlmostEqual(result['proposals']['odom_x_scale']['suggested'], .75, places=6)
        self.assertAlmostEqual(result['mocap_delta']['x_m'], 1., places=6)

    def test_negative_direction(self):
        data, config = fixture(offset=(0, 0, 0), marker_yaw=0)
        data['mocap'][:, 2] *= -1
        data['odom'][:, 2] *= -1
        data['odom'][:, 5] *= -1
        result, _ = analyze(data, config, 'x_negative', {'odom_x_scale': 1.})
        self.assertTrue(result['valid_for_calibration'], result['problems'])
        self.assertAlmostEqual(result['proposals']['odom_x_scale']['suggested'], 1/1.2)

    def test_offset_and_bad_clock_gate(self):
        data, config = fixture()
        data['mocap'][:, 0] -= .2
        config['mocap_stamp_offset_s'] = .2
        result, _ = analyze(data, config, 'x_positive', {'odom_x_scale': 1.})
        self.assertTrue(result['valid_for_calibration'], result['problems'])
        data['imu'][:, 0] -= 10
        result, _ = analyze(data, config, 'x_positive', {'odom_x_scale': 1.})
        self.assertFalse(result['valid_for_calibration'])
        self.assertFalse(result['proposals'])

    def test_dropout_duplicate_and_invalid_quaternion(self):
        for failure in ('gap', 'duplicate', 'quaternion'):
            data, config = fixture()
            if failure == 'gap': data['mocap'] = np.delete(data['mocap'], np.s_[30:40], axis=0)
            if failure == 'duplicate': data['odom'][30, 0] = data['odom'][29, 0]
            if failure == 'quaternion': data['mocap'][30, 5:9] = 0
            result, _ = analyze(data, config, 'x_positive', {'odom_x_scale': 1.})
            self.assertFalse(result['valid_for_calibration'], failure)
            self.assertFalse(result['proposals'])

    def test_unconfirmed_settings_prevent_proposal(self):
        for setting in ('world_z_up_confirmed', 'extrinsics_confirmed', 'time_alignment_confirmed'):
            data, config = fixture()
            config[setting] = False
            result, aligned = analyze(data, config, 'x_positive', {'odom_x_scale': 1.})
            self.assertIsNotNone(aligned)
            self.assertFalse(result['valid_for_calibration'])
            self.assertFalse(result['proposals'])

    def test_rotation_during_translation_rejected(self):
        data, config = fixture('yaw')
        result, _ = analyze(data, config, 'x_positive', {'odom_x_scale': 1.})
        self.assertFalse(result['valid_for_calibration'])
        self.assertFalse(result['proposals'])

    def test_static_bias(self):
        data, config = fixture('static')
        result, _ = analyze(data, config, 'static')
        self.assertTrue(result['valid_for_calibration'], result['problems'])
        self.assertAlmostEqual(result['imu_stationary']['body_gyro_z_bias_rad_s'], .01)
        self.assertAlmostEqual(result['imu_yaw_error_rmse_deg'], 0)

    def test_missing_old_scale_never_assumes_one(self):
        data, config = fixture()
        result, _ = analyze(data, config, 'x_positive', {})
        self.assertFalse(result['proposals'])
        self.assertTrue(result['warnings'])

    def test_constant_speed_execution_gain(self):
        t = np.arange(100., 114., .05)
        command = np.column_stack([t, np.full(len(t), .2), np.zeros((len(t), 2))])
        result = steady_execution(t, command, np.full(len(t), .15), 0)
        self.assertAlmostEqual(result['ground_over_command_gain'], .75)
        self.assertAlmostEqual(result['inverse_gain_diagnostic_only'], 4/3)
        command = command[::20]
        self.assertIsNone(steady_execution(t, command, np.full(len(t), .15), 0))


if __name__ == '__main__':
    unittest.main()
