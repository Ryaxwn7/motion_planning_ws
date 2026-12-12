#!/usr/bin/env python3
"""Regressions for segmented mocap-only marker offset fitting and saving."""
import copy
import json
import math
from pathlib import Path
import tempfile
import unittest
import numpy as np
from mocap_calibration_core import rotation_rpy
from mocap_marker_fit import rotation_segments, fit_marker_offset
from mocap_calibration import apply_marker_fit


def make_turn(sign=1, start=100., center=(0., 0.), offset=(-.065, .002, .2), mounting_yaw=25., angle=360.):
    t = np.arange(0, 16., .05)
    theta = sign*np.radians(angle)*np.clip((t-2)/12., 0, 1)
    rows = []
    for now, yaw in zip(t, theta):
        r = rotation_rpy([0, 0, np.degrees(yaw)])
        p = np.r_[center, 0.]+r@np.asarray(offset)
        q_yaw = yaw+math.radians(mounting_yaw)
        rows.append([start+now, start+now, *p, 0, 0, math.sin(q_yaw/2), math.cos(q_yaw/2)])
    w = np.where((t >= 2)&(t < 14), sign*.5, 0.)
    commands = np.column_stack([start+t, np.zeros((len(t), 2)), w])
    config = {'robot_id': 1, 'mocap_topic': '/test/pose', 'world_z_up_confirmed': True,
              'base_to_marker_xyz_m': [.5, .5, offset[2]], 'base_to_marker_rpy_deg': [0, 0, mounting_yaw]}
    segments, rejected = rotation_segments(rows, commands, 'test%d' % sign)
    return segments, rejected, config, np.array(rows), commands


class MarkerFitTest(unittest.TestCase):
    def inputs(self):
        pos, _, c, _, _ = make_turn()
        neg, _, _, _, _ = make_turn(-1, 130., center=(1., 2.))
        return pos+neg, c

    def test_correct_offset_with_distinct_centers_and_mounting_yaw(self):
        segments, config = self.inputs()
        result = fit_marker_offset(segments, config)
        self.assertTrue(result['valid_for_apply'], result['problems'])
        np.testing.assert_allclose(result['candidate_xyz_m'], [-.065, .002, .2], atol=1e-9)
        self.assertFalse(result['z_fitted'])
        self.assertLess(result['rms_m'], 1e-8)

    def test_pure_translation_is_never_used_as_origin_truth(self):
        _, _, config, rows, cmd = make_turn()
        cmd[:, 1], cmd[:, 3] = .1, 0.
        segments, _ = rotation_segments(rows, cmd, 'translation')
        result = fit_marker_offset(segments, config)
        self.assertFalse(result['valid_for_apply'])
        self.assertIsNone(result['candidate_xyz_m'])

    def test_single_direction_cannot_be_saved(self):
        segments, _, config, _, _ = make_turn()
        result = fit_marker_offset(segments, config)
        self.assertFalse(result['valid_for_apply'])
        self.assertIsNotNone(result['candidate_xyz_m'])

    def test_too_little_rotation_rejected(self):
        segments, _, config, _, _ = make_turn(angle=50.)
        result = fit_marker_offset(segments, config)
        self.assertFalse(result['valid_for_apply'])
        self.assertTrue(result['rejected_segments'])

    def test_inconsistent_installations_rejected(self):
        pos, _, config, _, _ = make_turn(offset=(-.065, .002, .2))
        neg, _, _, _, _ = make_turn(-1, 130., offset=(-.17, .002, .2))
        result = fit_marker_offset(pos+neg, config)
        self.assertFalse(result['valid_for_apply'])
        self.assertGreater(result['individual_offset_spread_max_m'], .02)

    def test_drifting_center_rejected(self):
        segments, config = self.inputs()
        segments[0]['rows'][:, 2] += np.linspace(0, 1., len(segments[0]['rows']))
        result = fit_marker_offset(segments, config)
        self.assertFalse(result['valid_for_apply'])
        self.assertTrue(result['rejected_segments'])

    def test_small_sparse_outliers_do_not_move_origin(self):
        segments, config = self.inputs()
        segments[0]['rows'][::80, 2] += .04
        result = fit_marker_offset(segments, config)
        self.assertTrue(result['valid_for_apply'], result['problems'])
        np.testing.assert_allclose(result['candidate_xyz_m'][:2], [-.065, .002], atol=.001)

    def test_bad_timestamps_or_command_holes_rejected(self):
        _, _, config, rows, cmd = make_turn()
        rows[100, 0] = rows[99, 0]
        segments, rejected = rotation_segments(rows, cmd, 'bad_stamp')
        self.assertFalse(segments)
        self.assertTrue(rejected)
        _, _, _, rows, cmd = make_turn()
        cmd = cmd[::20]
        segments, rejected = rotation_segments(rows, cmd, 'command_dropout')
        self.assertFalse(segments)

    def test_apply_backs_up_and_preserves_unrelated_config(self):
        segments, config = self.inputs()
        result = fit_marker_offset(segments, config)
        result['sources'] = [{'folder': '/test'}]
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'profile.json'
            config['unrelated'] = 'keep'
            path.write_text(json.dumps(config))
            before = path.read_bytes()
            updated = apply_marker_fit(path, config, result)
            self.assertEqual(updated['unrelated'], 'keep')
            self.assertEqual(updated['base_to_marker_xyz_m'][2], .2)
            backups = list(Path(tmp).glob('*.before_marker_fit_*'))
            self.assertEqual(len(backups), 1)
            self.assertEqual(backups[0].read_bytes(), before)
            invalid = dict(result, valid_for_apply=False)
            with self.assertRaises(ValueError):apply_marker_fit(path, config, invalid)


if __name__ == '__main__':
    unittest.main()
