"""The laptop's recording-only test never prepares or enables a robot."""
import sys
import unittest
from unittest.mock import Mock, patch
import numpy as np
from offline import local_act_test as replay
from offline.local_act_test import check_recording
from console import Console


class LocalInference(unittest.TestCase):
    def test_reference_optional_for_offline_replay(self):
        manifest = b'{"files":{"selftest/right_pull_100000_golden.npz":{"sha256":"digest"}}}'
        for requested in (False, True):
            with patch.object(replay, "EPISODES", {}), \
                    patch.object(replay.Path, "read_bytes", side_effect=[manifest, b"{}"]), \
                    patch.object(replay, "verify") as verify, \
                    patch.object(replay, "check_reference", return_value=[0.0]*4) as check, \
                    patch.object(sys, "path", sys.path.copy()), \
                    patch.dict(sys.modules, {"onnxruntime": Mock()}):
                report = replay.run(60, check_golden=True) if requested else replay.run(60)
                self.assertEqual(check.call_count, int(requested))
                self.assertEqual(any(c.args[1] == "digest" for c in verify.call_args_list), requested)
                self.assertEqual(report["golden_errors"], [0.0]*4 if requested else None)
                self.assertFalse(report["motion_authorized"])
                self.assertEqual(report["issued_steps"], 0)

    def sample(self, i, rejected=False):
        return dict(index=i, state=[1.2]*16, human=[.1]*16, images={}, warnings=[],
                    rejected=rejected, scored=not rejected)

    def test_offsets_do_not_block_replay_and_last_included(self):
        predict = Mock(return_value=np.zeros((100,16)))
        stats = check_recording((self.sample(i, i==0) for i in range(6)), predict, 3)
        self.assertEqual([c['frame'] for c in stats['checks']], [1,4,5])
        self.assertEqual(stats['rejected'], 1)
        self.assertEqual(predict.call_count,3)

    def test_no_valid_rows_or_bad_prediction(self):
        with self.assertRaises(ValueError):
            check_recording([self.sample(0,True)],Mock(),60)
        for array in (np.zeros((1,16)), np.full((100,16),np.nan)):
            with self.assertRaises(ValueError):
                check_recording([self.sample(0)], Mock(return_value=array), 1)

    def test_local_completion_does_not_enable_or_issue(self):
        c=Console.__new__(Console)
        c.blocked=True
        c.active=c.target=c.policy_token=None
        c.simple=True
        c.local_button,c.empty_button,c.loaded_button=Mock(),Mock(),Mock()
        c.local_proc=c.proc=Mock()
        c.send,c.note=Mock(),Mock()
        for code in (0,1):
            c.handle(dict(type="local_done",code=code))
            self.assertTrue(c.blocked)
            self.assertIsNone(c.active)
            self.assertIsNone(c.target)
            self.assertIsNone(c.policy_token)
            c.empty_button.configure.assert_called_with(state="disabled")
            c.loaded_button.configure.assert_called_with(state="disabled")
            c.send.assert_not_called()

    def test_read_only_ui_ignores_stray_permits(self):
        c=Console.__new__(Console)
        c.active="model"
        c.send,c.note=Mock(),Mock()
        c.target=c.policy_token=None
        for op in ("check","select","replay","preview","shadow"):
            c.pending=op
            for kind in ("target","policy_ready"):
                c.handle(dict(type=kind,revision=c.active,token="old"))
                self.assertIsNone(c.target)
                self.assertIsNone(c.policy_token)
        c.send.assert_not_called()

    def test_preview_must_match_requested_phase(self):
        from site_config import RIGHT_PULL_REVISION
        c=Console.__new__(Console)
        c.pending,c.pending_phase,c.active="policy","empty",RIGHT_PULL_REVISION
        c.send,c.note=Mock(),Mock()
        c.policy_token=None
        for phase in ("loaded",None):
            c.handle(dict(type="policy_ready",revision=c.active,token="stale",phase=phase))
            self.assertIsNone(c.policy_token)
            c.send.assert_called_with("policy_stop")

    def test_replay_and_motion_are_exclusive(self):
        c=Console.__new__(Console)
        c.local_proc=Mock()
        c.send=Mock()
        c.note=Mock()
        c.request("policy")
        c.request("stage")
        c.send.assert_not_called()
