"""Synthetic records only. No robot, configuration writes or device calls."""
from pathlib import Path
import json
import tempfile
import time
import unittest
from unittest.mock import patch

import numpy as np
import site_setup

from site_config import (SiteParameters, SCALARS, EVIDENCE, POLICY_EVIDENCE,
                         JOINT_GLOBAL, JOINT_POLICY)
from test_empty_jog import chain, JogAuthority


class EmptyReport(unittest.TestCase):
    def setUp(self):
        metrics = {k: {"max": 1., "p95": 1.} for k in
                   ("state_age_ms", "camera_joint_gap_ms", "predict_ms")}
        timing = dict(source="live", revision="bench", frames=300,
                      boot_id=Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
                      golden_max_error=.001, policy_inputs_passed=True, metrics=metrics)
        self.empty = dict.fromkeys(SCALARS, .01)
        self.empty.update(duration_s=5, grip_step=.02, grip_speed_s=.1, grip_tracking=.1,
                          grip_seam=.01, tcp_min_m=[-1]*3, tcp_max_m=[1]*3, tracking_rad=[.1]*7,
                          effort_abs_max=[1]*16, prediction_jump_rad=[.01]*7, live_report=timing,
                          evidence={k: ({"approved":True} if k in JOINT_POLICY else "bench")
                                    for k in POLICY_EVIDENCE})
        self.data = dict(valid_until_unix_s=time.time()+60, witnesses=["test1","test2"],
                         empty_trial_report=dict(record_id="bench", revision="bench", approved=True),
                         models={"bench":{"policy":{"empty":self.empty}}},
                         evidence={k: ({"approved":True} if k in JOINT_GLOBAL else "bench")
                                   for k in EVIDENCE},
                         scene=dict(frame="bench",left=chain(-1),right=chain(0),
                                    obstacle_spheres=[dict(xyz_m=[0,1,0],radius_m=.01)]))

    def test_report_scope(self):
        record=SiteParameters(self.data)
        self.assertIs(record.limits("bench","empty"),self.empty)
        for rev, phase in [("bench",None),("bench","loaded"),("other","empty")]:
            with self.assertRaisesRegex(ValueError,"空载短测"):
                record.limits(rev,phase)
        with self.assertRaisesRegex(ValueError,"空载短测"):
            record.limits("bench","empty",for_return=True)
        self.empty["duration_s"]=6
        with self.assertRaisesRegex(ValueError,"5 秒"):
            record.limits("bench","empty")

    def test_every_result_and_reference_is_required(self):
        self.assertEqual((len(JOINT_GLOBAL),len(JOINT_POLICY)), (7,4))
        for section in (self.data,self.empty):
            for k, value in section["evidence"].items():
                for bad in (None, {"approved":False}, {"approved":1}, " "):
                    section["evidence"][k]=bad
                    with self.subTest(key=k, value=bad), self.assertRaises(ValueError):
                        SiteParameters(self.data)
                section["evidence"][k]=value

    def test_unsigned_or_mismatched(self):
        report=self.data["empty_trial_report"]
        for key, value in [("record_id",123),("approved",False),("approved",1),("revision","other")]:
            self.data["empty_trial_report"]=dict(report, **{key:value})
            with self.assertRaises(ValueError):
                SiteParameters(self.data)
        del self.data["empty_trial_report"]
        with self.assertRaises(ValueError):
            SiteParameters(self.data)

    def test_blank_fields_are_optional_only_for_boot_scoped_short_trial(self):
        for value in (None, "", "  "):
            self.data["empty_trial_report"]["record_id"] = value
            self.data["valid_until_unix_s"] = value
            self.empty["rest_rad"] = value
            limits = SiteParameters(self.data).limits("bench", "empty")
            self.assertEqual(limits["rest_rad"], 0)
            self.assertEqual(self.empty["rest_rad"], value)
        del self.data["empty_trial_report"]["record_id"]
        del self.data["valid_until_unix_s"]
        del self.empty["rest_rad"]
        limits = SiteParameters(self.data).limits("bench", "empty")
        writer = JogAuthority(-1.)
        writer.sample_ns = 600_000_000
        writer.driver_ok = True
        times = range(100_000_000, 600_000_001, 10_000_000)
        writer.samples.extend((t, np.zeros(16), np.zeros(16)) for t in times)
        with self.assertRaises(ValueError):
            writer.at_rest(limits)  # missing per-arm time proof
        writer._window_starts.extend(times)
        writer.at_rest(limits)
        writer.samples[0][1][3] = 1e-7
        with self.assertRaisesRegex(ValueError, "位移"):
            writer.at_rest(limits)
        self.empty["live_report"]["boot_id"] = "old"
        with self.assertRaisesRegex(ValueError, "本次开机"):
            SiteParameters(self.data)

    def test_wizard_does_not_reintroduce_optional_fields(self):
        del self.data["empty_trial_report"]["record_id"]
        del self.data["valid_until_unix_s"]
        del self.empty["rest_rad"]
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            path = folder / "site.json"
            path.write_text(json.dumps(self.data, default=list))
            with patch.object(site_setup, "CONFIG", path), patch.object(site_setup, "Commission"), \
                    patch("builtins.input", side_effect=AssertionError("unexpected prompt")):
                result = site_setup.prepare(folder, "bench", {}, self.empty["live_report"], False, simple=True)
            candidate = json.loads(result.read_text())
            self.assertNotIn("valid_until_unix_s", candidate)
            self.assertNotIn("rest_rad", candidate["models"]["bench"]["policy"]["empty"])

    def test_protective_limits_and_explicit_expiry(self):
        for k in ("stop_distance_m","clearance_margin_m","rest_rad_s"):
            value=self.empty.pop(k)
            with self.assertRaisesRegex(ValueError,k):
                SiteParameters(self.data).limits("bench","empty")
            self.empty[k]=value
        for invalid in (0, -1, False, float("nan")):
            self.empty["rest_rad"] = invalid
            with self.assertRaisesRegex(ValueError, "rest_rad"):
                SiteParameters(self.data).limits("bench","empty")
        for expiry in (0, time.time()-1):
            self.data["valid_until_unix_s"]=expiry
            with self.assertRaises(ValueError):
                SiteParameters(self.data)
