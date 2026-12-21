"""Exercise device discovery, report selection and the empty-trial wizard without a robot."""
import copy
import json
import math
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

import yaml
import site_setup as wizard
from site_config import EVIDENCE, SCALARS, SiteParameters


class SiteSetup(unittest.TestCase):
    def test_right_pull_history_not_mistaken_for_other_models_or_shifted_boxes(self):
        phase=dict(tcp_min_m=[.08771317,-.15153227,.45037536],tcp_max_m=[.20809201,-.14407094,.50975745])
        self.assertTrue(wizard.matches_teaching_bounds(wizard.RIGHT_PULL_REVISION,phase))
        self.assertFalse(wizard.matches_teaching_bounds("other",phase))
        for v in phase.values():
            v[1]+=.01
        self.assertFalse(wizard.matches_teaching_bounds(wizard.RIGHT_PULL_REVISION,phase))

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
        self.report = dict(source="live", revision="revision", boot_id=self.boot, frames=300,
                           graph_sha256="graph", provider="gpu", policy_inputs_passed=True,
                           golden_max_error=.001, measured_unix_s=1, metrics={
                               k: {"max":1., "p95":1.} for k in
                               ("jitter_ms","state_age_ms","camera_joint_gap_ms","predict_ms")})
        self.patch = patch.object(wizard, "CONFIG", self.root/"production.json")
        self.patch.start()
        self.addCleanup(self.patch.stop)

    def device(self):
        lim = self.root/"limits.yaml"
        lim.write_text(yaml.safe_dump({f"joint{i}":{"limit":{"lower":-.5,"upper":1.}}
                                       for i in range(1,8)}))
        urdf = self.root/"device.urdf"
        parts = []
        for side in ("left","right"):
            p="openarm_"+side+"_"
            for i in range(1,8):
                parts.append(f'<joint name="{p}joint{i}" type="revolute"><parent link="{p}link{i-1}"/>'
                             f'<child link="{p}link{i}"/><axis xyz="0 0 1"/><limit lower="-4" upper="4"/></joint>')
        urdf.write_text("<robot>"+"".join(parts)+"</robot>")
        cfg = self.root/"launch.yaml"
        cfg.write_text(yaml.safe_dump({"/**":{"ros__parameters":dict(
            urdf_path=str(urdf), joint_limits_path=str(lim), enable_left=True, enable_right=True)}}))
        pid = self.root/"42"
        pid.mkdir()
        (pid/"cmdline").write_bytes(b"\0".join(x.encode() for x in (
            "/opt/bin/openarm_gravity_pd_node","--ros-args","-r","__node:=follower_gravity_pd",
            "--params-file",str(cfg),"")))
        return wizard.hardware(wizard.driver_parameters(self.root))

    def test_imports_side_specific_limits(self):
        arms = self.device()
        self.assertAlmostEqual(arms["left"]["lower_rad"][1], -math.pi/2-1)
        self.assertAlmostEqual(arms["right"]["upper_rad"][1], math.pi/2+1)
        self.assertNotIn("cover_radius_m",arms["right"])

    def test_rejects_new_failure_and_other_boot(self):
        log = self.root/"history.jsonl"
        def emit(*rows):
            log.write_text("".join(json.dumps(dict(type="done",op="timing",timing=r))+"\n" for r in rows))
        def read():
            return wizard.latest_report(self.root,"revision",self.boot,self.report)
        emit(self.report, dict(self.report, boot_id="old",measured_unix_s=2))
        self.assertEqual(read(), self.report)
        emit(self.report, dict(self.report, policy_inputs_passed=False, measured_unix_s=3))
        with self.assertRaises(ValueError): read()

    def test_simple_starts_with_next_missing_field(self):
        arms = self.device()
        with patch("builtins.input",side_effect=["table",""]) as prompts, self.assertRaises(EOFError):
            wizard.prepare(self.root,"revision",arms,self.report,False,simple=True)
        self.assertIn("现场坐标系名",prompts.call_args_list[0].args[0])
        self.assertEqual(json.loads((self.root/"answers.json").read_text())["answers"],{"frame":"table"})

    def test_jog_only_fields_are_still_required_for_fixed_targets(self):
        limits = dict.fromkeys(SCALARS, .01)
        limits.update(settle_rad=.001, target_age_s=.25, tracking_rad=[.01]*7,
                      prediction_jump_rad=[.01]*7, effort_abs_max=[.1]*16,
                      live_report=self.report)
        self.report["passed"] = True
        self.report["metrics"]["output_age_ms"] = {"max": 15}
        config = SiteParameters.__new__(SiteParameters)
        config.until = time.time() + 60
        config.models = {"revision": limits}
        self.assertIs(config.limits("revision"), limits)
        for key in ("settle_rad", "target_age_s"):
            self.assertNotIn(key, wizard.LABELS)
            value = limits.pop(key)
            with self.assertRaisesRegex(ValueError, key):
                config.limits("revision")
            limits[key] = value

    def test_empty_input_pauses_and_completed_candidate_validates(self):
        arms = self.device()
        def prepare(simple=False):
            return wizard.prepare(self.root,"revision",arms,self.report,False,simple=simple)
        with patch("builtins.input",side_effect=["0.009",""]), self.assertRaises(EOFError):
            prepare()
        self.assertFalse(wizard.CONFIG.exists())
        progress = self.root/"answers.json"
        saved = json.loads(progress.read_text())
        self.assertEqual(saved["answers"],{"stop_distance_m":.009})
        a=saved["answers"]
        a.update({k:.01 for k in SCALARS if k not in a})
        a.update({k:.01 for k in wizard.LABELS if k not in a})
        a.update(frame="test", obstacle_count=1, sphere0=[3,3,3,.2], expires=time.time()+600,
                 w1="fixture one",w2="fixture two",tcp_min_m=[-1]*3,tcp_max_m=[1]*3,
                 tracking_rad=[.01]*7,prediction_jump_rad=[.01]*7,effort_abs_max=[.01]*16)
        for side in arms:
            a.update({side+"base_xyz_m":[0]*3,side+"base_rotation":[1,0,0,0,1,0,0,0,1],
                      side+"tip_xyz_m":[.1]*3,side+"cover_radius_m":[.1]*8})
        for k in EVIDENCE: a["全局"+k]="fixture"
        for k in ("影子审查","夹爪力矩与方向","交接下沉及防坠","采集增益一致","连续策略看门狗"):
            a["空载"+k]="fixture"
        narrow = dict(saved, answers=dict(a,tcp_max_m=[1,-.99,1]))
        wizard.atomic(progress,narrow)
        with patch("builtins.input",return_value=""):
            self.assertIsNone(prepare())
        self.assertEqual(json.loads(progress.read_text()),narrow)
        with patch("builtins.input",side_effect=["-1 -1 -1","1 1 1",""]), self.assertRaises(EOFError):
            prepare()
        corrected=json.loads(progress.read_text())["answers"]
        self.assertEqual(corrected["tcp_max_m"],[1,1,1])
        self.assertEqual(corrected["stop_distance_m"],.009)
        self.assertFalse({"w1","w2","全局停距测量","空载影子审查"}.intersection(corrected))
        self.assertFalse((self.root/"site.candidate.json").exists())
        omitted = {"expires", "rest_rad", "clearance_margin_m", "w1", "w2"}
        partial = {k:v for k,v in a.items() if k not in omitted and not k.startswith(("全局","空载"))}
        wizard.atomic(progress,dict(saved,answers=partial))
        with patch("builtins.input",side_effect=AssertionError("unexpected commissioning prompt")):
            self.assertIsNone(prepare(simple=True))
        draft = json.loads((self.root/"empty-trial.draft.json").read_text())
        self.assertEqual(draft["revision"], "revision")
        self.assertFalse(draft["motion_authorized"])
        self.assertNotIn("valid_until_unix_s",draft)
        self.assertNotIn("evidence",draft)
        self.assertNotIn("return95",draft)
        self.assertTrue({"evidence","rest_rad","clearance_margin_m"}.isdisjoint(draft["policy"]["empty"]))
        self.assertEqual(draft["policy"]["empty"]["stop_distance_m"], .009)
        self.assertEqual(json.loads(progress.read_text())["answers"],partial)
        self.assertFalse((self.root/"site.candidate.json").exists())
        with self.assertRaises(KeyError):
            SiteParameters(draft)
        with patch("builtins.input",return_value="") as prompt, self.assertRaises(EOFError):
            prepare()
        self.assertIn("净空余量",prompt.call_args.args[0])
        with patch("builtins.input",side_effect=AssertionError("unexpected stop prompt")):
            for missing in (("stop_distance_m",),("全局停距测量",),("stop_distance_m","全局停距测量")):
                partial = {k:v for k,v in a.items() if k not in missing}
                wizard.atomic(progress,dict(saved,answers=partial))
                self.assertIsNone(prepare(simple=True))
                self.assertEqual(json.loads(progress.read_text())["answers"],partial)
                self.assertFalse((self.root/"site.candidate.json").exists())
        wizard.atomic(progress,saved)
        with patch("builtins.input",side_effect=AssertionError("unexpected repeated prompt")):
            self.assertEqual(json.loads(prepare(simple=True).read_text())["evidence"]["停距测量"],"fixture")
            config=SiteParameters(json.loads(prepare().read_text()))
        self.assertEqual(config.limits("revision","empty")["stop_distance_m"],.009)
        with self.assertRaises(ValueError):config.limits("revision","loaded")
        loaded=self.root/"loaded"
        loaded.mkdir()
        qualified=config.models["revision"]["policy"]["empty"]
        with patch.dict(qualified,{"tcp_max_m":[1,-.99,1]}), self.assertRaisesRegex(ValueError,"Y 轴缺 28.00 mm"):
            config.limits("revision","empty")
        self.assertTrue({"settle_rad","target_age_s"}.isdisjoint(qualified))
        for key in ("rest_rad", "clearance_margin_m", "feedback_age_s"):
            with patch.dict(qualified, {key:0}), self.assertRaisesRegex(ValueError,key):
                config.limits("revision","empty")
        l=copy.deepcopy(qualified)
        l.update(tracking_rad=list(wizard.RIGHT_PULL_TRACKING),grip_tracking=.45,duration_s=35.)
        l["live_report"]["revision"]=wizard.RIGHT_PULL_REVISION
        config.models[wizard.RIGHT_PULL_REVISION]={"policy":{"loaded":l}}
        l["evidence"].update(dict.fromkeys(wizard.LOADED_EVIDENCE,"loaded fixture"))
        self.assertIs(config.limits(wizard.RIGHT_PULL_REVISION,"loaded"),l)
        l["tracking_rad"][5]=.25
        self.assertIs(config.limits(wizard.RIGHT_PULL_REVISION,"loaded"),l)
        l["tracking_rad"][5]=.251
        with self.assertRaisesRegex(ValueError,"硬上限"):config.limits(wizard.RIGHT_PULL_REVISION,"loaded")
        other=dict(a)
        for k in wizard.POLICY_EVIDENCE+wizard.LOADED_EVIDENCE:
            other["带棒"+k]="loaded fixture"
        wizard.atomic(loaded/"answers.json",dict(saved,answers=other))
        with patch("builtins.input",side_effect=AssertionError("unexpected prompt")):
            candidate=wizard.prepare(loaded,"revision",arms,self.report,False,simple=True,stage="loaded")
        loaded_config=SiteParameters(json.loads(candidate.read_text()))
        self.assertEqual(loaded_config.limits("revision","loaded")["grip_tracking"],other["grip_tracking"])
        self.assertTrue({"settle_rad","target_age_s"}.isdisjoint(loaded_config.limits("revision","loaded")))
        self.assertNotIn("empty",loaded_config.models["revision"]["policy"])
        self.assertFalse(wizard.CONFIG.exists())
