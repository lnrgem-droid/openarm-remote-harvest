"""ACT policy bound to one validated release."""
import time
import numpy as np
from registry import NAMES, ROLES


class Predictor:
    def __init__(self, release, device):
        from lerobot.policies.act.modeling_act import ACTConfig, ACTPolicy
        from lerobot.policies.factory import make_pre_post_processors
        import torch

        self.release = release
        self.name = release.name
        self.checked = release.count
        self.device = device
        folder = release.folder
        cfg = ACTConfig.from_pretrained(folder, local_files_only=True)
        cfg.device = device
        keys = [f"observation.images.{r}" for r in ROLES]
        if (list(cfg.image_features) != keys or cfg.chunk_size != 100 or
                any(list(cfg.image_features[k].shape) != [3, 480, 640] for k in keys) or
                list(cfg.input_features["observation.state"].shape) != [16] or
                list(cfg.output_features["action"].shape) != [16]):
            raise ValueError("模型输入输出与部署协议不符")
        if device == "cuda" and not torch.cuda.is_available():
            raise ValueError("当前 PyTorch 无可用 CUDA")
        self.policy = ACTPolicy.from_pretrained(folder, config=cfg, strict=True, local_files_only=True).eval()
        self.pre, self.post = make_pre_post_processors(
            cfg, pretrained_path=str(folder), preprocessor_overrides={"device_processor": {"device": device}})
        self.policy.reset()

    def predict(self, state, images):
        import torch

        start = time.perf_counter()
        state = np.asarray(state, dtype=np.float32)
        if state.shape != (16,) or not np.isfinite(state).all():
            raise ValueError("需要 16 维有限的实测状态")
        batch = {"observation.state": torch.tensor(state)}
        for role in ROLES:
            image = images[role]
            if image.shape != (480, 640, 3) or image.dtype != np.uint8:
                raise ValueError(f"{role} 需要 640×480 RGB8")
            batch[f"observation.images.{role}"] = torch.tensor(image).permute(2, 0, 1).float().div_(255)
        with torch.inference_mode():
            chunk = self.post(self.policy.predict_action_chunk(self.pre(batch))).cpu().numpy()
        if chunk.shape != (1, 100, 16) or not np.isfinite(chunk).all():
            raise ValueError("输出形状错误或含非有限数")
        return chunk[0], (time.perf_counter() - start) * 1000

    def check(self):
        errors, runtime, comparisons, imitation = [], [], [], []
        with np.load(self.release.golden, allow_pickle=False) as data:
            if data["names"].tolist() != NAMES:
                raise ValueError("golden 关节顺序错误")
            expected, recorded = data["expected_action_chunk"], data["recorded_action_chunk"]
            if expected.shape != (4, 100, 16) or not np.isfinite(expected).all():
                raise ValueError("golden 标准输出无效")
            if recorded.shape != expected.shape or not np.isfinite(recorded).all():
                raise ValueError("golden 示教动作无效")
            state = data["state"]
            images = {r: data[r] for r in ROLES}
            if state.shape != (4,16) or any(x.shape != (4,480,640,3) for x in images.values()):
                raise ValueError("golden 输入形状不符")
            for i in range(4):
                chunk, ms = self.predict(state[i], {r: v[i] for r, v in images.items()})
                errors.append(float(np.max(np.abs(chunk - expected[i]))))
                runtime.append(ms)
                imitation.append(np.abs(chunk[:,8:] - recorded[i,:,8:]))
                comparisons.append(chunk[0].tolist())
        self.policy.reset()
        diff = np.stack(imitation)
        return dict(golden_demo=dict(joints_mae_rad=float(diff[:,:,:7].mean()),
                                     gripper_mae=float(diff[:,:,7].mean()),
                                     first_step_joints_mae_rad=float(diff[:,0,:7].mean()),
                                     first_step_gripper_mae=float(diff[:,0,7].mean())),
                    model=self.name, device=self.device, verified_files=self.checked,
                    shape=[4, 100, 16], errors=errors, passed=max(errors) < 0.005,
                    inference_ms=runtime, first_steps=comparisons)


class GpuPredictor(Predictor):
    """Each child is tied to one content-addressed graph and one model session."""
    def __init__(self, release, graph, provider="CUDAExecutionProvider", gpu_io="default"):
        import os
        import subprocess
        from pathlib import Path
        self.release, self.name, self.checked = release, release.name, release.count
        if gpu_io not in ("default","registered"):raise ValueError("未知 GPU 输入配置")
        self.gpu_io=gpu_io
        self.provider=provider
        self.device = "JetPack / "+provider
        env = {**os.environ, "PYTHONNOUSERSITE": "1"}
        for k in ("PYTHONPATH", "LD_PRELOAD", "VIRTUAL_ENV"):
            env.pop(k, None)
        import mmap
        env["OPENARM_ACT_GPU_PROVIDER"]=provider
        env["OPENARM_ACT_GPU_IO"]=gpu_io
        fd=os.memfd_create("openarm-act-observation")
        try:
            os.ftruncate(fd,64+3*921600)
            self.buffer=mmap.mmap(fd,0)
            self.process = subprocess.Popen(
                ["/usr/bin/python3", "-I", str(Path(__file__).with_name("gpu_graph.py")), str(graph), str(fd)],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, env=env, pass_fds=(fd,))
        finally:
            os.close(fd)
        if self.process.stdout.readline() != b"READY\n":
            self.close()
            raise RuntimeError("JetPack GPU 图加载失败，详见诊断日志")
        self.policy = self

    def reset(self):
        # This graph returns the full chunk. It has no action queue or recurrent state.
        pass

    def close(self):
        import subprocess
        if self.process.stdin.closed:return
        self.process.stdin.close()
        try:
            self.process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        finally:
            self.process.stdout.close()
            self.buffer.close()

    def predict(self, state, images):
        t = time.monotonic()
        state = np.asarray(state, dtype=np.float32)
        if state.shape != (16,) or not np.isfinite(state).all():
            raise ValueError("无效模型状态")
        frames = [images[r] for r in ROLES]
        if any(f.dtype != np.uint8 or f.shape != (480, 640, 3) for f in frames):
            raise ValueError("三路图像需要 640×480 RGB8")
        self.buffer.seek(0)
        for a in (state, *frames):
            self.buffer.write(np.ascontiguousarray(a).data)
        self.process.stdin.write(b"P")
        self.process.stdin.flush()
        raw = self.process.stdout.read(6400)
        if len(raw) != 6400:
            raise RuntimeError("GPU 推理中断")
        result = np.frombuffer(raw, np.float32).reshape(100, 16)
        if not np.isfinite(result).all():
            raise ValueError("GPU 返回非有限数")
        return result, (time.monotonic() - t) * 1000
