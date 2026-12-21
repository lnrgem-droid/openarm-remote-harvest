"""Content-addressed, atomic installation of a single ACT release on the Jetson."""
from dataclasses import dataclass
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import re
import shutil
import stat
import tempfile
import zipfile

import numpy as np

ROLES = ("left_wrist", "right_wrist", "chest")
NAMES = [f"{side}_{axis}.pos" for side in ("left","right")
         for axis in [*(f"joint{i}" for i in range(1,8)), "gripper"]]
LIBRARY = Path.home() / "openarm-act-eval" / "library"
CONTRACT = dict(action="absolute_position", joint_unit="rad", gripper="0_closed_1_open",
                image="RGB8", control_side="right")
MAX_BYTES = 2 * 1024**3


def read(p):
    return json.loads(p.read_text(encoding="utf-8"))


def relpath(value):
    p = PurePosixPath(value)
    if not p.parts or p.is_absolute() or ".." in p.parts or "\\" in value or str(p) != value:
        raise ValueError(f"包内路径无效：{value}")
    return p


def sha256(path):
    h = hashlib.sha256()
    with path.open("rb") as src:
        for chunk in iter(lambda:src.read(1<<20), b""):
            h.update(chunk)
    return h.hexdigest()


@dataclass(frozen=True)
class Release:
    id: str
    name: str
    folder: Path
    golden: Path
    reference: dict
    manifest: str
    count: int


def inspect(root, manifest):
    doc = read(manifest)
    files = doc["files"]
    name = doc.get("update") or doc.get("model")
    if not isinstance(name,str) or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,100}",name):
        raise ValueError("模型清单缺少有效的 update 或 model 标识")
    digest = sha256(manifest)
    for rel, spec in files.items():
        p = root / relpath(rel)
        if not p.resolve().is_relative_to(root.resolve()) or not p.is_file():
            raise ValueError(f"清单文件缺失：{rel}")
        if p.stat().st_size != spec["bytes"] or sha256(p) != spec["sha256"]:
            raise ValueError(f"大小或 SHA-256 不符：{rel}")
    def member(rel):
        if rel not in files:
            raise ValueError(f"清单未覆盖 {rel}")
        return root / rel
    folder = f"models/{name}"
    config = read(member(f"{folder}/config.json"))
    member(f"{folder}/model.safetensors")
    for kind in ("pre","post"):
        proc = read(member(f"{folder}/policy_{kind}processor.json"))
        expected=(["rename_observations_processor","to_batch_processor","device_processor","normalizer_processor"]
                  if kind=="pre" else ["unnormalizer_processor","device_processor"])
        if [step.get("registry_name") for step in proc["steps"]]!=expected:
            raise ValueError(f"{kind} 处理器步骤与支持的绝对位置 ACT 接口不符")
        if kind=="pre" and proc["steps"][0]["config"].get("rename_map"):
            raise ValueError("前处理器会重命名观测，需核对相机和关节接口")
        norm=proc["steps"][-1 if kind=="pre" else 0]
        if not norm.get("state_file"):
            raise ValueError(f"{kind} 缺少模型专属归一化参数")
        for step in proc["steps"]:
            if "state_file" in step:
                state = relpath(step["state_file"])
                if len(state.parts)!=1 or state.suffix!=".safetensors":
                    raise ValueError("处理器参数必须来自同一模型目录")
                member(f"{folder}/{state}")
    keys = ["observation.state", *(f"observation.images.{r}" for r in ROLES)]
    inputs=config["input_features"]
    if (config["type"]!="act" or config["chunk_size"]!=100 or config["n_obs_steps"]!=1 or config.get("pretrained_backbone_weights") is not None or
        list(inputs)!=keys or inputs[keys[0]]!={"type":"STATE","shape":[16]} or
        any(inputs[k]!={"type":"VISUAL","shape":[3,480,640]} for k in keys[1:]) or
        config["output_features"]!={"action":{"type":"ACTION","shape":[16]}}):
        raise ValueError("ACT 相机名称、顺序、分辨率、状态或动作块接口不兼容")
    golden = member(f"selftest/{name}_golden.npz")
    ref = read(member(f"reference/{name}_ranges.json"))
    if (ref["checkpoint"]!=name or ref["names"]!=NAMES or ref["fps"]!=30 or
        ref["units"]!="joints in radians, grippers 0..1, same convention as the openarm_rgbd_staging_v1 recording"):
        raise ValueError("reference 模型标识、关节顺序、单位或训练频率不兼容")
    for key in ("start_state_median","start_state_min","start_state_max","action_min","action_max",
                "state_min","state_max","action_step_delta_p99","action_step_delta_p999",
                "action_step_delta_max","tracking_error_p99","tracking_error_p999","tracking_error_max"):
        v=np.asarray(ref[key],dtype=float)
        if v.shape!=(16,) or not np.isfinite(v).all():
            raise ValueError(f"reference 范围无效：{key}")
    for lo,hi in (("state_min","state_max"),("action_min","action_max"),("start_state_min","start_state_median"),
                  ("start_state_median","start_state_max")):
        if np.any(np.array(ref[lo])>ref[hi]):
            raise ValueError(f"reference 上下界顺序错误：{lo}/{hi}")
    contract_rel = f"reference/{name}_interface.json"
    contract = member(contract_rel) if contract_rel in files else Path(__file__).with_name("contracts")/(digest+".json")
    if not contract.is_file() or read(contract)!=CONTRACT:
        raise ValueError("缺少或不兼容的模型接口声明：绝对目标、rad、夹爪方向、RGB8、右侧执行")
    return Release(digest,name,root/folder,golden,ref,manifest.name,len(files))


def graph_path(directory, revision):
    """Resolve one deployment snapshot for its graph, benchmark and engine cache."""
    active=directory/(revision+".active")
    if active.is_symlink():
        directory=active.resolve(strict=True)
        if not (directory/(revision+".onnx")).is_file():
            raise ValueError("当前 GPU 发布目录缺少推理图")
    return directory/(revision+".onnx")


def open_release(key, library=LIBRARY):
    if not re.fullmatch(r"[0-9a-f]{64}",key):
        raise ValueError("无效的模型版本号")
    root=library/key
    manifest, = root.glob("MANIFEST*.json")
    result=inspect(root,manifest)
    if key!=result.id:
        raise ValueError("已安装清单指纹发生变化")
    return result


def catalog(library=LIBRARY):
    if not library.is_dir():
        return []
    items=[]
    for root in sorted(library.iterdir()):
        if re.fullmatch(r"[0-9a-f]{64}",root.name):
            manifest, = root.glob("MANIFEST*.json")
            doc=read(manifest)
            items.append(dict(id=root.name,name=doc.get("update") or doc["model"],manifest=manifest.name))
    return items


def install(archive, library=LIBRARY):
    library.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(dir=library,prefix=".import-") as tmp, zipfile.ZipFile(archive) as z:
        root=Path(tmp)/"release"
        root.mkdir()
        entries={i.filename:i for i in z.infolist() if not i.is_dir()}
        if len(entries)!=sum(not i.is_dir() for i in z.infolist()):
            raise ValueError("ZIP 文件名重复")
        manifests=[k for k in entries if PurePosixPath(k).match("MANIFEST*.json")]
        if len(manifests)!=1:
            raise ValueError("请选择包含单个模型校验清单的 ZIP")
        key=manifests[0]
        mp=relpath(key)
        if entries[key].file_size>2**20:
            raise ValueError("清单过大")
        manifest=root/mp.name
        manifest.write_bytes(z.read(key))
        total=0
        for rel,spec in read(manifest)["files"].items():
            path=relpath(rel)
            if path==PurePosixPath(mp.name):
                raise ValueError("清单不可覆盖自身")
            item=entries[str(mp.parent/path)]
            total+=item.file_size
            if total>MAX_BYTES or item.file_size!=spec["bytes"] or stat.S_ISLNK(item.external_attr>>16):
                raise ValueError(f"ZIP 条目无效：{rel}")
            dest=root/path
            dest.parent.mkdir(parents=True,exist_ok=True)
            with z.open(item) as source,dest.open("xb") as target:
                shutil.copyfileobj(source,target)
        result=inspect(root,manifest)
        target=library/result.id
        try:
            os.rename(root,target)
        except OSError:
            if not target.is_dir():
                raise
            open_release(result.id,library)
        return {"name":result.name,"id":result.id,"manifest":result.manifest,"files":result.count}
