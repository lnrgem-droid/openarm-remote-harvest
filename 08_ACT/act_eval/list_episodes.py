"""List saved right-pull episodes using the deployed collector storage config."""
import json
from pathlib import Path

home = Path.home()
config = home / "dev/openarm-rgbd-preview/config/recording_storage.json"
roots = [home / "datasets"]
if config.is_file():
    roots.insert(0, Path(json.loads(config.read_text())["storage_root"]))
found, warnings = set(), []
for root in roots:
    try:
        if not root.is_dir():
            warnings.append(f"目录未挂载或不存在：{root}")
            continue
        for path in root.glob("**/right_pull/episode_*/lerobot/meta/info.json"):
            found.add(str(path.parents[2]))
    except PermissionError:
        warnings.append(f"当前账号无法读取：{root}")
print(json.dumps(dict(paths=sorted(found, reverse=True), warnings=warnings), ensure_ascii=False))
