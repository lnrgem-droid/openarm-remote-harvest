#!/usr/bin/env bash
# Publish a self-contained read-only evaluation app. The ROS overlay is separate.
set -euo pipefail
dir=$(cd -- "$(dirname -- "$0")" && pwd)
cd "$dir"
files=(registry.py model.py gpu_graph.py export_act.py qualify_gpu.py profile_live.py gpu_timing.sh sensor_input.py
       sensor_reader/CMakeLists.txt sensor_reader/joint_reader.cpp sensor_reader/build.sh
       observations.py horizon.py policy_stream.py experiment.py policy_motion.py policy_trial.py interlock.py execution.py plant.py geometry.py cell95.json nominal_v10.json
       site_config.py site_setup.py empty95_draft.py prediction_watch.py jog.py worker.py contracts/*.json)
digest=$(sha256sum "${files[@]}" | sha256sum | cut -d' ' -f1)
remote=$(ssh -o BatchMode=yes -o StrictHostKeyChecking=yes openarm-jetson 'mkdir -p ~/openarm-act-eval/app-releases && mktemp -d ~/openarm-act-eval/app-releases/upload.XXXXXXXX')
[[ $remote =~ ^/home/[a-zA-Z0-9_-]+/openarm-act-eval/app-releases/upload\.[a-zA-Z0-9]+$ ]]
rsync -rtR -- "${files[@]}" "openarm-jetson:$remote/"
ssh -o BatchMode=yes openarm-jetson bash -s -- "$remote" "$digest" <<'REMOTE'
set -euo pipefail
cd "$HOME/openarm-act-eval"
# Serialize publish, including concurrent deployments of the same digest.
exec 9>app-releases/publish.lock
flock 9
if [[ -d app-releases/$2 ]]; then
  rm -r -- "$1"
else
  mv -- "$1" "app-releases/$2"
fi
link=app-releases/current.$$
ln -s "app-releases/$2" "$link"
mv -Tf "$link" current-app
REMOTE
if [[ $# -gt 0 ]]; then
  ssh -o BatchMode=yes openarm-jetson 'cd ~/openarm-act-eval/current-app && PYTHONNOUSERSITE=1 ~/miniconda3/envs/lerobot/bin/python worker.py import' < "$1"
fi
