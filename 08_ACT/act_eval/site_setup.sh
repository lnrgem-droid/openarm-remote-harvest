#!/usr/bin/env bash
# Run this desktop version of the configuration wizard with the Jetson's device libraries.
set -u
revision=${1:-}
[[ $revision =~ ^[a-f0-9]{64}$ ]] || { echo "需要候选模型的完整版本号"; exit 2; }
shift
stage=empty
mode=
for option in "$@"; do
  case "$option" in
    --simple) mode=--simple ;;
    --loaded) stage=loaded ;;
    *) echo "未知向导选项"; exit 2 ;;
  esac
done
cd -- "$(dirname -- "$0")" || exit 1
files=(site_setup.py site_config.py empty95_draft.py geometry.py cell95.json)
digest=$(sha256sum "${files[@]}" | sha256sum | cut -d' ' -f1)
dir="openarm-act-eval/wizard-$digest"
ssh_opts=(-o BatchMode=yes -o ConnectTimeout=5 -o StrictHostKeyChecking=yes)
# Keep the candidate draft and geometry together, separate from the
# installed worker and the currently running follower untouched.
rsync -rt --checksum -e "ssh ${ssh_opts[*]}" "${files[@]}" "openarm-jetson:$dir/" &&
  ssh -t "${ssh_opts[@]}" openarm-jetson \
    "cd ~/openarm-act-eval/current-app && PYTHONPATH=\$PWD PYTHONNOUSERSITE=1 ~/miniconda3/envs/lerobot/bin/python ~/$dir/site_setup.py $revision --stage $stage $mode"
status=$?
read -r -p '按回车关闭此窗口。' _
exit "$status"
