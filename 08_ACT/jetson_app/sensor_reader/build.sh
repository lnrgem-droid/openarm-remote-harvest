#!/usr/bin/env bash
# Build the ROS observer on the target ABI. Print only its path on stdout.
set -eo pipefail
src=$(cd "$(dirname "$0")" && pwd)
source /opt/ros/humble/setup.bash
set -u
key=$(sha256sum "$src/joint_reader.cpp" "$src/CMakeLists.txt" | cut -d' ' -f1 | sha256sum | cut -d' ' -f1)
dir="$HOME/openarm-act-eval/sensor-readers"
mkdir -p "$dir"
exec 8>"$dir/build.lock"
flock 8
binary="$dir/$key/joint_reader"
if [[ ! -x "$binary" ]]; then
    tmp=$(mktemp -d "$dir/build.XXXXXXXX")
    trap 'rm -rf -- "$tmp"' EXIT
    cmake -S "$src" -B "$tmp/build" -DCMAKE_BUILD_TYPE=Release >&2
    cmake --build "$tmp/build" --parallel 1 >&2
    mkdir -p "$dir/$key"
    mv "$tmp/build/joint_reader" "$binary"
fi
printf '%s\n' "$binary"
