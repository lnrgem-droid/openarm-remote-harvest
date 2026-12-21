#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec "${CALIB_WORKBENCH_PYTHON:-/usr/bin/python3}" -B "$root/workbench.py" "$@"
