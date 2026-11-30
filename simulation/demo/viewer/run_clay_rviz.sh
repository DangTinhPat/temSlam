#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "$0")/../../.." && pwd)"
ros_env="/home/dvt/micromamba/envs/wheel-leg-ros"
source "$ros_env/setup.bash"
export CONDA_PREFIX="$ros_env"
export LD_LIBRARY_PATH="$ros_env/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
two_sided=0
if [[ "${1:-}" == --two-sided ]]; then
  two_sided=1
  shift
fi
if [[ $# != 1 || ! -f "$1" ]]; then
  echo "Usage: $0 [--two-sided] MESH.stl" >&2
  exit 2
fi
mesh="$1"
scratch="$(mktemp -d)"
config="$scratch/mesh.rviz"
bridge_pid=''
cleanup() {
  if [[ -n "$bridge_pid" ]]; then
    kill "$bridge_pid" 2>/dev/null || true
    wait "$bridge_pid" 2>/dev/null || true
  fi
  rm -f "$config" "$scratch/display.stl"
  rmdir "$scratch"
}
trap cleanup EXIT
python - "$root/simulation/demo/viewer/clay.rviz" "$mesh" "$config" <<'PY'
import json, sys
from pathlib import Path
import yaml
config = yaml.safe_load(Path(sys.argv[1]).read_text())
info = Path(sys.argv[2]).with_suffix('.json')
if info.is_file():
    bounds = json.loads(info.read_text()).get('bounds_m')
    if bounds:
        view = config['Visualization Manager']['Views']['Current']
        view['Focal Point'] = dict(zip('XYZ', [(a+b)/2 for a, b in zip(*bounds)]))
        view['Distance'] = max(.3, 2*sum((b-a)**2 for a, b in zip(*bounds))**.5)
        view['Name'] = 'Reconstructed surface'
Path(sys.argv[3]).write_text(yaml.safe_dump(config))
PY
if (( two_sided )); then
  python - "$mesh" "$scratch/display.stl" <<'PY'
import sys
import numpy as np
import trimesh

mesh = trimesh.load(sys.argv[1], force='mesh', process=False)
faces = np.vstack((mesh.faces, mesh.faces[:, [0, 2, 1]]))
trimesh.Trimesh(vertices=mesh.vertices, faces=faces, process=False).export(sys.argv[2])
PY
  mesh="$scratch/display.stl"
fi
python "$root/simulation/demo/viewer/rviz_bridge.py" "$mesh" &
bridge_pid=$!
rviz2 -d "$config"
