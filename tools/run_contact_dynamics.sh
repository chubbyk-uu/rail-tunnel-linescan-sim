#!/usr/bin/env bash
# Physics-only contact validation. No OptiX startup and no camera images.
set -euo pipefail
repo=$(cd "$(dirname "$0")/.." && pwd)
[[ $# == 3 ]] || { echo 'usage: run_contact_dynamics.sh SESSION CONFIG WORLD' >&2; exit 2; }
export SSB_SESSION=$(realpath -m "$1") SSB_CONFIG=$(realpath "$2") SSB_WORLD=$(realpath "$3")
export SSB_DYNAMICS_ONLY=1 SSB_EXIT_AFTER_DYNAMICS=1 GZ_PARTITION="ssb_contact_$$"
iterations=$(python3 - "$SSB_CONFIG" <<'PY'
import sys,yaml,math
c=yaml.safe_load(open(sys.argv[1]));m=c['motion'];print(math.ceil((c['contact'].get('settle_s',2)+m.get('distance_stop',{}).get('timeout_s',m['profile'][-1][0]))/m['sample_period_s'])+2)
PY
)
bash "$repo/tools/ssb_runtime.sh" bash -c '
 source /opt/ros/jazzy/setup.bash
 source "$1/install/setup.bash"
 export GZ_SIM_SYSTEM_PLUGIN_PATH="$1/install/ssb_gazebo/lib${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
 python3 -m ssb_tools.physical_world check --config "$SSB_CONFIG" --world "$SSB_WORLD" >/dev/null || { echo "physical world check failed; see: python3 -m ssb_tools.physical_world check --config $SSB_CONFIG --world $SSB_WORLD" >&2; exit 2; }
 gz sim -s -r -v 3 --iterations "$2" "$SSB_WORLD"
' _ "$repo" "$iterations"
python3 - "$SSB_SESSION" <<'PY'
import sys,json
from pathlib import Path
s=json.loads(Path(sys.argv[1]+'_dynamics/summary.json').read_text())
assert s['complete'];print(json.dumps(s))
PY
