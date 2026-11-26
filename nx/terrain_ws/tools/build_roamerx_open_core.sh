set -e
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH
source /opt/ros/humble/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL=2
export MAKEFLAGS=-j2
repo=/home/robot/project_code/official_repos/genisom_roamerx_open
probe=/home/robot/project_code/official_repos/terrain_ws/evidence/roamerx_open_core_20261112
mkdir -p "$probe"
python3 - <<'PY'
from pathlib import Path
import hashlib,json,os
p=Path('/home/robot/project_code/official_repos/genisom_roamerx_open')
out=Path('/home/robot/project_code/official_repos/terrain_ws/evidence/roamerx_open_core_20261112')
for key in ['AMENT_PREFIX_PATH','CMAKE_PREFIX_PATH','LD_LIBRARY_PATH']:
 assert '/opt/robot' not in os.environ.get(key,''),key
manifest={str(q.relative_to(p)):hashlib.sha256(q.read_bytes()).hexdigest() for q in sorted(p.rglob('*')) if q.is_file() and not any(n in q.parts for n in ['build','install','log','.git'])}
pin=out/'source_manifest.json'
if pin.exists():assert json.loads(pin.read_text())==manifest,'SOURCE_BASELINE_CHANGED'
else:pin.write_text(json.dumps(manifest,indent=2))
(out/'scope.json').write_text(json.dumps({'kind':'source build only; no robot navigation launch','source':str(p),'target':'navigo_bt_navigator and source dependencies','factory_install_modified':False,'motion_interface_built_or_started':False,'SDK_session_started':False,'motion_commands_sent':False},indent=2))
print('SOURCE_FILES='+str(len(manifest)),flush=True)
PY
cd "$repo"
colcon --log-base "$probe/log" build --base-paths "$repo/src" --build-base "$probe/build" --install-base "$probe/install" --packages-up-to navigo_bt_navigator --executor sequential --event-handlers console_cohesion+ --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
