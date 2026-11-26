set -e
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH
source /opt/ros/humble/setup.bash
probe=/home/robot/project_code/official_repos/terrain_ws/evidence/roamerx_open_core_20261112
source "$probe/install/setup.bash"
export CMAKE_BUILD_PARALLEL_LEVEL=4
export MAKEFLAGS=-j4
python3 - <<'PY'
from pathlib import Path
import hashlib,json,shutil,subprocess
root=Path('/home/robot/project_code/official_repos')
probe=root/'terrain_ws/evidence/roamerx_open_core_20261112'
repo=root/'genisom_roamerx_open';source=repo/'src/navigation/src/navigo_collision_monitor'
prefix='src/navigation/src/navigo_collision_monitor/'
baseline=json.loads((probe/'source_manifest.json').read_text())
for n,h in baseline.items():
 if n.startswith(prefix):assert hashlib.sha256((repo/n).read_bytes()).hexdigest()==h,n
patch=root/'terrain_ws/tools/roamerx_collision_freshness.patch';patch_sha=hashlib.sha256(patch.read_bytes()).hexdigest()
dest=probe/'guard_source/navigo_collision_monitor';state=probe/'guard_patch_state.json'
if dest.exists():
 saved=json.loads(state.read_text());assert saved['patch_sha256']==patch_sha
 assert all(hashlib.sha256((dest/n).read_bytes()).hexdigest()==h for n,h in saved['patched_files_sha256'].items())
else:
 dest.parent.mkdir(exist_ok=True);shutil.copytree(source,dest)
 subprocess.run(['patch','--batch','--forward','-p1','-i',str(patch)],cwd=dest,check=True)
 saved={'patch_sha256':patch_sha,'source':str(source),'copy':str(dest),
  'original_source_preserved':True,'factory_install_modified':False,
  'patched_files_sha256':{str(p.relative_to(dest)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(dest.rglob('*')) if p.is_file()}}
 state.write_text(json.dumps(saved,indent=2))
print('PATCH_READY='+patch_sha,flush=True)
PY
colcon --log-base "$probe/guard_log" build --base-paths "$probe/guard_source" --build-base "$probe/guard_build" --install-base "$probe/guard_install" --packages-select navigo_collision_monitor --executor sequential --event-handlers console_cohesion+ --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
