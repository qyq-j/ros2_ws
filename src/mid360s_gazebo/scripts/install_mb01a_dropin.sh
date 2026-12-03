#!/usr/bin/env bash
# Safe offline scan-plugin update; preserve original Mid360S visuals.
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MODEL_ROOT="/home/px4ros/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models"
SRC="$ROOT/templates/mb01a_mid360s_dropin.sdf"
DST="$MODEL_ROOT/mid360s/model.sdf"
AIRCRAFT="$MODEL_ROOT/MB-01A/MB-01A.sdf"

if pgrep -x gzserver >/dev/null 2>&1; then
  echo 'ERROR: Stop all Gazebo gzserver instances before model replacement.' >&2
  pgrep -af gzserver >&2 || true
  exit 2
fi
for f in "$SRC" "$DST" "$AIRCRAFT"; do
  if [[ ! -f "$f" ]]; then echo "ERROR: Missing $f" >&2; exit 2; fi
done
set +u
source /opt/ros/humble/setup.bash
source /home/px4ros/ros2_ws/install/setup.bash
set -u
PLUGIN="$(ros2 pkg prefix mid360s_gazebo)/lib/libmid360s_gazebo_plugin.so"
if [[ ! -f "$PLUGIN" ]]; then echo "ERROR: Missing compiled plugin: $PLUGIN" >&2; exit 2; fi

python3 - "$SRC" "$DST" "$AIRCRAFT" <<'PY'
import sys, xml.etree.ElementTree as ET
src, dst, aircraft = sys.argv[1:]
def model(path):
    node = ET.parse(path).getroot().find('model')
    if node is None: raise SystemExit(f'ERROR: Missing model in {path}')
    return node
new, old, mb = model(src), model(dst), model(aircraft)
assert new.get('name') == old.get('name') == 'mid360s', 'Model name mismatch'
assert new.find("link[@name='mid360s']") is not None, 'Replacement link missing'
assert old.find("link[@name='mid360s']") is not None, 'Original link differs'
assert any(i.findtext('uri') == 'model://mid360s' for i in mb.findall('include')), 'MB-01A include missing'
assert not new.findall('joint'), 'Unexpected joint in replacement'
assert new.find("link/sensor[@name='laser']") is None, 'Old ray sensor still present'
assert new.find("link/sensor[@name='imu_sensor']") is not None, 'IMU missing'
assert len(new.findall("link/visual")) == 56, 'Detailed visual source incomplete'
assert new.find("link/visual[@name='optical_blue_dome']") is not None, 'Optical dome missing'
plugin = new.find("plugin[@name='mid360s_livox_ros2']")
assert plugin is not None and plugin.get('filename') == 'libmid360s_gazebo_plugin.so', 'Plugin missing'
assert plugin.findtext('link_name') == 'mid360s' and plugin.findtext('xfer_format') == '1', 'Plugin mismatch'
print('PASS: MB-01A include, model link, IMU and Livox plugin validated.')
PY

# Prepare a minimally modified copy of the INSTALLED model.
# Detailed appearance stays untouched; only older two-primitive box models
# receive the exact original Mid360S visual set from the canonical template.
STAGE="$(mktemp "${DST}.new.XXXXXX")"
trap 'rm -f -- "$STAGE"' EXIT
python3 "$ROOT/scripts/merge_mid360s_scan.py" \
  --source "$SRC" --existing "$DST" --output "$STAGE"

if cmp -s -- "$STAGE" "$DST"; then
  echo 'Already up to date; visual geometry and sensor model unchanged.'
  exit 0
fi
BACKUP="$DST.bak.$(date +%Y%m%d_%H%M%S)"
if [[ -e "$BACKUP" ]]; then echo "ERROR: Backup already exists: $BACKUP" >&2; exit 2; fi
cp -a -- "$DST" "$BACKUP"
chmod --reference="$DST" "$STAGE"
mv -f -- "$STAGE" "$DST"
trap - EXIT

echo "SUCCESS: Updated Mid360S scan plugin and verified appearance in $DST"
echo "BACKUP: $BACKUP"
echo "PLUGIN: $PLUGIN"
echo 'NEW: /livox/lidar (CustomMsg), /livox/imu (Imu).'
echo 'WARNING: adapt old LaserScan / PointCloud2 consumers before any flight.'
