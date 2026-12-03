"""Build-tree ROS1-free adapter. Official repository is left unchanged."""
import pathlib
import re
import shutil
import sys
src, dst = map(pathlib.Path, sys.argv[1:])
(dst / 'include').mkdir(parents=True, exist_ok=True)
h = (src / 'include/ibtc.h').read_text(encoding='utf-8-sig')
c = (src / 'src/ibtc.cpp').read_text(encoding='utf-8-sig')
names = re.findall(r'void\s+(\w+)\s*\([^;]*ros::Publisher[^;]*;', h)
names.append('CalcQuation')
for name in names:
    h = re.sub(r'void\s+' + name + r'\s*\([^;]*;', '', h)
    m = re.search(r'void\s+' + name + r'\s*\(', c)
    if m:
        begin = c.index('{', m.start())
        end, depth = begin + 1, 1
        while depth:
            depth += (c[end] == '{') - (c[end] == '}')
            end += 1
        c = c[:m.start()] + c[end:]
h = '\n'.join(line for line in h.splitlines() if not any(s in line for s in ['#include <ros/', '#include <visualization_msgs/', '#include <cv_bridge/']))
h = '#include <iostream>\n#include <pcl/common/transforms.h>\n#include <immintrin.h>\n' + h
c = c.replace('ceres::LocalParameterization *q_parameterization', 'ceres::Manifold *q_parameterization').replace('new ceres::EigenQuaternionParameterization()', 'new ceres::EigenQuaternionManifold()')
c = c.replace('for (auto iter = origin_list.end() - 1;', 'if (origin_list.empty()) return;\n  for (auto iter = origin_list.end() - 1;')
# Upstream nested parallel visual search writes a shared pair before locking.
# Protect the assignment together with all reads/pushes of that pair.
race = 'single_match_pair.second = descriptor_map_brf[useful_match_single_position[i]][j];\n                  mylock.lock();'
if c.count(race) != 1:
    raise RuntimeError('Unexpected upstream visual matching implementation')
c = c.replace(race, 'mylock.lock();\n                  single_match_pair.second = descriptor_map_brf[useful_match_single_position[i]][j];')
for path, content in [(dst / 'include/ibtc.h',h),(dst / 'ibtc.cpp',c)]:
    if not path.exists() or path.read_text()!=content:
        path.write_text(content)
target=dst / 'include/generated_64.i'
if not target.exists() or target.read_bytes()!=(src / 'include/generated_64.i').read_bytes():
    shutil.copyfile(src / 'include/generated_64.i', target)
