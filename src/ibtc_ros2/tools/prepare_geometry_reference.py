"""Build geometry-only reference submaps from a saved RGB PCD and its trajectory.
No historical images are fabricated. This enables BTC+ICP, not visual iBTC.
"""
import argparse
import json
import pathlib
import numpy as np
from scipy.spatial import cKDTree

p=argparse.ArgumentParser();p.add_argument('--map',required=True,type=pathlib.Path)
p.add_argument('--trajectory',required=True,type=pathlib.Path);p.add_argument('--output',required=True,type=pathlib.Path)
p.add_argument('--voxel',type=float,default=.2);p.add_argument('--radius',type=float,default=18.)
a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
meta={}
with a.map.open('rb') as f:
    while True:
        line=f.readline()
        if not line:raise ValueError('Invalid PCD')
        bits=line.decode().split()
        if bits:meta[bits[0]]=bits[1:]
        if line.startswith(b'DATA '):offset=f.tell();break
if meta['DATA']!=['binary'] or meta['FIELDS']!=['x','y','z','rgb'] or meta['SIZE']!=['4']*4:
    raise ValueError('Expected native binary XYZRGB PCD')
points=np.memmap(a.map,dtype='<f4',mode='r',offset=offset,shape=(int(meta['POINTS'][0]),4))
# Chunked voxelization avoids PCL int32 voxel-index overflow.
parts=[]
for i in range(0,len(points),1000000):
    xyz=np.array(points[i:i+1000000,:3]);xyz=xyz[np.isfinite(xyz).all(1)]
    _,ids=np.unique(np.floor(xyz/a.voxel).astype(np.int64),axis=0,return_index=True);parts.append(xyz[ids])
xyz=np.concatenate(parts);_,ids=np.unique(np.floor(xyz/a.voxel).astype(np.int64),axis=0,return_index=True);xyz=xyz[ids]
tree=cKDTree(xyz);trajectory=np.loadtxt(a.trajectory,ndmin=2)
selected=[];last=None
for row in trajectory:
    pos=row[1:4]
    if not np.isfinite(pos).all():continue
    if last is None or np.linalg.norm(pos-last)>=5:
        if not selected or min(np.linalg.norm(pos-q) for q in selected)>=4:
            selected.append(pos);last=pos
entries=[]
for center in selected:
    ids=tree.query_ball_point(center,a.radius)
    if len(ids)<500:continue
    cloud=a.output/f'{len(entries):04d}.pcd';pts=xyz[ids]
    with cloud.open('wb') as f:
        f.write(f'VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {len(pts)}\nHEIGHT 1\nPOINTS {len(pts)}\nDATA binary\n'.encode())
        f.write(np.column_stack((pts,np.zeros(len(pts)))).astype('<f4').tobytes())
    entries.append({'cloud':str(cloud.resolve()),'points':len(pts),'center':center.tolist()})
    print('SUBMAP',len(entries),len(pts),flush=True)
if not entries:raise ValueError('No usable reference submaps')
(a.output/'frames.txt').write_text(''.join(e['cloud']+' 0\n' for e in entries))
(a.output/'manifest.json').write_text(json.dumps({'mode':'geometry_only_BTC_ICP','source_map':str(a.map),'source_trajectory':str(a.trajectory),'voxel':a.voxel,'radius':a.radius,'global_points':len(xyz),'frames':entries,'limitation':'Spatial crops from aggregate map, not original scan windows. No historical image descriptors; live validation required.'},indent=2))
print('READY',a.output/'frames.txt',flush=True)
