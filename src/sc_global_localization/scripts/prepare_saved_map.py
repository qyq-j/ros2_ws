#!/usr/bin/env python3
"""Convert a saved RGB map and geometry manifest into SC reference format."""
import argparse,json
from pathlib import Path
import numpy as np

def read(path):
 f=open(path,'rb');h={}
 while True:
  line=f.readline()
  if not line:raise ValueError('Missing DATA header')
  s=line.decode().split()
  if s:h[s[0]]=s[1:]
  if s and s[0]=='DATA':break
 offset=f.tell();f.close()
 if h['DATA']!=['binary'] or any(int(x)!=4 for x in h['SIZE']) or any(int(x)!=1 for x in h['COUNT']):raise ValueError('Requires binary interleaved 4-byte fields')
 return np.memmap(path,dtype='<f4',mode='r',offset=offset,shape=(int(h['POINTS'][0]),len(h['FIELDS'])))[:,:3]
def save(p,a):
 with open(p,'wb') as f:
  f.write(f'VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {len(a)}\nHEIGHT 1\nPOINTS {len(a)}\nDATA binary\n'.encode());f.write(np.column_stack([a,np.zeros(len(a))]).astype('<f4').tobytes())
def main():
 ap=argparse.ArgumentParser();ap.add_argument('map_dir');ap.add_argument('--leaf',type=float,default=.2);args=ap.parse_args()
 if args.leaf<=0:raise ValueError('leaf must be positive')
 root=Path(args.map_dir).resolve();out=root/'sc_reference'
 if out.exists():raise FileExistsError(f'Refusing to overwrite {out}')
 manifest=json.loads((root/'btc_geometry_reference_r30/manifest.json').read_text());out.mkdir();(out/'patches').mkdir()
 rows=[]
 for i,item in enumerate(manifest['frames']):
  # The manifest explicitly defines WORLD-frame spatial crops and their centers.
  a=read(root/'btc_geometry_reference_r30'/Path(item['cloud']).name);center=np.array(item['center'])
  name=f'{i:06d}.pcd';save(out/'patches'/name,a-center);rows.append(name+' '+' '.join(map(str,center))+' 1 0 0 0')
 (out/'poses.txt').write_text('\n'.join(rows)+'\n')
 raw=read(root/'all_downsampled_points.pcd');keys=np.empty(0,dtype=np.int64);pts=np.empty((0,3),dtype=np.float32)
 for start in range(0,len(raw),200000):
  a=raw[start:start+200000];a=a[np.isfinite(a).all(1)];ijk=np.floor(a/args.leaf).astype(np.int64)+(1<<20)
  if np.any(ijk<0) or np.any(ijk>=(1<<21)):raise ValueError('Coordinate range exceeds voxel key range')
  k=(ijk[:,0]<<42)|(ijk[:,1]<<21)|ijk[:,2]
  both=np.concatenate([keys,k]);keys,idx=np.unique(both,return_index=True);pts=np.concatenate([pts,a])[idx]
 save(out/'map.pcd',pts)
 (out/'manifest.json').write_text(json.dumps(dict(source=str(root/'all_downsampled_points.pcd'),leaf=args.leaf,points=len(pts),frames=len(rows),reference_type='aggregate_map_spatial_crops',gravity_frame='unchanged_source_map'),indent=2))
 print(json.dumps(dict(output=str(out),points=len(pts),frames=len(rows))))
if __name__=='__main__':main()
