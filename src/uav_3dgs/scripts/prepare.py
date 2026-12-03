#!/usr/bin/env python3
"""Build a standalone COLMAP-text + initial PLY dataset, without COLMAP Mapper."""
import argparse,json,hashlib,shutil,heapq,struct,sys
from pathlib import Path
import cv2
import numpy as np
from gs_geometry import atomic_json,write_ply


def prepare(session,output,leaf=.08,max_points=80000,min_views=20):
    session=Path(session).expanduser().resolve();output=Path(output).expanduser().resolve()
    meta=json.loads((session/'capture.json').read_text())
    if meta['format']!='uav_3dgs_capture_v1' or meta['state']!='STOPPED' or not meta['frontend_verified']:
        raise ValueError('Capture must be STOPPED with verified frontend calibration; FAULT/live sessions are refused')
    if leaf<=0 or not 100<=max_points<=1000000:raise ValueError('invalid initialization density/point budget')
    rows=[json.loads(x) for x in (session/'frames.jsonl').read_text().splitlines() if x.strip()]
    if len(rows)!=meta['frames'] or len(rows)<min_views:raise ValueError(f'Need at least {min_views} complete views; got {len(rows)}')
    # All file paths must stay inside the selected capture root.
    def child(rel):
        q=(session/rel).resolve()
        if not q.is_relative_to(session):raise ValueError('capture path escapes session')
        return q
    voxels={};heap=[];poses=[];ids=set();max_dt=0
    for r in rows:
        if r['id'] in ids:raise ValueError('duplicate image ID')
        ids.add(r['id']);dt=abs(r['image_pose_dt_ns']);max_dt=max(max_dt,dt)
        if dt>meta['sync_tolerance_ns']:raise ValueError('image/pose timestamp mismatch')
        image=child('images/'+r['image']);im=cv2.imread(str(image))
        if im is None or im.shape[:2]!=(meta['height'],meta['width']):raise ValueError('missing/corrupt image '+str(image))
        with np.load(child(r['frame_file']),allow_pickle=False) as data:
            xyz=data['world_xyz'];rgb=data['rgb']
            R=data['R_camera_world'];t=data['t_camera_world']
            if not np.isfinite(xyz).all() or xyz.shape!=(len(rgb),3):raise ValueError('invalid seed point array')
            if not np.allclose(R.T@R,np.eye(3),atol=1e-5) or np.linalg.det(R)<.999:raise ValueError('invalid camera rotation')
            q=np.asarray(r['q_camera_world_wxyz']);from scipy.spatial.transform import Rotation
            if not np.allclose(Rotation.from_quat(np.roll(q,-1)).as_matrix(),R,atol=1e-6) or not np.allclose(r['t_camera_world'],t,atol=1e-6):raise ValueError('journal/frame pose mismatch')
            # Same-frame positive-depth and reprojection check catches inversions/coordinate errors.
            cam=xyz@R.T+t
            fx,fy,cx,cy=meta['intrinsics'];uv=np.column_stack((fx*cam[:,0]/cam[:,2]+cx,fy*cam[:,1]/cam[:,2]+cy))
            visible=(cam[:,2]>.299)&(uv[:,0]>=0)&(uv[:,0]<meta['width'])&(uv[:,1]>=0)&(uv[:,1]<meta['height'])
            if len(cam)==0 or visible.mean()<.99:raise ValueError('seed/camera reprojection audit failed')
            keys=np.floor(xyz/leaf).astype(np.int64)
            for key,x,c in zip(keys,xyz,rgb):
                # Deterministic bottom-k voxel hashes sample the WHOLE trajectory with bounded memory.
                k=tuple(map(int,key))
                if k in voxels:continue
                priority=int.from_bytes(hashlib.blake2b(struct.pack('<qqq',*k),digest_size=8).digest(),'little')
                if len(voxels)>=max_points:
                    if priority>=-heap[0][0]:continue
                    _,old=heapq.heappop(heap);del voxels[old]
                voxels[k]=(x.copy(),c.copy());heapq.heappush(heap,(-priority,k))
        poses.append((r,image))
    if len(voxels)<100:raise ValueError('not enough visible colored initialization points')
    centers=[]
    from scipy.spatial.transform import Rotation
    for r,_ in poses:
        R=Rotation.from_quat(np.roll(r['q_camera_world_wxyz'],-1)).as_matrix()
        centers.append(-R.T@np.asarray(r['t_camera_world']))
    centers=np.asarray(centers);baseline_radius=float(np.max(np.linalg.norm(centers-centers.mean(axis=0),axis=1)))
    if baseline_radius<.1:raise ValueError('insufficient translation baseline; move around the scene, not only rotate')
    if output.exists():raise ValueError('Output exists; use a NEW output directory')
    if output==session or session.is_relative_to(output):raise ValueError('output must not contain capture input')
    output.mkdir(parents=True);(output/'images').mkdir();sparse=output/'sparse/0';sparse.mkdir(parents=True)
    fx,fy,cx,cy=meta['intrinsics']
    (sparse/'cameras.txt').write_text(f"# CAMERA_ID MODEL WIDTH HEIGHT PARAMS\n1 PINHOLE {meta['width']} {meta['height']} {fx:.12g} {fy:.12g} {cx:.12g} {cy:.12g}\n")
    with (sparse/'images.txt').open('w') as f:
        f.write('# IMAGE_ID QW QX QY QZ TX TY TZ CAMERA_ID NAME\n')
        for r,image in poses:
            shutil.copy2(image,output/'images'/image.name)
            v=r['q_camera_world_wxyz']+r['t_camera_world']
            f.write(str(r['id'])+' '+' '.join(f'{x:.12g}' for x in v)+' 1 '+image.name+'\n\n')
    xyz=np.array([v[0] for v in voxels.values()],dtype=np.float32);rgb=np.array([v[1] for v in voxels.values()],dtype=np.uint8)
    write_ply(sparse/'points3D.ply',xyz,rgb)
    with (sparse/'points3D.txt').open('w') as f:
        f.write('# POINT3D_ID X Y Z R G B ERROR TRACK[]\n')
        for i,(x,c) in enumerate(zip(xyz,rgb),1):f.write(str(i)+' '+' '.join(f'{v:.9g}' for v in x)+' '+' '.join(str(int(v)) for v in c)+' 0\n')
    # PLY is deliberately initialization data, not a trained Gaussian model or a COLMAP matching database.
    audit=dict(format='COLMAP-text/PINHOLE',capture=str(session),images=len(rows),seed_points=len(xyz),
               max_pairing_error_ms=max_dt/1e6,camera_baseline_radius_m=baseline_radius,initialization_leaf_m=leaf,point_budget=max_points,
               camera_pose_convention='world_to_camera optical, Hamilton quaternion wxyz',
               global_optimization='none; continuous FAST-LIVO2 post-VIO',
               capture_manifest_sha256=hashlib.sha256((session/'capture.json').read_bytes()).hexdigest(),
               training_tested=False)
    atomic_json(output/'dataset_audit.json',audit)
    print(json.dumps(audit,ensure_ascii=False,indent=2));print('DATASET='+str(output))
    return audit


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('session_dir');p.add_argument('--output',required=True)
    p.add_argument('--leaf',type=float,default=.08);p.add_argument('--max-points',type=int,default=80000);p.add_argument('--min-views',type=int,default=20)
    a=p.parse_args()
    try:prepare(a.session_dir,a.output,a.leaf,a.max_points,a.min_views)
    except (ValueError,OSError,KeyError) as e:sys.exit('Dataset preparation failed: '+str(e))
if __name__=='__main__':main()
