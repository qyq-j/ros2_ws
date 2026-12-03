"""Export independent replay sessions for experimental offline iBTC evaluation.

Uses interpolated sensor-time EVO poses, not ground truth. No database or original bag
is modified. Camera transforms follow the configured FAST-LIVO2 equations.
"""
import argparse
import json
import pathlib
import sqlite3
import cv2
import numpy as np
import yaml
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs_py import point_cloud2

p = argparse.ArgumentParser()
p.add_argument('replay', type=pathlib.Path)
p.add_argument('calibration', type=pathlib.Path)
p.add_argument('--sensor-bag', type=pathlib.Path, required=True)
p.add_argument('--window', type=float, default=2.0)
a = p.parse_args()
out = a.replay / 'offline'
out.mkdir(exist_ok=False)
con = sqlite3.connect('file:' + str(next((a.replay/'outputs').glob('*.db3'))) + '?mode=ro', uri=True)
topics = {name.rsplit('/',1)[-1]:(tid,get_message(typ)) for tid,name,typ in con.execute('SELECT id,name,type FROM topics')}
def stream(name):
    tid,cls = topics[name]
    for data, in con.execute('SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp',(tid,)):
        m = deserialize_message(data,cls)
        yield m.header.stamp.sec + m.header.stamp.nanosec*1e-9,m
trajectory=np.loadtxt(a.replay/'sensor_time_poses.txt',ndmin=2)
times=trajectory[:,0];pos=trajectory[:,1:4];rot=Rotation.from_quat(trajectory[:,4:8])
if len(times)<2 or np.any(np.diff(times)<=0):raise ValueError('Invalid sensor-time trajectory')
slerp=Slerp(times,rot)
def pose(t):
    j=np.searchsorted(times,t)
    if j==0 or j==len(times) or times[j]-times[j-1]>.2: return None
    f=(t-times[j-1])/(times[j]-times[j-1])
    return slerp([t]).as_matrix()[0],pos[j-1]*(1-f)+pos[j]*f
sim=yaml.safe_load((a.replay/'parameters.yaml').read_text())['/**']['ros__parameters']
cam=yaml.safe_load((a.calibration/'camera_sim.yaml').read_text())['/laserMapping']['ros__parameters']['camera']
ex=sim['extrin_calib'];Ril=np.array(ex['extrinsic_R']).reshape(3,3);til=np.array(ex['extrinsic_T'])
Rcl=np.array(ex['Rcl']).reshape(3,3);tcl=np.array(ex['Pcl'])
Rci=Rcl@Ril.T;tci=tcl-Rci@til
fx,fy,cx,cy=[cam['cam_'+k] for k in ('fx','fy','cx','cy')]
start=times[0];images={};clouds={}
rawcon=sqlite3.connect('file:'+str(next(a.sensor_bag.glob('*.db3')))+'?mode=ro',uri=True)
rawid,rawtype=rawcon.execute("SELECT id,type FROM topics WHERE name='/sim_camera/rgb/image_raw'").fetchone()
def raw_images():
    for data, in rawcon.execute('SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp',(rawid,)):
        m=deserialize_message(data,get_message(rawtype))
        yield m.header.stamp.sec+m.header.stamp.nanosec*1e-9,m
for t,m in raw_images():
    idx=int((t-start)/a.window)
    # At most four images per submap, distributed in time.
    slot=int((t-start-idx*a.window)/(a.window/4))
    if (idx,slot) not in images: images[idx,slot]=(t,m)
for t,m in stream('cloud_effected'):
    idx=int((t-start)/a.window)
    xyz=np.array(list(point_cloud2.read_points(m,field_names=('x','y','z'),skip_nans=True).tolist()),dtype=np.float32)
    if xyz.size: clouds.setdefault(idx,[]).append(xyz.reshape(-1,3))
rows=[]
for idx,parts in sorted(clouds.items()):
    pts=np.concatenate(parts);_,sel=np.unique(np.floor(pts/.15).astype(np.int32),axis=0,return_index=True);pts=pts[sel]
    cloud=out/f'{idx:04d}.pcd'
    header=f'# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(pts)}\nDATA binary\n'
    with cloud.open('wb') as f:
        f.write(header.encode());f.write(np.column_stack((pts,np.zeros(len(pts),dtype=np.float32))).astype('<f4').tobytes())
    entries=[]
    for (ii,slot),(t,m) in sorted(images.items()):
        if ii!=idx: continue
        rt=pose(t)
        if rt is None: continue
        Rwi,twi=rt;pc=(pts-twi)@Rwi@Rci.T+tci
        front=pc[:,2]>.3;world=pts[front];pc=pc[front]
        uv=pc[:,:2]/pc[:,2:3]*[fx,fy]+[cx,cy]
        keep=(uv[:,0]>=20)&(uv[:,0]<m.width-20)&(uv[:,1]>=20)&(uv[:,1]<m.height-20)
        uv=uv[keep];world=world[keep];depth=pc[keep,2]
        if len(uv)<10: continue
        # Z buffer avoids lifting a corner onto a surface hidden behind another.
        order=np.argsort(depth);pixel=np.rint(uv[order]).astype(int)
        _,unique=np.unique(pixel,axis=0,return_index=True);selected=order[unique]
        uv=uv[selected];world=world[selected]
        if m.encoding not in ('rgb8','bgr8','mono8'): raise ValueError(m.encoding)
        channels=1 if m.encoding=='mono8' else 3
        raw=np.frombuffer(m.data,dtype=np.uint8).reshape(m.height,m.step)[:,:m.width*channels]
        image=raw.reshape(m.height,m.width,channels).squeeze()
        gray=image if channels==1 else cv2.cvtColor(image,cv2.COLOR_RGB2GRAY if m.encoding=='rgb8' else cv2.COLOR_BGR2GRAY)
        corners=cv2.goodFeaturesToTrack(gray,300,.01,10,useHarrisDetector=True)
        if corners is None: continue
        corners=corners[:,0,:];margin=(corners[:,0]>=20)&(corners[:,0]<m.width-20)&(corners[:,1]>=20)&(corners[:,1]<m.height-20);corners=corners[margin]
        distances,near=cKDTree(uv).query(corners);ok=distances<=2.0
        corners=corners[ok];lifted=world[near[ok]]
        png=out/f'{idx:04d}_{slot}.png';txt=png.with_suffix('.txt')
        cv2.imwrite(str(png),gray);np.savetxt(txt,np.column_stack((corners,lifted)),fmt='%.9g')
        entries.append({'image':png.name,'keypoints':txt.name,'count':len(corners),'stamp':t})
    rows.append({'id':idx,'cloud':cloud.name,'points':len(pts),'images':entries})
    print(idx,len(pts),sum(e['count'] for e in entries),flush=True)
(out/'manifest.json').write_text(json.dumps({'frames':rows,'calibration':str(a.replay/'parameters.yaml'),'sensor_bag':str(a.sensor_bag),'window':a.window,'pose_note':'Interpolated sensor-time LIO trajectory and original raw images. Not independent ground truth.'},indent=2))
# Simple whitespace manifest for the C++ evaluator (paths here contain no spaces).
with (out/'frames.txt').open('w') as f:
    for row in rows:
        f.write(f"{out/row['cloud']} {len(row['images'])}\n")
        for e in row['images']: f.write(f"{out/e['image']} {out/e['keypoints']} {e['stamp']:.9f}\n")
con.close();rawcon.close()
print('EXPORTED',out,flush=True)
