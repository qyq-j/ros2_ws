#!/usr/bin/env python3
"""SC/GICP initialization for standalone tracking or an EGO scene."""
import os, sys, json, time, tempfile, subprocess, concurrent.futures, signal, shutil, csv
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from std_msgs.msg import String, Bool, Empty
from geometry_msgs.msg import PoseStamped
from message_filters import Subscriber, ApproximateTimeSynchronizer
from sensor_msgs_py import point_cloud2
from cloud_utils import load_pcd, make_msg
from scene_support import load_reference, rigid, same_binding, valid_context
from ament_index_python.packages import get_package_prefix
ROOT=Path(get_package_prefix('sc_global_localization'))/'lib/sc_global_localization'

def down(a,leaf):
 a=a[np.isfinite(a).all(1)]
 _,idx=np.unique(np.floor(a/leaf).astype(np.int64),axis=0,return_index=True)
 return a[idx]
def save(path,a):
 with open(path,'wb') as f:
  f.write((f'VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {len(a)}\nHEIGHT 1\nPOINTS {len(a)}\nDATA binary\n').encode())
  f.write(np.column_stack((a,np.zeros(len(a)))).astype('<f4').tobytes())


def consistent_offset(offset, reference):
 if reference is None:
  return False
 translation = np.linalg.norm(offset[:3, 3] - reference[:3, 3])
 rotation = Rotation.from_matrix(offset[:3, :3] @ reference[:3, :3].T).magnitude()
 return translation < .5 and rotation < .15


def alignment_score(points, tree):
 distances, _ = tree.query(points)
 inliers = distances[distances < .75]
 overlap = float(np.mean(distances < .3))
 mse = float(np.mean(inliers**2)) if len(inliers) else float('inf')
 return overlap, mse


def passes_quality(overlap, mse):
 return overlap >= .65 and mse <= .1


def verify_nearby(points, seed, tree):
 """Refine a known hypothesis against the cached map with bounded ICP."""
 query = down(points, .2)
 query = query[np.hypot(query[:, 0], query[:, 1]) <= 40.]
 if len(query) < 30:
  return None
 pose = seed.copy()
 for _ in range(12):
  transformed = query @ pose[:3, :3].T + pose[:3, 3]
  distances, indices = tree.query(transformed, distance_upper_bound=.75)
  inliers = np.isfinite(distances)
  if np.count_nonzero(inliers) < 30:
   return None
  source = transformed[inliers]
  target = tree.data[indices[inliers]]
  source_center = source.mean(axis=0)
  target_center = target.mean(axis=0)
  u, _, vt = np.linalg.svd((source - source_center).T @ (target - target_center))
  rotation = vt.T @ u.T
  if np.linalg.det(rotation) < 0:
   vt[-1] *= -1
   rotation = vt.T @ u.T
  translation = target_center - rotation @ source_center
  pose[:3, :3] = rotation @ pose[:3, :3]
  pose[:3, 3] = rotation @ pose[:3, 3] + translation
  if np.linalg.norm(translation) < .001 and Rotation.from_matrix(rotation).magnitude() < .001:
   break
 return pose

class Online(Node):
 def __init__(self):
  super().__init__('sc_global_localizer')
  home=Path.home()
  def param(k,v):return self.declare_parameter(k,v).value
  self.ref=param('reference_dir','')
  self.mapfile=param('map_pcd','')
  if not self.ref or not self.mapfile:raise ValueError('reference_dir and map_pcd are required')
  self.frame=param('map_frame','map')
  self.scene_required=bool(param('scene_context_required',False))
  self.scene_context=None;self.context_receipt=0.;self.future_context=None
  self.scene_manifest=None;self.scene_directory=None
  if self.scene_required:
   self.scene_directory=param('scene_directory','')
   _,directory,self.scene_manifest=load_reference(self.scene_directory)
   if Path(self.ref).resolve()!=directory or Path(self.mapfile).resolve()!=(directory/'map.pcd').resolve() or self.frame!='inspection_map':
    raise ValueError('Scene SC must use its bound reference and inspection_map frame')
  self.managed=bool(param('managed_mode',False));self.search_enabled=not self.managed
  self.scene_owned_search=bool(param('scene_owned_search',False))
  self.scene_floor_ns=0
  if self.scene_owned_search and not (self.scene_required and self.managed):
   raise ValueError('Scene-owned search requires managed map-bound scene mode')
  self.nearby_confirmation = bool(param('nearby_confirmation', True))
  self.verify_anchor = None
  self.epoch=0;self.future_epoch=0;self.future_stamp=None;self.last_input_stamp=None;self.last_input_frame=None
  self.debug_dir=Path(param('debug_dir',str(home/'.ros/sc_global_localization')))
  self.debug_dir.mkdir(parents=True,exist_ok=True)
  self.n=int(param('query_frames',10)); self.timeout=float(param('timeout_seconds',25.0))
  if self.n<1:raise ValueError('query_frames must be positive')
  self.cc_alpha=float(param('cc_alpha',0.4))
  self.ring_top=int(param('ring_top',80))
  self.coarse_radius=float(param('coarse_radius_m',25.0))
  self.fine_radius=float(param('fine_radius_m',10.0))
  self.regions=int(param('candidate_regions',6))
  self.region_separation=float(param('region_separation',8.0))
  self.seed_step=float(param('seed_translation_step',2.0))
  self.sc_guard=float(param('proposal_max_distance',0.7))
  if not 1<=self.regions<=12 or self.region_separation<=0 or self.seed_step<=0 or not 0<=self.sc_guard<=1:raise ValueError('Invalid candidate search parameters')
  self.search_summary=[]
  self.leaf=float(param('query_leaf',0.05))
  if self.leaf<=0 or self.timeout<=0:raise ValueError('query_leaf and timeout_seconds must be positive')
  self.tmp=tempfile.TemporaryDirectory(prefix='sc_online_');self.work=Path(self.tmp.name)
  self.map=down(load_pcd(self.mapfile),.2);self.tree=cKDTree(self.map)
  qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
  self.global_offset=self.create_publisher(PoseStamped,'/sc/global_offset',10)
  if self.scene_required:
   self.verified_result=self.create_publisher(String,'/sc/verified_result',qos)
   self.context_sub=self.create_subscription(String,'/inspection_scene/localization_context',self.on_scene_context,qos)
  self.search_sub=self.create_subscription(Bool,'/sc/search_enabled',self.search_control,qos)
  self.reset_sub=self.create_subscription(Empty,'/sc/reset_search',lambda m:self.reset_search(),10)
  self.status=self.create_publisher(String,'/sc/status',qos)
  self.pubs={name:self.create_publisher(PointCloud2,'/sc/'+name,qos) for name in ['map','query_aligned','query_raw','candidate_regions']}
  self.pool=concurrent.futures.ThreadPoolExecutor(max_workers=1);self.future=None;self.frames=[];self.seq=0;self.good=0;self.offset=None
  self.c=Subscriber(self,PointCloud2,param('cloud_topic','/btc/body_cloud'))
  self.o=Subscriber(self,Odometry,param('odom_topic','/btc/odom'))
  self.sync=ApproximateTimeSynchronizer([self.c,self.o],20,.002);self.sync.registerCallback(self.pair)
  self.timer=self.create_timer(.2,self.tick);self.last=time.monotonic();self.last_stale=0
  self.say('READY',detail='managed global initialization/recovery' if self.managed else 'waiting for synchronized cloud/odom; diagnostic only')
  self.draw('map',self.map,(150,150,150))
 def say(self,state,**kw):
  msg=String();msg.data=json.dumps(dict(state=state,query=self.seq,diagnostic_only=not self.managed,**kw));self.status.publish(msg);self.get_logger().info(msg.data)
 def draw(self,name,pts,color):self.pubs[name].publish(make_msg(pts,color,self.frame,self.get_clock().now().to_msg()))
 def reset_search(self):
  self.epoch+=1;self.frames.clear();self.good=0;self.offset=None;self.verify_anchor=None
 def on_scene_context(self,m):
  try:
   context=json.loads(m.data)
   if not valid_context(context,self.scene_manifest):raise ValueError('SC_CONTEXT_MAP_OR_BACKEND_MISMATCH')
   changed=self.scene_context is None or not same_binding(context,self.scene_context)
   if self.scene_owned_search:
    changed=changed or time.monotonic()-self.context_receipt>=1. or self.search_enabled!=context['eligible']
   if changed:
    self.reset_search()
    if self.scene_owned_search:self.scene_floor_ns=self.get_clock().now().nanoseconds
   self.scene_context=context;self.context_receipt=time.monotonic()
   if self.scene_owned_search and (changed or self.search_enabled!=context['eligible']):
    self.search_enabled=context['eligible']
    self.say('SEARCH_ENABLED' if self.search_enabled else 'SEARCH_PAUSED',detail='scene-owned search gate')
  except (ValueError,KeyError,TypeError):
   if self.scene_context is not None or self.search_enabled:
    self.scene_context=None;self.reset_search()
    if self.scene_owned_search:
     self.search_enabled=False;self.say('SEARCH_PAUSED',detail='invalid scene context')
 def scene_eligible(self):
  return (not self.scene_required or (self.scene_context is not None and self.scene_context['eligible']
          and time.monotonic()-self.context_receipt<1.))
 def search_control(self,m):
  if not self.managed or getattr(self,'scene_owned_search',False):return
  if self.search_enabled!=m.data:
   self.search_enabled=m.data;self.reset_search()
   self.say('SEARCH_ENABLED' if m.data else 'SEARCH_PAUSED')
 def publish_offset(self,T):
  m=PoseStamped();m.header.frame_id=self.frame;m.header.stamp=self.future_stamp
  m.pose.position.x=float(T[0,3]);m.pose.position.y=float(T[1,3]);m.pose.position.z=float(T[2,3])
  q=Rotation.from_matrix(T[:3,:3]).as_quat();m.pose.orientation.x=float(q[0]);m.pose.orientation.y=float(q[1]);m.pose.orientation.z=float(q[2]);m.pose.orientation.w=float(q[3]);self.global_offset.publish(m)
 def pair(self,c,o):
  self.last=time.monotonic()
  stamp=o.header.stamp.sec*1000000000+o.header.stamp.nanosec
  if self.scene_owned_search and (not self.search_enabled or stamp<=self.scene_floor_ns):return
  if self.last_input_stamp is not None and (stamp<self.last_input_stamp or o.header.frame_id!=self.last_input_frame):self.reset_search()
  elif stamp == self.last_input_stamp:
   return
  self.last_input_stamp=stamp;self.last_input_frame=o.header.frame_id
  if not self.search_enabled or not self.scene_eligible():return
  if self.future is not None:return
  if self.scene_required and (c.header.frame_id!=o.child_frame_id or o.header.frame_id!='ego_map' or o.child_frame_id!='body'):
   self.reset_search();self.say('REJECTED_INPUT',detail='unexpected scene cloud/odometry frames');return
  data=point_cloud2.read_points(c,field_names=('x','y','z'),skip_nans=True)
  pts=np.column_stack([data[k] for k in ['x','y','z']]) if isinstance(data,np.ndarray) and data.dtype.names else np.array(list(data),dtype=float).reshape(-1,3)
  if not len(pts):return
  q=o.pose.pose.orientation;p=o.pose.pose.position
  T=np.eye(4);T[:3,:3]=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix();T[:3,3]=[p.x,p.y,p.z]
  if not self.frames:self.window_first_stamp=c.header.stamp.sec*1000000000+c.header.stamp.nanosec
  self.frames.append((T,pts))
  if len(self.frames)<self.n:return
  anchor=np.linalg.inv(T);chunks=[]
  for pose,a in self.frames:
   d=anchor@pose;chunks.append(a@d[:3,:3].T+d[:3,3])
  a=down(np.concatenate(chunks),self.leaf);self.frames.clear();self.seq+=1
  yaw=np.arctan2(T[1,0],T[0,0]);A=np.eye(4);A[:3,:3]=Rotation.from_euler('z',-yaw).as_matrix()@T[:3,:3]
  # Odom world-up is the gravity reference; no extra LiDAR mounting rotation.
  a=a@A[:3,:3].T
  self.draw('query_aligned',np.empty((0,3)),(0,220,255))
  self.future_epoch=self.epoch;self.future_stamp=c.header.stamp
  self.future_context=dict(self.scene_context) if self.scene_context else {}
  self.future_odom_frame=o.header.frame_id;self.future_body_frame=o.child_frame_id
  prior = self.verify_anchor if self.managed and self.nearby_confirmation and 0 < self.good < 3 else None
  self.say('MATCHING',points=len(a),search_method='LOCAL_VERIFY' if prior is not None else 'FULL_SEARCH')
  self.future=self.pool.submit(self.run,a,A,T.copy(),prior,self.offset)
 def publish_verified(self,offset,overlap,mse,candidate):
  stamp=self.future_stamp.sec*1000000000+self.future_stamp.nanosec
  payload=dict(schema=1,context=self.future_context,source_stamp_ns=stamp,query_id=self.seq,
               first_stamp_ns=self.window_first_stamp,confirmations=self.good,
               overlap=overlap,mse=mse,ambiguous=False,map_frame=self.frame,
               odom_frame=self.future_odom_frame,body_frame=self.future_body_frame,
               map_from_odom=rigid(offset).tolist(),candidate=candidate)
  self.verified_result.publish(String(data=json.dumps(payload,allow_nan=False)))
 def run(self,a,A,odom,prior=None,previous=None):
  with tempfile.TemporaryDirectory(dir=self.work) as directory:
   d=Path(directory);save(d/'query.pcd',a);started=time.monotonic()
   save(self.debug_dir/'latest_query_level.pcd',a)
   np.savez(self.debug_dir/'latest_query_meta.npz',body_to_level=A,odom=odom)
   fallback = ''
   if prior is not None:
    seed = prior @ odom @ np.linalg.inv(A)
    pose = verify_nearby(a, seed, self.tree)
    if pose is not None:
     aligned = a @ pose[:3, :3].T + pose[:3, 3]
     overlap, mse = alignment_score(aligned, self.tree)
     body_pose = pose @ A
     offset = body_pose @ np.linalg.inv(odom)
     if passes_quality(overlap, mse) and consistent_offset(offset, prior) and consistent_offset(offset, previous):
      initial = a @ seed[:3, :3].T + seed[:3, 3]
      candidate = {'search_method': 'LOCAL_VERIFY', 'ambiguous': False}
      return (overlap,mse,aligned,body_pose,odom,initial,candidate),time.monotonic()-started,''
     fallback = f'nearby verification rejected: overlap={overlap:.3f}, mse={mse:.4f} or offset disagreement'
    else:
     fallback = 'nearby verification has insufficient correspondences'
   proc=subprocess.run([str(ROOT/'sc_gicp_worker'),self.ref,str(d/'query.pcd'),self.mapfile,str(d),str(self.regions),str(self.region_separation),str(self.seed_step),str(self.sc_guard),f'--cc-alpha={self.cc_alpha}',f'--ring-top={self.ring_top}',f'--coarse-radius={self.coarse_radius}',f'--fine-radius={self.fine_radius}'],capture_output=True,text=True,timeout=self.timeout,env={**os.environ,'OMP_NUM_THREADS':'2'})
   (self.debug_dir/'latest_worker.log').write_text(proc.stdout+proc.stderr)
   for filename in ['ranking.tsv','regions.tsv','attempts.tsv','candidates.tsv','registration_trace.tsv']:
    if (d/filename).exists():shutil.copy2(d/filename,self.debug_dir/('latest_'+filename))
   self.search_summary=[]
   if (d/'regions.tsv').exists():
    with open(d/'regions.tsv') as f:self.search_summary=list(csv.DictReader(f,delimiter='\t'))
   details={}
   if (d/'candidates.tsv').exists():
    with open(d/'candidates.tsv') as f:details={int(r['output']):r for r in csv.DictReader(f,delimiter='\t')}
   candidates=[]
   for name in ['candidate_0','candidate_1','candidate_2','candidate_3']:
    if not (d/(name+'.txt')).exists():continue
    T=np.loadtxt(d/(name+'.txt'));aligned=a@T[:3,:3].T+T[:3,3]
    overlap,mse=alignment_score(aligned,self.tree)
    candidates.append((overlap,mse,aligned,T@A,odom,load_pcd(d/(name+'_initial.pcd')),details.get(int(name.split('_')[-1]),{})))
   if not candidates:return None,time.monotonic()-started,proc.stdout[-1200:]
   ranked = sorted(candidates, key=lambda candidate: (candidate[0], -candidate[1]), reverse=True)
   overlap_winner = ranked[0]
   best = next((candidate for candidate in ranked if passes_quality(candidate[0], candidate[1])), overlap_winner)
   # Keep the comparison with the result for this exact query window.
   final_scores = []
   for candidate in ranked:
    overlap, mse = candidate[:2]
    final_scores.append({
     **candidate[6],
     'overlap': overlap if np.isfinite(overlap) else None,
     'bounded_mse': mse if np.isfinite(mse) else None,
     'passes_quality': passes_quality(overlap, mse),
     'selected': candidate is best,
     'overlap_only_winner': candidate is overlap_winner,
    })
   selection = {'winner_changed': best is not overlap_winner, 'final_scores': final_scores}
   inv_odom = np.linalg.inv(odom)
   best_offset = best[3] @ inv_odom
   # A competing region with similar overlap requires another full search.
   ambiguous = any(
    passes_quality(other[0], other[1]) and other[0] >= best[0] - .05
    and not consistent_offset(other[3] @ inv_odom, best_offset)
    for other in candidates if other is not best
   )
   best[6].update(search_method='FULL_FALLBACK' if fallback else 'FULL_SEARCH', ambiguous=ambiguous, selection=selection)
   return best,time.monotonic()-started,fallback
 def tick(self):
  if getattr(self,'scene_owned_search',False) and self.search_enabled and not self.scene_eligible():
   self.search_enabled=False;self.reset_search();self.say('SEARCH_PAUSED',detail='scene context expired')
  if self.future is not None and self.future.done():
   f=self.future;self.future=None
   try:
    best,elapsed,detail=f.result()
    if self.future_epoch!=self.epoch or not self.search_enabled:return
    if getattr(self,'scene_required',False):
     stamp=self.future_stamp.sec*1000000000+self.future_stamp.nanosec
     age=(self.get_clock().now().nanoseconds-stamp)*1e-9
     if not self.scene_eligible() or not same_binding(self.future_context,self.scene_context) or not -.1<=age<=60:
      self.good=0;self.offset=None;self.verify_anchor=None;self.say('STALE_RESULT',detail='scene context/epoch or source age changed');return
    centers=np.array([[float(r[k]) for k in ['x','y','z']] for r in self.search_summary],dtype=float).reshape(-1,3)
    self.draw('candidate_regions',centers,(230,80,255))
    if best is None:
     self.good=0;self.offset=None;self.verify_anchor=None;self.say('SEARCHING',detail=detail,seconds=elapsed,regions=self.search_summary)
    else:
     overlap,mse,a,T,odom,initial,candidate=best;self.draw('query_raw',initial,(255,170,0));self.draw('query_aligned',a,(0,220,255));self.draw('map',self.map,(150,150,150))
     offset=T@np.linalg.inv(odom)
     if candidate.get('ambiguous', True):
      self.good=0;self.offset=None;self.verify_anchor=None;state='AMBIGUOUS'
     elif passes_quality(overlap,mse):
      consistent=consistent_offset(offset,self.offset)
      self.good=self.good+1 if consistent else 1;self.offset=offset
      if candidate['search_method'] != 'LOCAL_VERIFY':
       self.verify_anchor = offset.copy()
      state='VERIFIED' if self.good>=3 else 'VERIFYING'
      if state=='VERIFIED' and self.managed:
       if getattr(self,'scene_required',False):self.publish_verified(offset,overlap,mse,candidate)
       if not getattr(self,'scene_owned_search',False):self.publish_offset(offset)
     else:self.good=0;self.offset=None;self.verify_anchor=None;state='REJECTED'
     self.say(state,candidate=candidate,regions=self.search_summary,confirmations=self.good,overlap=overlap,bounded_mse=mse,seconds=elapsed,pose=T.tolist(),detail=detail or 'global initialization hypothesis; not local tracking health')
   except Exception as e:
    self.good=0;self.offset=None;self.verify_anchor=None;self.say('ERROR',detail=str(e))
  if time.monotonic()-self.last>5 and time.monotonic()-self.last_stale>5:
   self.last_stale=time.monotonic();self.say('STALE',detail='no synchronized input for 5 seconds')
 def close(self):
  self.pool.shutdown(wait=True,cancel_futures=True);self.tmp.cleanup()
def main():
 rclpy.init();n=Online()
 try:rclpy.spin(n)
 except (KeyboardInterrupt,ExternalShutdownException):pass
 finally:
  signal.signal(signal.SIGINT,signal.SIG_IGN)
  n.close();n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
