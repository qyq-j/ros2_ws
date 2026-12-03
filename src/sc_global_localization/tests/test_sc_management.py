import sys,tempfile,unittest
from unittest.mock import patch
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).parents[1]/'scripts'))
from sc_localizer import Online, save
from std_msgs.msg import Bool
from builtin_interfaces.msg import Time
class ManagedTests(unittest.TestCase):
 def test_full_offset_handoff_preserves_query_time(self):
  output=[];stamp=Time(sec=123,nanosec=456)
  dummy=SimpleNamespace(frame='map',future_stamp=stamp,global_offset=SimpleNamespace(publish=output.append))
  T=np.eye(4);T[:3,:3]=Rotation.from_euler('xyz',[.1,-.2,1.4]).as_matrix();T[:3,3]=[4,-2,7]
  Online.publish_offset(dummy,T);m=output[0]
  self.assertEqual(m.header.stamp,stamp);self.assertEqual(m.header.frame_id,'map')
  q=m.pose.orientation;self.assertTrue(np.allclose(Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix(),T[:3,:3]))
  self.assertTrue(np.allclose([m.pose.position.x,m.pose.position.y,m.pose.position.z],T[:3,3]))
 def test_control_change_invalidates_pending_hypothesis(self):
  dummy=SimpleNamespace(managed=True,search_enabled=True,epoch=4,frames=[1],good=3,offset=np.eye(4),say=lambda *a:None)
  dummy.reset_search=lambda:Online.reset_search(dummy)
  m=Bool();m.data=False;Online.search_control(dummy,m)
  self.assertEqual(dummy.epoch,5);self.assertFalse(dummy.search_enabled);self.assertEqual(dummy.frames,[]);self.assertIsNone(dummy.offset)
 def test_late_worker_result_from_old_epoch_is_discarded(self):
  dummy=SimpleNamespace(future=SimpleNamespace(done=lambda:True,result=lambda:(None,1.,'')),future_epoch=1,epoch=2,search_enabled=True)
  Online.tick(dummy);self.assertIsNone(dummy.future)
 def test_bad_prior_falls_back_and_similar_distant_candidate_is_flagged(self):
  points = np.random.default_rng(5).uniform(-1., 1., (500, 3))
  shift = np.array([10., 0., 0.])
  tree = cKDTree(np.vstack((points, points + shift)))
  bad_prior = np.eye(4)
  bad_prior[0, 3] = 100.
  with tempfile.TemporaryDirectory() as tmp:
   root = Path(tmp)
   node = SimpleNamespace(
    work=root, debug_dir=root, ref='ref', mapfile='map', tree=tree,
    regions=6, region_separation=8., seed_step=2., sc_guard=.7, timeout=25.,
    cc_alpha=.4, ring_top=80, coarse_radius=25., fine_radius=10.,
   )

   def full_search(command, **kwargs):
    output = Path(command[4])
    for i, translation in enumerate((np.zeros(3), shift)):
     transform = np.eye(4)
     transform[:3, 3] = translation
     np.savetxt(output / f'candidate_{i}.txt', transform)
     save(output / f'candidate_{i}_initial.pcd', points + translation)
    return SimpleNamespace(stdout='', stderr='')

   with patch('sc_localizer.subprocess.run', side_effect=full_search) as worker:
    result, _, detail = Online.run(node, points, np.eye(4), np.eye(4), bad_prior, bad_prior)
    worker.assert_called_once()
   self.assertEqual(result[6]['search_method'], 'FULL_FALLBACK')
   self.assertTrue(result[6]['ambiguous'])
   flags = worker.call_args.args[0]
   self.assertIn('--cc-alpha=0.4',flags)
   self.assertIn('--ring-top=80',flags)
   self.assertIn('insufficient correspondences', detail)

 def test_ambiguous_result_clears_confirmations_without_handoff(self):
  states=[];published=[]
  best=(.95,.01,np.empty((0,3)),np.eye(4),np.eye(4),np.empty((0,3)),
        {'search_method':'FULL_SEARCH','ambiguous':True})
  dummy=SimpleNamespace(future=SimpleNamespace(done=lambda:True,result=lambda:(best,1.,'')),
   future_epoch=2,epoch=2,search_enabled=True,managed=True,good=2,offset=np.eye(4),
   verify_anchor=np.eye(4),search_summary=[],draw=lambda *args:None,map=np.empty((0,3)),
   last=float('inf'),say=lambda state,**data:states.append((state,data)),publish_offset=published.append)
  Online.tick(dummy)
  self.assertEqual(states[0][0],'AMBIGUOUS')
  self.assertEqual(dummy.good,0)
  self.assertIsNone(dummy.offset)
  self.assertIsNone(dummy.verify_anchor)
  self.assertEqual(published,[])

if __name__=='__main__':unittest.main()
