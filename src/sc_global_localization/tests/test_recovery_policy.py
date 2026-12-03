import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).parents[1]/'scripts'))
from recovery_policy import RecoveryPolicy

def health(state='WAITING_FOR_SEED',seed=0,alignment=0,age=0):
 return dict(state=state,seed_id=seed,alignment_id=alignment,input_age_seconds=age)
class RecoveryTests(unittest.TestCase):
 def seeded(self):
  p=RecoveryPolicy();p.update(health(),0);self.assertTrue(p.seed(.1));return p
 def test_no_handoff_without_live_localizer(self):
  p=RecoveryPolicy();self.assertFalse(p.seed(0));p.update(health(age=-1),0);self.assertFalse(p.seed(.1))
 def test_handoff_waits_for_new_seed_and_independent_alignments(self):
  p=self.seeded();self.assertFalse(p.search)
  p.update(health('TRACKING',0,100),.2);self.assertEqual(p.state,'INITIALIZING')
  p.update(health('TRACKING',1,101),.3);p.update(health('TRACKING',1,101),.4);self.assertEqual(p.state,'INITIALIZING')
  p.update(health('TRACKING',1,102),.5);self.assertEqual(p.state,'TRACKING');self.assertFalse(p.search)
 def test_transient_failure_does_not_restart_global_search(self):
  p=self.seeded();p.update(health('TRACKING',1,1),.2);p.update(health('TRACKING',1,2),.3);p.update(health('DEGRADED',1,3),.4);self.assertFalse(p.search)
 def test_loss_and_timeout_restart_global_search(self):
  for state in ['LOST','STALE','WAITING_FOR_SEED']:
   p=self.seeded();p.update(health(state,1,1),.2);self.assertTrue(p.search);self.assertEqual(p.state,'RECOVERING')
  p=self.seeded();p.update(health('TRACKING',1,1),.2);p.update(health('TRACKING',1,2),.3);p.tick(4);self.assertTrue(p.search)
 def test_initialization_timeout_and_recovery_seed(self):
  p=self.seeded();p.tick(11);self.assertTrue(p.search);p.update(health('LOST',1,2),11.1);self.assertTrue(p.seed(11.2));self.assertFalse(p.search)
 def test_stale_health_cannot_accept_new_seed(self):
  p=RecoveryPolicy();p.update(health(),0);self.assertFalse(p.seed(4))
 def test_bounded_recovery_requires_verified_distinct_alignments(self):
  p=self.seeded();p.update(health('LOST',1,3),.2)
  p.update(health('TRACKING',1,4),.3)
  self.assertTrue(p.search)
  verified=dict(health('TRACKING',1,5),recovery_verified=True)
  p.update(verified,.4);p.update(verified,.5)
  self.assertTrue(p.search)
  p.update(dict(verified,alignment_id=6),.6)
  self.assertEqual(p.state,'TRACKING');self.assertFalse(p.search)
if __name__=='__main__':unittest.main()
