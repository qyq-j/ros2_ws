"""Pure state policy for global initialization and local recovery."""
class RecoveryPolicy:
 def __init__(self,health_timeout=2.5,initialization_timeout=10.0):
  self.health_timeout=health_timeout;self.initialization_timeout=initialization_timeout
  self.state='SEARCHING';self.search=True;self.last_health=None;self.health=None
  self.seed_started=None;self.seed_base=0;self.last_alignment=None;self.good=0
 def seed(self,now):
  if self.state not in ['SEARCHING','RECOVERING'] or self.last_health is None or now-self.last_health>self.health_timeout:return False
  age=self.health.get('input_age_seconds',-1)
  if age<0 or age>self.health_timeout:return False
  self.seed_base=self.health.get('seed_id',0);self.seed_started=now;self.state='INITIALIZING';self.search=False;self.good=0;self.last_alignment=None;return True
 def recover(self):
  self.state='RECOVERING';self.search=True;self.good=0;self.last_alignment=None
 def update(self,h,now):
  self.health=h;self.last_health=now
  if self.state=='SEARCHING':return
  if self.state=='RECOVERING':
   # The tracker may reacquire the last trusted offset, but only after its
   # own multi-frame bounded verification. This never opens the scene gate.
   if h.get('state')=='TRACKING' and h.get('recovery_verified') is True:
    key=(h.get('seed_id'),h.get('alignment_id'))
    if key!=self.last_alignment:
     self.good+=1;self.last_alignment=key
    if self.good>=2:self.state='TRACKING';self.search=False
   else:self.good=0;self.last_alignment=None
   return
  if self.state=='INITIALIZING' and h.get('seed_id',0)<=self.seed_base:return
  state=h.get('state')
  if state in ['LOST','STALE','WAITING_FOR_SEED']:
   self.recover();return
  if state=='TRACKING':
   key=(h.get('seed_id'),h.get('alignment_id'))
   if key!=self.last_alignment:self.good+=1;self.last_alignment=key
   if self.good>=2:self.state='TRACKING'
  elif state=='DEGRADED':
   self.good=0
   if self.state=='TRACKING':self.state='DEGRADED'
 def tick(self,now):
  if self.state=='INITIALIZING' and now-self.seed_started>self.initialization_timeout:self.recover()
  elif self.state in ['TRACKING','DEGRADED'] and (self.last_health is None or now-self.last_health>self.health_timeout):self.recover()
