"""Report offline checks, explicitly without claiming ground-truth accuracy."""
import argparse
import csv
import json
import pathlib
import numpy as np
from scipy.spatial.transform import Rotation
p=argparse.ArgumentParser();p.add_argument('csv',type=pathlib.Path);a=p.parse_args()
rows=list(csv.DictReader(a.csv.open()));ok=[r for r in rows if r['accepted']=='1']
result={'queries':len(rows),'threshold_passed':len(ok),'threshold_pass_fraction':len(ok)/max(1,len(rows)),
        'visual_best_candidates':sum(r['visual_match']=='1' for r in rows),
        'visual_best_passed':sum(r['visual_match']=='1' for r in ok),
        'not_accuracy':'No independent ground truth. Passing thresholds is not proof of correct localization.',
        'runtime_seconds':{k:float(v) for k,v in zip(('median','p95','max'),np.percentile([float(r['seconds']) for r in rows],[50,95,100]))}}
if ok:
    xyz=np.array([[float(r[k]) for k in ('tx','ty','tz')] for r in ok]);center=np.median(xyz,axis=0)
    q=Rotation.from_quat([[float(r[k]) for k in ('qx','qy','qz','qw')] for r in ok])
    angle=(q[0].inv()*q).magnitude()*180/np.pi
    distance=np.linalg.norm(xyz-center,axis=1)
    result['transform_consistency']={'median_translation':center.tolist(),'translation_distance_from_median_p95_m':float(np.percentile(distance,95)),
      'max_rotation_from_first_deg':float(angle.max()),'outlier_query_ids_over_1m_or_10deg':[int(ok[i]['query']) for i in range(len(ok)) if distance[i]>1 or angle[i]>10],
      'note':'Heuristic consistency in two independent odometry frames; not ground-truth pose error.'}
    result['passed_overlap_median']=float(np.median([float(r['overlap']) for r in ok]))
    # Causal, independent-window check. No future samples or fitted global
    # transform are used. This is a diagnostic gate, not a tracking node.
    history=[];verified=[]
    for r in rows:
        i=int(r['query']);history=[h for h in history if i-h[0]<=8]
        if r['accepted']!='1': continue
        t=np.array([float(r[k]) for k in ('tx','ty','tz')])
        rotation=Rotation.from_quat([float(r[k]) for k in ('qx','qy','qz','qw')])
        support=sum(np.linalg.norm(t-h[1])<.5 and (rotation.inv()*h[2]).magnitude()<np.deg2rad(5) for h in history)
        if support>=2: verified.append(i)
        history.append((i,t,rotation))
    result['causal_three_window_check']={'translation_tolerance_m':.5,'rotation_tolerance_deg':5,'lookback_windows':8,'verified_queries':verified,
       'note':'Requires two earlier compatible passing queries. Diagnostic only; repeated structural ambiguity may still pass.'}
output=a.csv.with_suffix('.summary.json');output.write_text(json.dumps(result,indent=2));print(output);print(json.dumps(result,indent=2))
