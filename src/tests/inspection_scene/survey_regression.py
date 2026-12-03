#!/usr/bin/env python3
"""Native sensor replay -> actual raw recording -> real offline reconstruction.
Uses private domains, never a PX4 command publisher or flight controller.
"""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

if os.environ.get('ROS_DOMAIN_ID') != '181' or os.environ.get('ROS_LOCALHOST_ONLY') != '0':
    os.execve(sys.executable, [sys.executable, str(Path(__file__).resolve()), *sys.argv[1:]],
              dict(os.environ, ROS_DOMAIN_ID='181', ROS_LOCALHOST_ONLY='0'))
import rclpy
import rosbag2_py
from std_srvs.srv import Trigger

root=Path(__file__).resolve().parents[2]
scene=Path(tempfile.mkdtemp(prefix='survey_regression_'))/'room'
if '--heading-reset' in sys.argv:os.environ['EGO_SURVEY_FIXTURE_HEADING_RESET']='1'
if '--mb01a' in sys.argv:os.environ['EGO_SURVEY_FIXTURE_VEHICLE_MODEL']='MB-01A'
fixture=Path(subprocess.check_output([sys.executable,str(Path(__file__).with_name('survey_fixture.py'))],text=True).splitlines()[-1])
source=fixture/'recordings/fixture/bag'
env=os.environ.copy()
rclpy.init();node=rclpy.create_node('survey_regression')
log=(scene.parent/'record.log').open('w')
recorder=subprocess.Popen([sys.executable,str(root/'px4_slam_cpp/scripts/inspection_survey.py'),'record',
    '--scene-directory',str(scene),'--px4-namespace','scene_test',
    '--vehicle-model','MB-01A' if '--mb01a' in sys.argv else 'iris_mr20_2mmw'],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
player=None
try:
    client=node.create_client(Trigger,'/inspection_scene/stop_recording')
    assert client.wait_for_service(timeout_sec=15)
    player=subprocess.Popen(['ros2','bag','play',str(source),'--clock','100','--delay','3',
        '--disable-keyboard-controls','--wait-for-all-acked','3000'],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    deadline=time.monotonic()+25
    while player.poll() is None and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.1)
    assert player.poll()==0
    deadline=time.monotonic()+.5
    while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.1)
    # SIGINT exercises the documented Ctrl+C finalization path. The separate
    # CLI waits for the complete flag after requesting stop via its service.
    if '--stop-with-service' in sys.argv:
        result=subprocess.run([sys.executable,str(root/'px4_slam_cpp/scripts/inspection_scene_cli.py'),'stop-recording','--timeout','15'],
            env=env,stdout=log,stderr=subprocess.STDOUT,timeout=20)
        assert result.returncode==0
    else:
        os.killpg(recorder.pid,signal.SIGINT)
    assert recorder.wait(timeout=10)==0
finally:
    for process in (player,recorder):
        if process is not None and process.poll() is None:os.killpg(process.pid,signal.SIGINT);process.wait(timeout=10)
    log.close();node.destroy_node();rclpy.shutdown()
recording=Path(json.loads((scene/'latest_recording.json').read_text())['directory'])
manifest=json.loads((recording/'recording.json').read_text())
assert manifest['complete'] and manifest['px4_reference']['valid']
assert manifest['topics']['/rplidar_ros/out']['count']>100, (scene,manifest)
reader=rosbag2_py.SequentialReader();reader.open(rosbag2_py.StorageOptions(uri=str(recording/'bag'),storage_id='sqlite3'),rosbag2_py.ConverterOptions('',''))
actual={}
while reader.has_next():
    topic,data,stamp=reader.read_next();actual[topic]=actual.get(topic,0)+1
for topic,count in actual.items():assert manifest['topics'][topic]['count']==count
print('PASS actual native sensor playback, raw SQLite recording, counts and Ctrl+C completion',recording,flush=True)
result=subprocess.run([sys.executable,str(root/'px4_slam_cpp/scripts/inspection_survey.py'),'rebuild',
    '--scene-directory',str(scene),'--rate','.5'],env=env,timeout=100)
assert result.returncode==0,scene
metadata=json.loads((scene/'scene.json').read_text())
assert metadata['points']>=300 and not metadata['finalized'] and (scene/metadata['map_file']).is_file()
report=json.loads(next(scene.glob('rebuilds/*/result.json')).read_text())
assert report['success'] and report['domain']!=181
if '--mb01a' in sys.argv:
    assert manifest['vehicle_model']=='MB-01A'
    assert manifest['base_to_fastlio_body']==[.08,0.,.08,0.,.122173048,0.]
    assert report['base_to_fastlio_body']==manifest['base_to_fastlio_body']
    print('PASS tilted MB-01A physical cloud/IMU recording preserves mounting through offline reconstruction',flush=True)
if '--heading-reset' in sys.argv:
    assert report['input_audit']['reference_events'][0]['classification']=='HEADING_ONLY_CONTINUOUS'
    assert report['replay_calibration']['corrected_reference_samples'] > 0
    assert report['replay_calibration']['source_modified'] is False
print('PASS isolated real FAST-LIO reconstruction and immutable scene import',scene,report,flush=True)
