"""Read the actual Gazebo mounting geometry without editing frontend source."""
import pathlib
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation

def calibration(ws,model):
    root=pathlib.Path(ws)/'external/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models'
    sdf=ET.parse(root/model/(model+'.sdf')).getroot().find('model')
    mounts={i.findtext('name'):i for i in sdf.findall('include')}
    def pose(e):
        v=np.array(list(map(float,e.findtext('pose','0 0 0 0 0 0').split())))
        return Rotation.from_euler('xyz',v[3:]).as_matrix(),v[:3]
    Rbl,tbl=pose(mounts['mid360s'])
    if model == 'MB-02':
        camera_link = sdf.find("link[@name='front_stereo_link']")
        sensor = camera_link.find("sensor[@name='left_sensor']")
        Rbc,tbc=pose(camera_link)
    else:
        Rbc,tbc=pose(mounts['mono_rgb_camera'])
        sensor=ET.parse(root/'mono_rgb_camera/model.sdf').getroot().find('model/link/sensor')
    Rcs,tcs=pose(sensor);Rbc,tbc=Rbc@Rcs,tbc+Rbc@tcs
    optical=np.array([[0,-1,0],[0,0,-1],[1,0,0]])
    Rcl=optical@Rbc.T@Rbl;Pcl=optical@Rbc.T@(tbl-tbc)
    return Rcl,Pcl
