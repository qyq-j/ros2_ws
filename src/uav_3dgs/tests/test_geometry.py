import sys,unittest,tempfile,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from gs_geometry import pose_matrix,camera_from_world,projected_colored_points,cloud_xyz
from sensor_msgs.msg import PointCloud2,PointField

class Geometry(unittest.TestCase):
 def test_camera_convention(self):
  T=pose_matrix([7,-3,2],Rotation.from_euler('xyz',[.1,.2,.7]).as_quat())
  Rci=Rotation.from_euler('xyz',[-.2,.15,1.2]).as_matrix();tci=np.array([.1,.2,.3])
  Rc,tc=camera_from_world(T,Rci,tci)
  body=np.array([1,2,4.]);world=T[:3,:3]@body+T[:3,3]
  np.testing.assert_allclose(Rc@world+tc,Rci@body+tci,atol=1e-12)
  center=T[:3,:3]@(-Rci.T@tci)+T[:3,3];np.testing.assert_allclose(Rc@center+tc,0,atol=1e-12)
 def test_rgb_and_depth(self):
  K=np.array([[10.,0,10],[0,10,10],[0,0,1]])
  bgr=np.zeros((20,20,3),np.uint8);bgr[10,10]=[10,20,30]
  xyz,rgb=projected_colored_points(np.array([[0,0,2],[0,0,-1],[100,0,1]]),np.eye(4),np.eye(3),np.zeros(3),K,bgr,100)
  self.assertEqual(len(xyz),1);self.assertEqual(rgb.tolist(),[[30,20,10]])
 def test_cloud_padding_bigendian(self):
  m=PointCloud2();m.width=2;m.height=2;m.point_step=16;m.row_step=40;m.is_bigendian=True
  m.fields=[PointField(name=n,offset=i*4,datatype=7,count=1) for i,n in enumerate(['x','y','z'])]
  buf=bytearray(80);a=np.ndarray((2,2,4),dtype='>f4',buffer=buf,strides=(40,16,4));a[:,:,:3]=np.arange(12).reshape(2,2,3)
  m.data=bytes(buf);np.testing.assert_allclose(cloud_xyz(m),np.arange(12).reshape(4,3))
 def test_invalid_pose(self):
  with self.assertRaises(ValueError):pose_matrix([0,0,0],[0,0,0,0])

if __name__=='__main__':unittest.main()
