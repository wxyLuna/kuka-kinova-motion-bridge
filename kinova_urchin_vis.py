import numpy as np
from urchin import URDF
from scipy.spatial.transform import Rotation as R
robot = URDF.load("/home/wxyluna/my_project/rtd-deform-python_animation/urdfs/med/lbr_iiwa14_r820_Wire.urdf")
config =np.array([1.1786648380383085, 0.8675042118012735, -0.32305651892017456, -0.42628591220752465, 0.12080376067677984, 1.7482000619586007, 1.0132345662773987])
cfg = {}
for i in range(7):
    cfg[robot.joints[i].name]=config[i]
fk = robot.link_fk(cfg=cfg)
ee = fk[robot.links[-1]]
ee_rot = ee[:3,:3]
ee_pos = ee[:3,3]


r = R.from_matrix(ee_rot)
q = r.as_quat()
euler_angles = r.as_euler('xyz',degrees=True)
print('quaternion',q)
print('euler angles',euler_angles)
print(ee)
print(ee_pos)

robot.show(cfg=cfg)