import numpy as np
from networkx.algorithms.operators.binary import difference
from urchin import URDF
from scipy.spatial.transform import Rotation as R
import os
os.environ['PYOPENGL_PLATFORM'] = 'glx'
robot = URDF.load("/home/wxyluna/my_project/rtd-deform-python_animation/urdfs/med/lbr_iiwa14_r820_Wire.urdf")
# config =np.array([1.640482535319918, -0.3405711692374588, -0.8000556874846159, -1.7528113146309807, -0.3521610989368777, 1.4920751072752656, 0.8604997629079402])
# config = np.load('/home/wxyluna/my_project/IK_solver/May5KUKAposes/goal_config_3.npy')
config = np.load('May20_waypoints/case_7_waypoints.npy')[-3]



cfg = {}
for i in range(7):
    cfg[robot.joints[i].name]=config[i]
fk = robot.link_fk(cfg=cfg)
ee = fk[robot.links[-1]]
ee_rot = ee[:3,:3]
ee_pos = ee[:3,3]
# [0.26477536 0.6180496  0.42711208]

r = R.from_matrix(ee_rot)
q = r.as_quat()
euler_angles = r.as_euler('xyz',degrees=True)
print('quaternion',q)
print('euler angles',euler_angles)
print(ee)
print(ee_pos)
intermediate_gt = np.array([0.17147921, 0.60143882, 0.43235843])
insertion_gt = np.array([[0.28477537, 0.5980496 , 0.41711208]])

# [0.19059099 0.58363924 0.43133307]
# [0.27253228 0.59477319 0.42045546]
# [0.11261032 0.3369162  0.33605008]
# [0.1970401, 0.59453387, 0.43354833]
# [ 0.2670401, 0.60738432 ,0.42370797]

# [0.14565585, 0.59138914 ,0.44338656]
# [0.26415521, 0.60690936, 0.41450671]
# [0.14565586, 0.61138914, 0.42450671]
# [0.25222563, 0.60890846, 0.40020906]
# [0.21211068 0.5965044  0.43561063]
# [0.27743591 0.60551702 0.42940606]
# [0.053640250.5435548  0.47380422]
# [0.15935133 0.59724029 0.43380422]
# [0.27098173 0.60687718 0.41934699]
# [0.060257  , 0.5976345 , 0.43640442]
# [0.19935133, 0.60231691, 0.41628571]
# [0.11364025 0.66863571 0.45487399] []
# [0.25752756 0.65812317 0.42425524]
# print(intermediate_gt-insertion_gt)#[[-0.11329616  0.00338922  0.01524635]]
# [0.26477538 0.6180496  0.42711208]
# gt = np.array([0.24189936, 0.61162759, 0.43374583])
# offset = ee_pos - gt
# distance = np.sqrt(np.dot(offset,offset))
# print('difference',offset)
# print('distance',distance)
robot.show(cfg=cfg)

# import numpy as np
# from urchin import URDF
# from scipy.spatial.transform import Rotation as R
# robot = URDF.load("/home/wxyluna/my_project/rtd-deform-python_animation/urdfs/kinova/Kinova_Grasp_WireCnt_simplified_rw_revised.urdf")
# # config_list = np.load('/media/wxyluna/data/Apil28Kinova_config/kinova_sample_configs.npy')
# # config = config_list[4]
# # config = np.array([0,15.01,180,230,360,55,90])
# # config = np.deg2rad(config)
# # config = np.load('May5Kinova_IK_poses/goal_config_3.npy')
# config = np.load('projected_kinova_case3_waypoints.npy')
# config = config[-1]
# print(config)
# cfg = {}
# for i in range(7):
#     cfg[robot.joints[i].name]=config[i]
# fk = robot.link_fk(cfg=cfg)
# ee = fk[robot.links[-1]]
# ee_rot = ee[:3,:3]
# ee_pos = ee[:3,3]
#
#
# r = R.from_matrix(ee_rot)
# q = r.as_quat()
# euler_angles = r.as_euler('xyz',degrees=True)
# print('quaternion',q)
# print('euler angles',euler_angles)
# print(ee)
# print(ee_pos)
#
#
# # euler = np.array([ 90, -27.66755456  ,0])
# # Euler = R.from_euler('xyz',euler,degrees = True)
# # result = Euler.as_matrix()
# # print(result)
#
# robot.show(cfg=cfg)