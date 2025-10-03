from urchin import URDF
import numpy as np
from numpy import linalg
pybullet_path="/home/wxyluna/my_project/rtd-deform-python_animation/urdfs/med/lbr_iiwa14_r820.urdf"
med_path = "/home/wxyluna/my_project/rtd-deform-python_animation/urdfs/med/med.urdf"
pybullet_urdf = URDF.load(pybullet_path)
med= URDF.load(med_path)
# joint7_to_plate = med.link_fk(use_names=True,links= ["med_kuka_link_7","med_kuka_link_ee","wsg50_plate"])
# gripper_to_grasp = med.link_fk(use_names=True,links= ["wsg50_plate",'wsg50_base_link',"wsg50_center",'wsg50_gripper_left','wsg50_gripper_right','wsg50_finger_left','wsg50_finger_right','grasp_frame'])
configuration = np.array([1.5403,0.6433,-0.0801,-0.6597,-0.0150,1.0851,-0.9495])

print(len(med.links))
for link in med.links:
    print(link.name)
print(len(pybullet_urdf.links))
for link in pybullet_urdf.links:
    print(link.name)
# print("med grapping frame from palte",gripper_to_grasp["grasp_frame"])
# print("revised wire clamping point",plate_to_wire["wire_link_base"])
cfg_med = {}
cfg_bullet = {}
for i in range(7):
    cfg_med[med.joints[i].name] = configuration[i]
    cfg_bullet[pybullet_urdf.joints[i].name] = configuration[i]

fk_med = med.link_fk(cfg=cfg_med)
fk_bullet = pybullet_urdf.link_fk(cfg=cfg_bullet)
print('med fk result',fk_med[med.links[9]])
med.show(cfg=cfg_med)
'''from here I suspect urchin cannot correctly parse med.urdf hence the fk result might not be reliable here'''
print('bullet urdf fk result',fk_bullet[pybullet_urdf.links[8]])
pybullet_urdf.show(cfg=cfg_bullet)
bullt_to_med_link1 = np.linalg.inv(fk_bullet[pybullet_urdf.links[1]])@fk_med[med.links[2]]
print('bullt_to_med_link1',bullt_to_med_link1)