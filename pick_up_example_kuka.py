#!/usr/bin/env python3

import numpy as np
import pinocchio as pin

from kuka_ik_solver import kukaInverseKinematicsSolver
import os
from urchin import URDF
import os
os.environ['PYOPENGL_PLATFORM'] = 'glx'



ik_solver = kukaInverseKinematicsSolver()
case_id = 5
'''for IK-clamp point'''



# data= np.load(f'/media/wxyluna/data/BDLO_insertion/Jan_06_insertion/Rotated_npy/case_setup_init_{case_id}.npy')
# # predefined pick up positions in the arm frame
# approach_pos = data[0,2,:]

# approach_pos = np.array([-0.248406,0.510201,0.48298016])

'''for IK KUKA config'''
# stage = 'init' # or middle or goal
robot = URDF.load("/home/wxyluna/my_project/rtd-deform-python_animation/urdfs/med/lbr_iiwa14_r820_Wire.urdf")
# config = np.load(f'/media/wxyluna/data/April24_data_collection/group1/Case{case_id}_{stage}_setup.npy')
# config =np.array([ 1.92, 0.63, -0.30, -0.84, 0, 1.68, 1.68 ])
# cfg = {}
# for i in range(7):
#     cfg[robot.joints[i].name]=config[i]
# fk = robot.link_fk(cfg=cfg)
# ee = fk[robot.links[-1]]
# approach_pos = ee[:3,3]
# approach_pos = np.array( [ 0.24471177,  0.38702945,  0.46603256])
# config_list = np.load(f'/home/wxyluna/my_project/IK_solver/May20_waypoints/case_{case_id}_raw_waypoints.npy')
# updated_cfg = np.empty((0, 7), dtype=np.float32)
# for i, config in enumerate(config_list):
#     cfg = {}
#     print(f'{i}th KUKA config of case{case_id}', config)

    # for i in range(7):
    #     cfg[robot.joints[i].name] = config[i]
    # fk = robot.link_fk(cfg=cfg)
    # ee = fk[robot.links[-1]]
    # approach_pos = ee[:3, 3]
approach_pos = np.array([-0.04008292,  0.55736838,  0.37665362])

print('approach_pos', approach_pos)

max_attempts = 1

joint_limits_lower = np.array([-170,-120,-170,-120,-170,-120,-175])* np.pi / 180
joint_limits_upper = np.array([170,120,170,120,170,120,175])* np.pi / 180


for attempt in range(max_attempts):

    q_init = np.array([ 1.92, 0.63, -0.30, -0.84, 0, 1.68, 1.68 ])

    # Solve IK with the new initial guess
    approach_q, if_success = ik_solver.solve(
        q_init,
        approach_pos,
        ik_solver.desiredRotation
    )

    # Check if IK succeeded
    if if_success:
        print(f"Solution found on attempt {attempt + 1}:")
        print(", ".join(map(str, approach_q)))
        # np.save('Jan_10_02_KUKA_config.npy',approach_q)
        approach_q = approach_q.astype(np.float32)
        # updated_cfg = np.append(updated_cfg, np.expand_dims(approach_q, axis=0), axis=0)
        # print('updated_cfg',updated_cfg)
        # np.save(f'/home/wxyluna/my_project/IK_solver/May20_waypoints/case_{case_id}_waypoints.npy',updated_cfg)
        # np.save(f'/media/wxyluna/data/KUKA_Jan10/Jan_10_case{case_id}_KUKA/robot_init_config_{case_id}.npy', approach_q)
        # np.save(f'/home/wxyluna/my_project/IK_solver/suedo_sampled_poses/Jan06_case3_init_config.npy', approach_q)
        # print(f"save success at /media/wxyluna/data/KUKA_Jan10/Jan_10_case{case_id}_KUKA/robot_init_config_{case_id}.npy")
        # save_path = f'/media/wxyluna/data/KUKA_Jan6_rotated/Jan_6_case{case_id}tilted_KUKA'
        # os.makedirs(save_path, exist_ok=True)  # 🔧 creates the directory if it doesn't exist

        # np.save(os.path.join(save_path, f'robot_init_config_{case_id}.npy'), approach_q)
        # A = np.load('/home/wxyluna/my_project/IK_solver/May20_waypoints/case_7_waypoints.npy')
        # A[-3]=approach_q
        # np.save('/home/wxyluna/my_project/IK_solver/May20_waypoints/case_7_waypoints.npy',A)
        cfg = {}
        for i in range(7):
            cfg[robot.joints[i].name] = approach_q[i]
        fk = robot.link_fk(cfg=cfg)
        ee = fk[robot.links[-1]]
        ee_rot = ee[:3, :3]
        ee_pos = ee[:3, 3]

        # r = R.from_matrix(ee_rot)
        # q = r.as_quat()
        # euler_angles = r.as_euler('xyz', degrees=True)
        # print('quaternion', q)
        # print('euler angles', euler_angles)
        # print(ee)
        print('urchin FK reult',ee_pos)
        robot.show(cfg=cfg)
        break  # Exit loop if a solution is found
else:
    # If no solution is found after max_attempts, raise an error
    raise Exception(f"IK failed after {max_attempts} attempts")

