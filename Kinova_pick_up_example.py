#!/usr/bin/env python3

import numpy as np
import pinocchio as pin

from Kinova_pinocchio_ik_solver import pinocchioInverseKinematicsSolver
import os
from urchin import URDF
import glob
import re

from pick_up_example_kuka import case_id

ik_solver = pinocchioInverseKinematicsSolver()
def frame_translation(input):
    R = pin.AngleAxis(0, np.array([0, 0, 1])).matrix()
    translation = np.array([0.337, -0.337, 0.00])
    T = pin.SE3(R, translation)
    print(T)

    translated_point = T.act(input)
    return translated_point
# def frame_translation(input):
#     R = pin.AngleAxis(np.pi, np.array([0, 0, 1])).matrix()
#     translation = np.array([0.674, 0.337, 0.02539])
#     T = pin.SE3(R, translation)  # B → A
#     return T.inverse().act(input)
def extract_number(filename):
    match = re.search(r'/home/wxyluna/my_project/IK_solver/May20_waypoints_reorg/case_(\d+)_waypoints\.npy', filename)
    return int(match.group(1)) if match else float('inf')


'''for IK-clamp point'''



# data= np.load(f'/media/wxyluna/data/BDLO_insertion/Jan_06_insertion/Rotated_npy/case_setup_init_{case_id}.npy')
# # predefined pick up positions in the arm frame
# approach_pos = data[0,2,:]

# approach_pos = np.array([-0.248406,0.510201,0.48298016])

'''for IK KUKA config'''
stage = 'init' # or middle or goal
kuka = URDF.load("/home/wxyluna/my_project/rtd-deform-python_animation/urdfs/med/lbr_iiwa14_r820_Wire.urdf")
robot =  URDF.load("/home/wxyluna/my_project/rtd-deform-python_animation/urdfs/kinova/Kinova_Grasp_WireCnt_simplified_rw_revised.urdf")
robot_init_config_files = sorted(
    glob.glob("/home/wxyluna/my_project/IK_solver/May20_waypoints_reorg/case_5_waypoints.npy"),
    key=extract_number
)


for configurations in robot_init_config_files:
    config_list = np.load(configurations)

    case_id =extract_number(configurations)
    kinova_cfg = np.empty((0, 7), dtype=np.float32)



    print('case number',case_id)
    # if case_id is None or case_id <= 11:
    #     continue  #

    for i, config in enumerate(config_list):
        cfg = {}
        print(f'{i}th KUKA config of case{case_id}',config)
        for i in range(7):
            cfg[kuka.joints[i].name]=config[i]
        fk = kuka.link_fk(cfg=cfg)
        ee = fk[kuka.links[-1]]
        approach_pos = ee[:3,3]
        print('approach_pos KUKA frame', approach_pos)
        approach_pos = frame_translation(approach_pos)
        approach_pos = approach_pos #- np.array([0,0,0.0255])

        # approach_pos = np.array([ 0.01700003 ,-0.30449999 , 0.26799999])

        print('approach_pos', approach_pos)




        max_attempts = 1

        joint_limits_lower = np.array([-np.inf, -128.9, -np.inf, -147.8, -np.inf, -120.3, -np.inf]) * np.pi / 180
        joint_limits_upper = np.array([np.inf, 128.9, np.inf, 147.8, np.inf, 120.3, np.inf]) * np.pi / 180



        for attempt in range(max_attempts):

            q_init = np.array([0.0, 0.262, 3.142, -2.2692, 0.0, -0.6108, 1.571])


            # Solve IK with the new initial guess
            approach_q, if_success = ik_solver.solve(
                q_init,
                approach_pos,
                ik_solver.desiredRotation)


            if if_success:
                print(approach_q)
                # to_stack=np.expand_dims(approach_q, axis=0)
                kinova_cfg = np.append(kinova_cfg,np.expand_dims(approach_q, axis=0),axis=0)
                print('kinova_config_list',kinova_cfg)
                np.save(f'projected_kinova_case{case_id}_waypoints',kinova_cfg)
                print(f'saved goal_config_{case_id}')

                cfg = {}
                for i in range(7):
                    cfg[robot.joints[i].name] = approach_q[i]
                fk = robot.link_fk(cfg=cfg)
                ee = fk[robot.links[-1]]
                ee_rot = ee[:3, :3]
                ee_pos = ee[:3, 3]
                print('urchin FK reult', ee_pos)
                # robot.show(cfg=cfg)
            else:
                raise Exception("IK failed")
