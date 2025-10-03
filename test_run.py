from bubble_utils.bubble_med.bubble_med import BubbleMed
from victor_hardware_interface_msgs.msg import ControlMode
import os
import numpy as np
from transformations import quaternion_matrix

def read_joint_pose(input):
    out = np.array(input).squeeze()
    out = list(out)
    return out
if __name__ == '__main__':
    rospy.init_node("pose_move")
    robot = BubbleMed()
    robot.connect()
    robot.set_control_mode(ControlMode.JOINT_POSITION, vel=0.1)

    joint_pose = [[ 0.78195817],
[ 0.31054207],
[-1.26256803],
[-1.70192917],
[ 0.13759291],
[ 1.53455185],
[-0.90741402]]
    joint_pose = read_joint_pose(joint_pose)
    print('Joint pose:', joint_pose)
    joint_pos = [ 0.48606783,  0.4131359 , -1.078546  , -1.525412  ,  0.36586335,
1.4222527 , -0.61164   ]


    robot.plan_to_joint_config(group_name=robot.arm_group, joint_config=joint_pose)
    pose = robot.get_current_pose()
    quat = pose[3:]
    matrix = quaternion_matrix(quat)

    print('Current pose:', pose[:3])

    print('Matrix:', matrix[:3,:3])
    print("Current TCP frame (end effector):", robot.tcp_frame)