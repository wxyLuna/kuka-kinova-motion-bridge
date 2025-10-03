import numpy as np
import pinocchio as pin

point1 =np.array([0.652495,0.012239,-0.703962])
x1 = point1[0]
y1 = point1[1]
z1 = point1[2]
point2 =np.array([0.359612,0.012701,-0.701503])
x2 = point2[0]
y2 = point2[1]
z2 = point2[2]
point3 = np.array([0.358077,0.009511,-0.995053])
x3 = point3[0]
y3 = point3[1]
z3 = point3[2]
midpoint = np.array([x2+(x1-x2)/2.,(y1+y2+y3)/3,z2-(z2-z3)/2.])
# print(midpoint)
midx= midpoint[0]
midy = midpoint[1]
midz = midpoint[2]
midpoint_mod = np.array([-midz,-midx,midy])
midpoint_unmod = np.array([midx,midy,midz])
print('midpoint_mod',midpoint_mod)
print('midpoint_unmod',midpoint_unmod)

def frame_translation(input_point_world):
    # Define rotations
    Rz = pin.AngleAxis(-np.pi / 2, np.array([0, 0, 1])).matrix()
    Ry = pin.AngleAxis(-np.pi / 2, np.array([0, 1, 0])).matrix()

    # Combine in correct order: first rotate around Z, then Y
    R_robot_to_world = Rz @ Ry

    # Translation of robot origin in world frame
    t_robot_in_world = midpoint_unmod

    # Build SE3 from robot frame to world frame
    T_robot_to_world = pin.SE3(R_robot_to_world, t_robot_in_world)

    # Invert to get world → robot
    T_world_to_robot = T_robot_to_world.inverse()

    # Apply transformation
    point_in_robot = T_world_to_robot.act(input_point_world)

    return point_in_robot


# Load the .npy file
# case_setup = np.load("/home/luna/projects/Take 2024-10-21 fixed end/test_cases_11_15/test3/test3.npy")
# print(case_setup.shape)
# print('before',case_setup[1, 1].T)
# Switch the sign of x (index 0) and y (index 1) dimensions
pos= (np.array([0.496457,0.448600,-0.23491])+np.array([0.520697,0.448779,-0.234280]))/2
# case_setup[:, :, :2, :] *= -1 # flipped sign of x and y
# case_setup[:, :, 0, :] =  -case_setup[:, :, 0, :]+midpoint_mod[0] #-z+0.84
# case_setup[:, :, 1, :] = -case_setup[:, :, 1, :]+midpoint_mod[1] #-x-0.5
# case_setup[:, :, 2, :] = case_setup[:, :, 2, :]+midpoint_mod[2]#y+0.0114
print('before',pos)
pos_kinova = frame_translation(pos)
print('in robot frame',pos_kinova)
