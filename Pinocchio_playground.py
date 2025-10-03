from pathlib import Path
from sys import argv
import numpy as np
import pinocchio

# This path refers to Pinocchio source code but you can define your own directory here.
pinocchio_model_dir = Path(__file__).parent.parent / "models"

# You should change here to set up your own URDF file or just pass it as an argument of
# this example.
urdf_filename = (
    pinocchio_model_dir / "/home/wxyluna/my_project/rtd-deform-python_animation/urdfs/med/med.urdf"
    if len(argv) < 2
    else argv[1]
)

# Load the urdf model
model = pinocchio.buildModelFromUrdf(urdf_filename)
print("model name: " + model.name)

# Create data required by the algorithms
data = model.createData()

# Sample a random configuration
# q = pinocchio.randomConfiguration(model)
config = np.load('/home/wxyluna/my_project/IK_solver/April17_data/config_input_April17.npy')
q = config[2]


# print(f"q: {q.T}")
# end_effector_joint_name = "med_kuka_joint_ee"
# end_effector_joint_id = model.getJointId(end_effector_joint_name)
# end_effector_frame_name = 'grasp_frame'
# end_effector_frame_id = model.getJointId(end_effector_joint_name)
# Perform the forward kinematics over the kinematic tree
pinocchio.forwardKinematics(model, data, q)

# Print out the placement of each joint of the kinematic tree
# for name, oMi in zip(model.names, data.oMi):
#     print("{:<24} : {: } {: } {: }".format(name, *oMi.translation.T.flat))
#     print(data.oMi[name].rotation)
# print(data.oMi[end_effector_joint_id].translation.T)

# print(data.oMf[end_effector_frame_id].translation.T)
# print(data.oMf[end_effector_frame_id].rotation)
pinocchio.updateFramePlacements(model, data)

# Print FK results for all frames (not just joints)

for i, frame in enumerate(model.frames):
    placement = data.oMf[i]
    pos = placement.translation
    ori = placement.rotation
    print(f"{frame.name:<32} : [{pos[0]}, {pos[1]}, {pos[2]}]")
    print(ori)
# ee= data.oMf['grasp_frame']
# ee_pos =
print("EE Translation:", data.oMf[-1].translation.T)
print("EE Rotation:\n", data.oMf[-1].rotation)

