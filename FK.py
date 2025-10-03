# #!/usr/bin/env python3
# import pinocchio as pin
# import numpy as np
#
# class pinocchioForwardKinematicsSolver:
#     def __init__(self):
#         urdf_filename = "/home/wxyluna/my_project/rtd-deform-python/urdfs/med/med-updated.urdf"
#         self.model = pin.buildModelFromUrdf(urdf_filename)
#         # endT = pin.SE3(np.array([[1,0,0],[0,1,0],[0,0,1]]), np.array([0,0,-0.15]))
#         last_joint_id = self.model.getJointId("med_kuka_joint_7")
#         # self.model.addFrame(pin.Frame("gripper_frame", last_joint_id, 0, endT, pin.FrameType.OP_FRAME))
#         self.end_effector_id = self.model.getFrameId("gripper_frame")
#         self.data = self.model.createData()
#
#     def compute_fk(self, q: np.ndarray):
#         if len(q) != self.model.nq:
#             raise ValueError(f"Expected {self.model.nq} joints, got {len(q)}")
#         pin.forwardKinematics(self.model, self.data, q)
#         pin.updateFramePlacements(self.model, self.data)
#         return self.data.oMf[self.end_effector_id]
#
# if __name__ == "__main__":
#     fk_solver = pinocchioForwardKinematicsSolver()
#     q =np.array([1.5403,0.6433,-0.0801,-0.6597,-0.0150,1.0851,-0.9495] )
#     ee_pose = fk_solver.compute_fk(q)
#     print("Translation:", ee_pose.translation.T)
#     print("Rotation:\n", ee_pose.rotation)

import pinocchio as pin
import numpy as np
from urchin import URDF


class pinocchioForwardKinematicsSolver:
    def __init__(self):
        urdf_filename = "/home/wxyluna/my_project/rtd-deform-python_animation/urdfs/med/lbr_iiwa14_r820_Wire.urdf"
        self.model = pin.buildModelFromUrdf(urdf_filename)

        urchin_urdf = URDF.load(urdf_filename)
        # urdf_fk = urchin_urdf.link_fk(use_names=True, links=["link7", "gripper_fingers", "wire_link_base"])
        # link7_gripper_transform = np.linalg.inv(urdf_fk["link7"]) @ urdf_fk["gripper_fingers"]
        # wire_link_base_transform = np.linalg.inv(urdf_fk["gripper_fingers"]) @ urdf_fk["wire_link_base"]

        # self.endT1 = pin.SE3(link7_gripper_transform[:3, :3], link7_gripper_transform[:3, 3])
        # self.endT2 = pin.SE3(wire_link_base_transform[:3, :3], wire_link_base_transform[:3, 3])

        # self.endT1 = pin.SE3(
        #     np.array(
        #         [[-3.67294803e-06 , 1.00000000e+00 , 1.87663741e-11],
        #          [-1.00000000e+00 ,- 3.67294803e-06 , 5.26592696e-10],
        #         [5.26592765e-10, - 1.87644400e-11, 1.00000000e+00]]
        #
        # ),
        #     np.array( [ 1.54024448e-09 ,-2.69978214e-10,  5.79999984e-02])
        # )
        # self.endT2= pin.SE3(
        #     np.array([
        #         [1, 0, 0.0],
        #         [0, 1, 0.0],
        #         [0.0, 0.0, 1.0]
        #     ]),
        #     np.array([0.0, 0.0, 0.12])
        # )
        # self.endT = self.endT1*self.endT2
        # Get the last joint's ID
        self.last_joint_id = self.model.getJointId("joint7")
        for i, name in enumerate(self.model.names):
            print(f"Joint {i}: {name}")
        print('last_joint_id',self.last_joint_id)
        # self.model.addFrame(
        #     pin.Frame(
        #         "gripper_center_frame",
        #         self.last_joint_id,
        #         0,
        #         self.endT,
        #         pin.FrameType.OP_FRAME
        #     )
        # )
        # self.end_effector_id = self.model.getFrameId("gripper_center_frame")

        self.end_effector_id = self.model.getFrameId("grasp_frame")
        self.data = self.model.createData()



    def compute_fk(self, q: np.ndarray):
        if len(q) != self.model.nq:
            raise ValueError(f"Expected {self.model.nq} joints, got {len(q)}")

        # Compute forward kinematics
        pin.forwardKinematics(self.model, self.data, q)
        pin.updateFramePlacements(self.model, self.data)

        # Get the transform of the last joint
        ee_pose = self.data.oMf[self.end_effector_id]  # world to last joint
        # for name, oMi in zip(self.model.names, self.data.oMi):
        #     print("{:<24} : {: } {: } {: }".format(name, *oMi.translation.T.flat))

        for i, frame in enumerate(self.model.frames):
            placement = self.data.oMf[i]
            pos = placement
            # print(f"{frame.name:<32} : [{pos[0]:.4f}, {pos[1]:.4f}, {pos[2]:.4f}]")
            print(f"{frame.name:<32}"  )
            print(f"Position: {pos.translation}")
            print(f"Rotation: {pos.rotation}")
            # print(pos.homogeneous)

        return ee_pose


if __name__ == "__main__":

    fk_solver = pinocchioForwardKinematicsSolver()
    config_list = np.load('April17_data/config_input_April17.npy')
    homogeneous_matrices = []
    for i, q in enumerate(config_list, start=1):
        print(f'Case {i}')
        ee_pose = fk_solver.compute_fk(q)
        H = ee_pose.homogeneous  # your 4×4 numpy array

        # save this single matrix
        # np.save(f"Case{i}_PinocchioFK.npy", H)
        print(f"saved Case{i}_PinocchioFK.npy")

        # if you still want to keep them in a list
        # homogeneous_matrices.append(H)



    # print(config.shape)
    # q = np.array([ 0.5377827 ,  0.4812651 , -0.80738235, -1.2098039 ,  0.3410405 ,1.5844612 , -0.20450296] )
    # q = config
    # ee_pose = fk_solver.compute_fk(q)
    # print(q)
    # print("Translation:", ee_pose.translation.T)
    # print("Rotation:\n", ee_pose.rotation)
