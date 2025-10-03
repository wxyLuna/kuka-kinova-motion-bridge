

import pinocchio as pin
import numpy as np
from urchin import URDF
from scipy.spatial.transform import Rotation as R



class kukaInverseKinematicsSolver:
    def __init__(self):
        #for Kinova arm
        # urdf_filename = "/home/wxyluna/my_project/rtd-deform-python/urdfs/kinova/Kinova_Grasp_WireCnt_simplified_rw_revised.urdf"
        #for KUKA MED arm
        # urdf_filename = "/home/wxyluna/my_project/rtd-deform-python/urdfs/med/lbr_iiwa14_r820.urdf"
        urdf_filename = '/home/wxyluna/my_project/rtd-deform-python_animation/urdfs/med/lbr_iiwa14_r820_Wire.urdf'
        self.model = pin.buildModelFromUrdf(urdf_filename)


        # compute the tranformation from the gripper fingers to joint7
        urchin_urdf = URDF.load(urdf_filename)
        for joint in urchin_urdf.joints:
            print(f"Joint name: {joint.name}, type: {joint.joint_type}")
        # urdf_fk = urchin_urdf.link_fk(use_names=True, links=["link7", "gripper_fingers","wire_link_base"])
        # link7_gripper_transform = np.linalg.inv(urdf_fk["link7"]) @ urdf_fk["gripper_fingers"]
        # wire_link_base_transform = np.linalg.inv(urdf_fk["gripper_fingers"]) @ urdf_fk["wire_link_base"]

        # endT1 = pin.SE3(link7_gripper_transform[:3,:3], link7_gripper_transform[:3,3])
        # endT2 = pin.SE3(wire_link_base_transform[:3, :3], wire_link_base_transform[:3, 3])

        # endT1 = pin.SE3(
        #     np.array(
        #         [[-3.67294803e-06, 1.00000000e+00, 1.87663741e-11],
        #          [-1.00000000e+00, - 3.67294803e-06, 5.26592696e-10],
        #          [5.26592765e-10, - 1.87644400e-11, 1.00000000e+00]]
        #
        #     ),
        #     np.array([1.54024448e-09, -2.69978214e-10, 5.79999984e-02])
        # )

        # endT2 = pin.SE3(
        #     np.array([
        #         [1, 0, 0.0],
        #         [0, 1, 0.0],
        #         [0.0, 0.0, 1.0]
        #     ]),
        #     np.array([0.0, 0.0, 0.12])
        # )






        # endT = endT1*endT2

        last_joint_id = self.model.getJointId("joint7")
        last_frame_id = self.model.getFrameId("grasp_frame")
        for i, name in enumerate(self.model.names):
            print(f"Joint {i}: {name}")
        print('last_joint_id',last_joint_id)
        for i, name in enumerate(self.model.frames):
            print(f"frame {i}: {name}")
        print('last_frame_id',last_frame_id)

        # self.model.addFrame(
        #     pin.Frame(
        #         "gripper_frame",
        #         last_joint_id,
        #         0,
        #         endT,
        #         pin.FrameType.OP_FRAME
        #     )
        # )

        self.end_effector_id = self.model.getFrameId("grasp_frame")
        self.data = self.model.createData()

        # Kinova joint limits
        # self.joint_limits_lower = np.array([-np.inf, -128.9, -np.inf, -147.8, -np.inf, -120.3, -np.inf]) * np.pi / 180
        # self.joint_limits_upper = np.array([ np.inf,  128.9,  np.inf,  147.8,  np.inf,  120.3,  np.inf]) * np.pi / 180
        # KUKA joint limits
        self.joint_limits_lower = np.array([-170,-120,-170,-120,-170,-120,-175])* np.pi / 180
        self.joint_limits_upper = np.array([170,120,170,120,170,120,175])* np.pi / 180

        # the following are a bunch of useful rotation matrices for gripper

        self.desiredRotation_x_pos = np.array([
            [0,  0, 1],
            [-1, 0, 0],
            [0, -1, 0]
        ]) # gripper pointing along the positive direction of x axis

        self.desiredRotation_y_neg = np.array([
            [-1, 0, 0],
            [0, 0, -1],
            [0, -1, 0]
        ]) # gripper pointing along the negative direction of y axis

        self.desiredRotation_z_neg = np.array([
            [0, -1,  0],
            [-1, 0,  0],
            [0,  0, -1]
        ]) # gripper pointing along the negative direction of z axis (pointing down)
        theta = np.pi / 18  # -30 degrees in radians
        R_y = np.array([
            [np.cos(theta), 0, np.sin(theta)],
            [0, 1, 0],
            [-np.sin(theta), 0, np.cos(theta)]
        ])
        R_x = np.array([
            [1, 0, 0],
            [0, np.cos(theta), -np.sin(theta)],
            [0, np.sin(theta), np.cos(theta)]
        ])

        # self.desiredRotation = np.array([[-0.07697288, -0.71059932,  0.69937385],
        #                                  [-0.99193377,  0.12543301,  0.01827436],
        #                                  [-0.10071032, -0.69232591, -0.71452241]])
        euler = np.array([-135, 0, -90])
        Euler = R.from_euler('xyz', euler, degrees=True)
        self.desiredRotation = Euler.as_matrix()



    def solve(
        self,
        q0: np.ndarray, # initial guess
        desiredTranslation: np.ndarray, # desired position of the gripper
        desiredRotation: np.ndarray, # desired orientation of the gripper
        verbose: bool = False):
        if len(q0) != 7:
            raise ValueError("Invalid joint configuration shape")

        if desiredTranslation.shape != (3,):
            raise ValueError("Invalid translation vector shape")

        if desiredRotation.shape != (3, 3):
            raise ValueError("Invalid rotation matrix shape")

        # the following is directly from pinocchio official example
        # https://github.com/stack-of-tasks/pinocchio/blob/master/examples/inverse-kinematics.py
        oMdes = pin.SE3(desiredRotation, desiredTranslation)

        eps = 1e-8
        IT_MAX = 1000 #1000
        DT = 1e-1
        damp = 1e-12 #1e-12
        it = 0
        q = q0

        while True:


            pin.forwardKinematics(self.model, self.data, q)

            pin.updateFramePlacements(self.model, self.data)
            iMd = self.data.oMf[self.end_effector_id].actInv(oMdes)

            err = pin.log(iMd).vector
            if np.linalg.norm(err) < eps :
                success = True
                break


            if it >= IT_MAX:
                print("Warning from pinocchioInverseKinematicsSolver: Maximum iterations reached without convergence!")
                success = False
                break
            J = pin.computeFrameJacobian(self.model, self.data, q, self.end_effector_id)
            J = -np.dot(pin.Jlog6(iMd.inverse()), J)
            v = -J.T.dot(np.linalg.solve(J.dot(J.T) + damp * np.eye(6), err))
            q = pin.integrate(self.model, q, v * DT)

            ee_pose = self.data.oMf[self.end_effector_id]
            # print('ee pose',ee_pose)
            # print("End-Effector Position (xyz):", ee_pose.translation.T)
            print(np.linalg.norm(err))

            if (not it % 10) and verbose:
                print("%d: error = %s" % (it, err.T))

            it += 1

        # check joint limits
        if success and \
           (np.any(q < self.joint_limits_lower) or \
            np.any(q > self.joint_limits_upper)):
            print(q)
            print("Warning from pinocchioInverseKinematicsSolver: Joint limits violated!")
            success = False





        return q, success
# import pinocchio as pin
# import numpy as np
#
#
# class pinocchioInverseKinematicsSolver:
#     def __init__(self):
#         # Load URDF
#         urdf_filename = "/home/wxyluna/my_project/rtd-deform-python/urdfs/med/lbr_iiwa14_r820.urdf"
#         self.model = pin.buildModelFromUrdf(urdf_filename)
#         self.data = self.model.createData()
#
#         # Use the last joint as the end-effector
#         self.end_effector_id = self.model.getJointId("joint7")  # No additional frame needed
#
#         # Define joint limits for KUKA
#         self.joint_limits_lower = np.array([-170, -120, -170, -120, -170, -120, -175]) * np.pi / 180
#         self.joint_limits_upper = np.array([170, 120, 170, 120, 170, 120, 175]) * np.pi / 180
#
#         # Useful rotation matrices
#         self.desiredRotation_x_pos = np.array([
#             [0, 0, 1],
#             [-1, 0, 0],
#             [0, -1, 0]
#         ])  # Gripper pointing along +X
#
#         self.desiredRotation_y_neg = np.array([
#             [-1, 0, 0],
#             [0, 0, -1],
#             [0, -1, 0]
#         ])  # Gripper pointing along -Y
#
#         self.desiredRotation_z_neg = np.array([
#             [0, -1, 0],
#             [-1, 0, 0],
#             [0, 0, -1]
#         ])  # Gripper pointing down (-Z)
#         self.desiredRotation = np.array([[ 0.82001862, -0.56112362 , 0.11273753],
#  [-0.47645941, -0.56013902 , 0.67766563],
#  [-0.31710551 ,-0.60941329 ,-0.72667706]])
#
#     def solve(self, q0: np.ndarray, desiredTranslation: np.ndarray, desiredRotation: np.ndarray, verbose: bool = False):
#         if len(q0) != 7:
#             raise ValueError("Invalid joint configuration shape")
#         if desiredTranslation.shape != (3,):
#             raise ValueError("Invalid translation vector shape")
#         if desiredRotation.shape != (3, 3):
#             raise ValueError("Invalid rotation matrix shape")
#
#         oMdes = pin.SE3(desiredRotation, desiredTranslation)
#
#         eps = 1e-3
#         IT_MAX = 1000
#         DT = 1e-1
#         damp = 1e-12
#         it = 0
#         q = q0
#
#         while True:
#             pin.forwardKinematics(self.model, self.data, q)
#             pin.updateFramePlacements(self.model, self.data)
#
#             # Use the last joint's transformation
#             iMd = self.data.oMi[self.end_effector_id].actInv(oMdes)
#
#             err = pin.log(iMd).vector
#             if np.linalg.norm(err) < eps:
#                 success = True
#                 break
#
#             if it >= IT_MAX:
#                 print("Warning from pinocchioInverseKinematicsSolver: Maximum iterations reached without convergence!")
#                 success = False
#                 break
#
#             J = pin.computeJointJacobian(self.model, self.data, q,self.end_effector_id)
#             J = -np.dot(pin.Jlog6(iMd.inverse()), J)
#             v = -J.T.dot(np.linalg.solve(J.dot(J.T) + damp * np.eye(6), err))
#             q = pin.integrate(self.model, q, v * DT)
#
#             if verbose and it % 10 == 0:
#                 print(f"{it}: error = {err.T}")
#
#             it += 1
#
#         # Check joint limits
#         if success and (np.any(q < self.joint_limits_lower) or np.any(q > self.joint_limits_upper)):
#             print("Warning from pinocchioInverseKinematicsSolver: Joint limits violated!")
#             success = False
#
#         return q, success

