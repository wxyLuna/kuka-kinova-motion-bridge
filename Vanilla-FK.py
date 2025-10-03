import pinocchio as pin
import numpy as np


class PinocchioForwardKinematicsSolver:
    def __init__(self):
        urdf_filename = "/home/wxyluna/my_project/rtd-deform-python/urdfs/med/lbr_iiwa14_r820.urdf"
        self.model = pin.buildModelFromUrdf(urdf_filename)
        self.data = self.model.createData()

        # Get the joint ID for joint7 (assumed to be the end-effector)
        self.end_effector_joint_name = "gripper_fingers"
        self.end_effector_joint_id = self.model.getJointId(self.end_effector_joint_name)

        # Print joint list for reference
        for i, name in enumerate(self.model.names):
            print(f"Joint {i}: {name}")
        print("End-effector joint ID:", self.end_effector_joint_id)

    def compute_fk(self, q: np.ndarray):
        if len(q) != self.model.nq:
            raise ValueError(f"Expected {self.model.nq} joints, got {len(q)}")

        # Compute forward kinematics
        pin.forwardKinematics(self.model, self.data, q)

        # Get SE3 transformation of the end-effector joint
        ee_pose = self.data.oMi[self.end_effector_joint_id]  # world to joint7
        for name, oMi in zip(self.model.names, self.data.oMi):
            print("{:<24} : {: } {: } {: }".format(name, *oMi.translation.T.flat))
        return ee_pose


if __name__ == "__main__":
    fk_solver = PinocchioForwardKinematicsSolver()
    q = np.array( [1.5403,0.6433,-0.0801,-0.6597,-0.0150,1.0851,-0.9495])

    ee_pose = fk_solver.compute_fk(q)
    print("Translation:", ee_pose.translation.T)
    print("Rotation:\n", ee_pose.rotation)

