import numpy as np
import pinocchio
from pathlib import Path
from sys import argv

# … your model‐loading boilerplate …
urdf_filename = argv[1] if len(argv) > 1 else "/home/wxyluna/.../med.urdf"
model = pinocchio.buildModelFromUrdf(str(urdf_filename),     # keep fixed joints
                                     meshDir="",              # or your meshes dir
                                     verbose=False,
                                     prefix="",
                                     removeFixedJointNodes=False)
data = model.createData()

# your q…
q = np.array([1.5403,0.6433,-0.0801,-0.6597,-0.0150,1.0851,-0.9495])

# 1) do the usual joint‑kinematics
pinocchio.forwardKinematics(model, data, q)

# 2) now build _all_ the frame placements
pinocchio.updateFramePlacements(model, data)
# (in newer Pinocchio you can also do:)
# pinocchio.framesForwardKinematics(model, data, q)

# 3) iterate over every frame in the model
for frame in model.frames:
    oMf = data.oMf[frame.id]
    t   = oMf.translation.flatten().tolist()
    print("{:<30} : {:8.4f} {:8.4f} {:8.4f}".format(frame.name, *t))
