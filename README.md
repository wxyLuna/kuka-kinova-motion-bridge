# iiwa-kinova-motion-bridge

This repository provides utilities for converting robot motions between the **KUKA LBR iiwa** and **Kinova Gen series** robotic arms. Built on top of [Pinocchio](https://github.com/stack-of-tasks/pinocchio) for kinematics/dynamics and [Urchin](https://github.com/dfki-ric/urchin) for URDF parsing and manipulation. It enables transformation of trajectories, joint configurations, and kinematic representations between the two platforms.

It is important to determine the transformation matrix between the original workspace's robot base and target workspace's robot base. 
It is necessary to prepare your own robot arm urdf that is calibrated with ground truth.

---

## Features
- Forward and inverse kinematics conversion using Pinocchio.
- Utilities to map joint configurations between KUKA iiwa and Kinova arms.
- Motion conversion pipelines:  
  - KUKA → Kinova  
  - Kinova → KUKA
