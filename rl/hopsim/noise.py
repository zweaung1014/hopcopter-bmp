"""The odometry noise model and state paths, shared with Gazebo's odom_noise node: the code lives in
hopping_robot/JumpLib/odom_noise.py (docs/RL_hopping.md, section 5)."""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..',
                                'ros2_ws', 'src', 'hopping_robot'))

from hopping_robot.JumpLib.odom_noise import (  # noqa: E402,F401
    G, LEVELS, LEVEL_ORDER, AttitudeError, EstimatorPath, PoseSensor, RawPath, TruthPath,
    make_path, mat_to_quat_xyzw, quat_xyzw_to_mat, small_rot)
