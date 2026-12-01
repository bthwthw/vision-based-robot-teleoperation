"""Read-only cuRobo FK diagnostic against ABB Home_tele EGM feedback.

Run from the project's root directory in the same environment used for worker_curobo.
This script never sends commands to the robot or starts the teleop workers.
"""
import math
from pathlib import Path

import numpy as np
import torch
from scipy.spatial.transform import Rotation as Rotation

from curobo.types.base import TensorDeviceType
from curobo.types.robot import RobotConfig
from curobo.util_file import load_yaml
from curobo.wrap.reacher.ik_solver import IKSolver, IKSolverConfig
from curobo.geom.types import WorldConfig
from curobo.geom.sdf.world import CollisionCheckerType

ROBOT_YAML = Path('assets/abb_irb1200_509_gripper/abb_robotiq.yml')
# Measured on Home_tele; not teleopHome on the real robot.
JOINTS_DEG = [0.0, 0.0, 0.0, 0.0, 30.0, 0.0]
EGM_TCP_M = np.array([0.52201, 0.0, 0.84810])
EGM_TCP_Q_WXYZ = np.array([0.5, 0.0, 0.86603, 0.0])
POINTER_OFFSET_M = np.array([-0.00192697, -0.00478986, 0.166486])


def quat_error_deg(q1, q2):
    # Rotation.from_quat expects xyzw; ABB/cuRobo use wxyz.
    a = Rotation.from_quat([*q1[1:], q1[0]])
    b = Rotation.from_quat([*q2[1:], q2[0]])
    return math.degrees((a.inv() * b).magnitude())


def main():
    if not ROBOT_YAML.is_file():
        raise FileNotFoundError(f'Missing {ROBOT_YAML.resolve()}: run from your project root')

    tensor_args = TensorDeviceType()
    data = load_yaml(str(ROBOT_YAML))
    kin = data['robot_cfg']['kinematics']
    print('YAML:', ROBOT_YAML)
    print('base_link:', kin.get('base_link'))
    print('ee_link:', kin.get('ee_link'))
    print('urdf_path:', kin.get('urdf_path'))

    # Mirror path resolution in uploaded worker_curobo.py.
    kin['urdf_path'] = str(Path(kin['urdf_path']).resolve())
    kin['asset_root_path'] = str(Path(kin['asset_root_path']).resolve())
    robot_cfg = RobotConfig.from_dict(data['robot_cfg'], tensor_args)
    world_cfg = WorldConfig.from_dict({'cuboid': {}})
    solver_cfg = IKSolverConfig.load_from_robot_config(
        robot_cfg, world_cfg,
        rotation_threshold=0.05,
        position_threshold=0.005,
        num_seeds=20,
        self_collision_check=True,
        self_collision_opt=True,
        collision_activation_distance=0.02,
        collision_checker_type=CollisionCheckerType.PRIMITIVE,
        tensor_args=tensor_args,
        use_cuda_graph=True,
    )
    solver = IKSolver(solver_cfg)
    q = torch.tensor([[math.radians(v) for v in JOINTS_DEG]],
                     dtype=torch.float32, device=tensor_args.device)
    fk = solver.fk(q)
    pos = fk.ee_position[0].detach().cpu().numpy()
    quat = fk.ee_quaternion[0].detach().cpu().numpy()

    print('JOINTS DEG:', JOINTS_DEG)
    print('cuRobo EE position (m):', np.round(pos, 6).tolist())
    print('cuRobo EE quat (wxyz):', np.round(quat, 6).tolist())
    print('ABB EGM telePointer TCP (m):', EGM_TCP_M.tolist())
    print('ABB EGM quat (wxyz):', EGM_TCP_Q_WXYZ.tolist())
    print('RAW position gap (mm):', round(float(np.linalg.norm(pos - EGM_TCP_M) * 1000), 2))
    print('RAW orientation gap (deg):', round(quat_error_deg(quat, EGM_TCP_Q_WXYZ), 4))

    # Only a diagnostic hypothesis: valid if cuRobo EE is actually ABB's tool0 flange.
    rot = Rotation.from_quat([*quat[1:], quat[0]])
    pos_if_flange = pos + rot.apply(POINTER_OFFSET_M)
    print('IF EE is tool0 -> pointer TCP (m):', np.round(pos_if_flange, 6).tolist())
    print('IF EE is tool0 -> position gap (mm):', round(float(np.linalg.norm(pos_if_flange - EGM_TCP_M) * 1000), 2))
    print('NOTE: Do not use the conditional offset without checking ee_link and URDF.')


if __name__ == '__main__':
    main()
