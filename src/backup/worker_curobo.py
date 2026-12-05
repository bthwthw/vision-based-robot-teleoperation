import math
import time
from pathlib import Path
import numpy as np
import torch
from scipy.spatial.transform import Rotation as R

from curobo.types.base import TensorDeviceType
from curobo.types.math import Pose
from curobo.types.robot import RobotConfig
from curobo.util_file import load_yaml
from curobo.wrap.reacher.ik_solver import IKSolver, IKSolverConfig
from curobo.geom.types import WorldConfig
from curobo.geom.sdf.world import CollisionCheckerType

ROT_RATE_RAD_S = math.radians(20.0)
JOINT_SIGN = {4: 1.0, 5: 1.0, 6: 1.0}
STALE_S = 0.15
DT_MAX = 0.1

def joint_axis_world(fk_fn, q_t, idx, eps=0.05):
    q2 = q_t.clone()
    q2[0, idx] += eps
    quats = fk_fn(torch.cat([q_t, q2], dim=0)).ee_quaternion.detach().cpu().numpy()
    r0 = R.from_quat([quats[0, 1], quats[0, 2], quats[0, 3], quats[0, 0]])
    r1 = R.from_quat([quats[1, 1], quats[1, 2], quats[1, 3], quats[1, 0]])
    rv = (r1 * r0.inv()).as_rotvec()
    n = np.linalg.norm(rv)
    return rv / n if n > 1e-9 else None

class cuRoboControllerWorker:
    def __init__(self, system):
        self.sys = system

    def run(self):
        print("[Controller] Initializing...")
        tensor_args = TensorDeviceType()
        robot_file = "assets/abb_irb1200_509_gripper/abb_robotiq.yml"

        yml_data = load_yaml(robot_file)
        kinematics_cfg = yml_data["robot_cfg"]["kinematics"]
        kinematics_cfg["urdf_path"] = str(Path(kinematics_cfg["urdf_path"]).resolve())
        kinematics_cfg["asset_root_path"] = str(Path(kinematics_cfg["asset_root_path"]).resolve())

        BOX_COLLISION_SIZE = [0.06, 0.06, 0.06]

        world_config = {
            "cuboid": {
                "table": {"dims": [0.6, 1.0, 0.1], "pose": [0.45, 0.0, 0.35, 1, 0, 0, 0]},
                "box_0": {"dims": BOX_COLLISION_SIZE, "pose": [0.45, -0.25, 0.44, 1, 0, 0, 0]},
                "box_1": {"dims": BOX_COLLISION_SIZE, "pose": [0.40, -0.30, 0.44, 1, 0, 0, 0]},
                "box_2": {"dims": BOX_COLLISION_SIZE, "pose": [0.50, -0.20, 0.44, 1, 0, 0, 0]},
            }
        }
        world_cfg = WorldConfig.from_dict(world_config)

        robot_cfg = RobotConfig.from_dict(yml_data["robot_cfg"], tensor_args)
        ik_config = IKSolverConfig.load_from_robot_config(
            robot_cfg, world_cfg, rotation_threshold=0.05, position_threshold=0.005,
            num_seeds=20, self_collision_check=True, self_collision_opt=True,
            collision_activation_distance=0.02, collision_checker_type=CollisionCheckerType.PRIMITIVE,
            tensor_args=tensor_args, use_cuda_graph=True,
        )
        ik_solver = IKSolver(ik_config)
        print("[Controller] cuRobo IK Solver ready")

        retract_q = ik_solver.robot_config.kinematics.cspace.retract_config
        retract_q = retract_q.detach().cpu().numpy()
        custom_home_deg = [0.0, 0.0, 0.0, 0.0, 90.0, 90.0]
        retract_list = [math.radians(deg) for deg in custom_home_deg]

        retract_tensor = torch.tensor([retract_list], dtype=torch.float32, device=tensor_args.device)
        retract_fk = ik_solver.fk(retract_tensor)

        robot_base_pos = retract_fk.ee_position[0].cpu().numpy().tolist()
        robot_base_quat_wxyz = retract_fk.ee_quaternion[0].cpu().numpy().tolist()

        print(f"[Controller] TCP init: Pos={[round(float(p), 3) for p in robot_base_pos]}, Quat={[round(float(q), 3) for q in robot_base_quat_wxyz]}")

        has_egm = hasattr(self.sys, "shared_egm")
        if has_egm:
            self.sys.shared_egm.write_home(robot_base_pos, robot_base_quat_wxyz, custom_home_deg)
            self.sys.shared_egm.write_target(robot_base_pos, robot_base_quat_wxyz)

        print("[Controller] cuRobo Warm-up...")
        dummy_pos = torch.tensor([robot_base_pos], dtype=torch.float32, device=tensor_args.device)
        dummy_quat = torch.tensor([robot_base_quat_wxyz], dtype=torch.float32, device=tensor_args.device)
        dummy_goal = Pose(dummy_pos, dummy_quat)

        for _ in range(10):
            ik_solver.solve_batch(dummy_goal)

        print("[Controller] Waiting for PyBullet scene...")
        if not self.sys.scene_ready.wait(timeout=15.0):
            print("[Controller WARN] Using placeholder obstacles")
        else:
            box_poses = self.sys.shared_box_poses.read()
            if box_poses:
                for bp in box_poses:
                    qx, qy, qz, qw = bp["quaternion_xyzw"]
                    box_pose = Pose(
                        position=torch.tensor([bp["position"]], dtype=torch.float32, device=tensor_args.device),
                        quaternion=torch.tensor([[qw, qx, qy, qz]], dtype=torch.float32, device=tensor_args.device),
                    )
                    ik_solver.world_coll_checker.update_obstacle_pose(name=bp["name"], w_obj_pose=box_pose)
                print(f"[Controller] Synced {len(box_poses)} box poses into cuRobo collision world")

        self.sys.system_ready = True
        print("[Controller] cuRobo Warm-up done")

        hand_start_pos = None
        last_q_solution = None
        last_robot_target_pos = robot_base_pos

        R_home = R.from_quat([robot_base_quat_wxyz[1], robot_base_quat_wxyz[2], robot_base_quat_wxyz[3], robot_base_quat_wxyz[0]])
        robot_target_rot = R_home

        core_mapping = [
            [1, 0, 0],
            [0, 0, -1],
            [0, 1, 0]
        ]
        gain = 1.5
        P_map = np.array(core_mapping) * gain
        M_trans = R_home.as_matrix() @ P_map

        has_pb_state = hasattr(self.sys, "shared_pb_state")
        if not has_pb_state:
            print("[Controller WARN] self.sys.shared_pb_state not found")

        goal_pos_tensor = torch.zeros((1, 3), dtype=torch.float32, device=tensor_args.device)
        goal_quat_tensor = torch.zeros((1, 4), dtype=torch.float32, device=tensor_args.device)

        last_ts = None
        t_ts_change = time.perf_counter()
        t_prev_loop = time.perf_counter()
        prev_sel = self.sys.selected_joint
        rot_block = False

        try:
            while self.sys.is_running:
                t_loop_start = time.perf_counter()
                dt = min(t_loop_start - t_prev_loop, DT_MAX)
                t_prev_loop = t_loop_start

                t0 = time.perf_counter()
                pose_dict, ts = self.sys.shared_pose.read()
                t_read_pose_ms = (time.perf_counter() - t0) * 1000.0

                if pose_dict is None or pose_dict["position"] is None:
                    time.sleep(0.005)
                    continue

                if ts != last_ts:
                    last_ts = ts
                    t_ts_change = t_loop_start
                pose_fresh = (t_loop_start - t_ts_change) < STALE_S

                if self.sys.request_toggle_teleop:
                    self.sys.teleop_active = not self.sys.teleop_active
                    self.sys.request_toggle_teleop = False

                    if self.sys.teleop_active:
                        raw_hand_pos = pose_dict["position"]
                        hand_start_pos = (raw_hand_pos.tolist() if isinstance(raw_hand_pos, np.ndarray) else list(raw_hand_pos))[:3]
                        robot_base_pos = last_robot_target_pos
                        print(f"[Controller] -> START CONTROL")
                    else:
                        print("[Controller] -> STOP CONTROL")

                if not self.sys.teleop_active:
                    if last_q_solution is not None:
                        gripper_opening = 1.0 if pose_dict["gripper"] == "Close" else 0.0
                        q_log = last_q_solution.cpu().numpy().flatten().tolist()[:6]
                        self.sys.shared_joints.write(q_log + [gripper_opening], time.time())
                    time.sleep(0.01)
                    continue

                raw_hand_pos = pose_dict["position"]
                raw_hand_pos = raw_hand_pos.tolist() if isinstance(raw_hand_pos, np.ndarray) else list(raw_hand_pos)

                delta_hand_cam = np.array(raw_hand_pos[:3]) - np.array(hand_start_pos)
                delta_robot = M_trans @ delta_hand_cam
                robot_target_pos = [robot_base_pos[i] + delta_robot[i] for i in range(3)]

                sel = self.sys.selected_joint
                if sel != prev_sel:
                    rot_block = True
                    prev_sel = sel
                rot_cmd = int(pose_dict.get("rot_cmd", 0)) if pose_fresh else 0
                if rot_cmd == 0:
                    rot_block = False
                rot_eff = 0 if rot_block else rot_cmd

                candidate_rot = robot_target_rot
                rotating = False
                if rot_eff != 0:
                    q_axis = last_q_solution.view(1, -1) if last_q_solution is not None else retract_tensor
                    axis = joint_axis_world(ik_solver.fk, q_axis, sel - 1)
                    if axis is not None:
                        angle = JOINT_SIGN.get(sel, 1.0) * rot_eff * ROT_RATE_RAD_S * dt
                        candidate_rot = R.from_rotvec(axis * angle) * robot_target_rot
                        rotating = True

                target_quat_xyzw = candidate_rot.as_quat()
                robot_target_quat = [target_quat_xyzw[3], target_quat_xyzw[0], target_quat_xyzw[1], target_quat_xyzw[2]]

                t_start = time.time()

                goal_pos_tensor.copy_(torch.tensor([robot_target_pos], dtype=torch.float32))
                goal_quat_tensor.copy_(torch.tensor([robot_target_quat], dtype=torch.float32))
                goal = Pose(goal_pos_tensor, goal_quat_tensor)

                seed_config = None
                if last_q_solution is not None:
                    seed_config = last_q_solution.view(1, 1, -1).repeat(1, ik_config.num_seeds, 1)

                result = ik_solver.solve_batch(goal, seed_config=seed_config)
                curobo_latency_ms = (time.time() - t_start) * 1000.0

                gripper_opening = 1.0 if pose_dict["gripper"] == "Close" else 0.0
                is_success = bool(result.success[0].item()) if hasattr(result.success[0], "item") else bool(result.success[0])
                if has_egm:
                    self.sys.shared_egm.write_ik(is_success, rotating)

                rot_committed = None
                q_logged = [0.0] * 6
                if is_success:
                    q_solution = result.solution[0]
                    if hasattr(q_solution, "cpu"):
                        q_solution = q_solution.cpu().numpy()
                    q_solution = np.atleast_1d(q_solution).flatten().tolist()
                    # print(f"[Controller-IK-OK] Joints (cuRobo): {[round(float(j), 3) for j in q_solution[:6]]}")
                    q_logged = q_solution[:6]

                    self.sys.shared_joints.write(q_solution[:6] + [gripper_opening], time.time())
                    last_q_solution = torch.tensor(q_solution[:6], dtype=torch.float32, device=tensor_args.device)

                    last_robot_target_pos = robot_target_pos
                    robot_target_rot = candidate_rot
                    if has_egm:
                        self.sys.shared_egm.write_target(robot_target_pos, robot_target_quat)
                    if rotating:
                        rot_committed = 1
                else:
                    # print(f"[Controller-IK-FAIL] Cannot find valid joint configuration for target position: {[round(float(p), 3) for p in robot_target_pos]}")
                    last_joints, _ = self.sys.shared_joints.read()
                    if last_joints is not None and len(last_joints) >= 7:
                        q_logged = last_joints[:6]
                        self.sys.shared_joints.write(last_joints[:6] + [gripper_opening], time.time())
                    if rotating:
                        rot_committed = 0

                t_pb0 = time.perf_counter()
                pb_pos_logged, pb_quat_logged = [0.0] * 3, [1.0, 0.0, 0.0, 0.0]
                pb_q_logged = [0.0] * 6
                if has_pb_state:
                    pb_state, _pb_ts = self.sys.shared_pb_state.read()
                    if pb_state is not None:
                        pb_pos_logged = pb_state.get("tcp_pos", pb_pos_logged)
                        pb_quat_logged = pb_state.get("tcp_quat_wxyz", pb_quat_logged)
                        pb_q_logged = pb_state.get("q", pb_q_logged)
                t_pb_query_ms = (time.perf_counter() - t_pb0) * 1000.0

                t_sleep0 = time.perf_counter()
                time.sleep(0.01)
                t_sleep_ms = (time.perf_counter() - t_sleep0) * 1000.0
                t_loop_total_ms = (time.perf_counter() - t_loop_start) * 1000.0

                t_log0 = time.perf_counter()
                egm_st = self.sys.shared_egm.read_status() if has_egm else {}
                ctrl_log = {
                    "frame_timestamp_s": ts,
                    "curobo_time_ms": curobo_latency_ms,
                    "ik_success": 1 if is_success else 0,
                    "selected_joint": sel,
                    "rot_cmd": rot_eff,
                    "rot_committed": rot_committed,
                    "tgt_tcp_pos": robot_target_pos,
                    "tgt_tcp_quat": robot_target_quat,
                    "pb_tcp_pos": pb_pos_logged,
                    "pb_tcp_quat": pb_quat_logged,
                    "q_tgt": q_logged,
                    "pb_q": pb_q_logged,
                    "t_read_pose_ms": t_read_pose_ms,
                    "t_pb_query_ms": t_pb_query_ms,
                    "t_sleep_ms": t_sleep_ms,
                    "t_loop_total_ms": t_loop_total_ms,
                    "egm_warn": "|".join(egm_st.get("warnings", [])),
                    "egm_lag_mm": egm_st.get("lead_mm"),
                    "egm_ref_gap_mm": egm_st.get("tgt_gap_mm"),
                }
                self.sys.shared_log.write_control(ctrl_log)
                t_log_enqueue_ms = (time.perf_counter() - t_log0) * 1000.0
                if t_log_enqueue_ms > 5.0:
                    print(f"[Controller WARN] write_control enqueue: {t_log_enqueue_ms:.1f}ms")

        finally:
            print("[Controller] Closing ...")