import time
import cv2
import os
import csv
import statistics
import pyrealsense2 as rs

from src.module_camera import RealSenseNode
from src.module_tracker import HandTrackerNode
from src.module_filter import Position3DFilter, GestureDebouncer

GESTURE_ROT = {"Pointing_Up": 1, "Victory": -1}                  # CW = +1, CCW = -1
GESTURE_DO3 = {"Closed_Fist": 1, "Open_Palm": 0}
PYBULLET_GRIPPER = {1: "Close", 0: "Open"}
ROT_TEXT = {1: "CW", -1: "CCW", 0: "-"}


def _pop_latest_matched_result(tracker, pending, last_result_timestamp_ms):
    """Drain ready callbacks without blocking for a *new* camera frame.

    Each callback must be paired with its exact submitted RGB/depth context.
    Among callbacks ready now, keep the newest usable one (latest-only
    teleoperation). Stale/unknown callbacks never modify the filter or pose.
    Returns (matched_or_none, discarded_count, superseded_count).
    """
    latest = None
    discarded = 0
    superseded = 0
    while True:
        callback = tracker.pop_result()
        if callback is None:
            break
        timestamp_ms, result, callback_mono = callback
        context = pending.pop(timestamp_ms, None)
        if context is None or timestamp_ms <= last_result_timestamp_ms:
            discarded += 1
            continue
        candidate = (timestamp_ms, result, callback_mono, context)
        if latest is None or timestamp_ms > latest[0]:
            if latest is not None:
                superseded += 1
            latest = candidate
        else:
            superseded += 1
    return latest, discarded, superseded


class PerceptionWorker:
    def __init__(self, system):
        self.sys = system

    def run(self):
        print("[Perception] Initializing...")
        
        TCP_INDEX = 0
        sim_gripper = getattr(self.sys, "backend", None) == "pybullet"
        gripper_state = "Open" if sim_gripper else None
        do3_command = getattr(self.sys, "shared_do3_command", None) if getattr(self.sys,"robot_mode",None)=="RC" else None
        previous_do3 = None
        do3_episode = 0.0
        
        camera = RealSenseNode(playback_file=self.sys.playback_file)
        tracker = HandTrackerNode(model_path='model/gesture_recognizer.task')
        pending = {}
        last_result_timestamp_ms = -1
        matched_results = unmatched_results = evicted_frames = 0
        superseded_results = 0
        handoff_delays_ms = []
        os.makedirs('logs', exist_ok=True)
        camera_log = open(os.path.join('logs', f'{self.sys.log_prefix}_camera_timing.csv'), 'w', newline='', encoding='utf-8')
        camera_writer = csv.writer(camera_log)
        camera_writer.writerow(['frame_index','frame_received_mono_s','frame_interval_ms','rs_color_frame_no','rs_depth_frame_no'])
        last_camera_frame_mono = None
        camera_frame_count = 0
        
        tcp_filter = Position3DFilter(min_cutoff=0.005, beta=20.0, cutoff_max=15.0, reject_max_jump_mps=2.18, slew_limit_mps=1.0)
        debouncer = GestureDebouncer(min_score=0.7, press_s=0.15, release_s=0.0,
                                     min_score_by_label={"Open_Palm": 0.5, "Closed_Fist": 0.6, "Victory": 0.6, "Pointing_Up": 0.6})
        
        try:
            while self.sys.is_running:
                # Priority: consume a ready MediaPipe callback BEFORE attempting
                # camera.get_frames(). That call can delay pose publication by
                # almost a full frame cycle, even when inference is finished.
                match, invalid, skipped = _pop_latest_matched_result(
                    tracker, pending, last_result_timestamp_ms)
                unmatched_results += invalid
                superseded_results += skipped

                if match is None:
                    color_img, depth_frame, depth_arr, timestamp = camera.get_frames(timeout_ms=10)
                    frame_received_mono = time.perf_counter()

                    if color_img is not None:
                        camera_frame_count += 1
                        camera_interval_ms = None if last_camera_frame_mono is None else (frame_received_mono-last_camera_frame_mono)*1000
                        camera_writer.writerow([camera_frame_count, frame_received_mono, camera_interval_ms, camera.last_color_frame_number, camera.last_depth_frame_number])
                        last_camera_frame_mono = frame_received_mono
                        submit_mono = time.perf_counter()
                        mp_ts = tracker.recognize_async(color_img, timestamp)
                        pending[mp_ts] = (color_img, depth_frame, depth_arr, timestamp, frame_received_mono, submit_mono, camera.last_color_frame_number, camera.last_depth_frame_number)
                        if len(pending) > 8:
                            pending.pop(next(iter(pending)))
                            evicted_frames += 1

                    # A callback may have completed during camera acquisition.
                    match, invalid, skipped = _pop_latest_matched_result(
                        tracker, pending, last_result_timestamp_ms)
                    unmatched_results += invalid
                    superseded_results += skipped
                    if match is None:
                        time.sleep(.002)
                        continue

                matched_ts, result, callback_mono, context = match

                color_img, depth_frame, depth_arr, timestamp, frame_received_mono, submit_mono, color_no, depth_no = context

                if time.perf_counter()-frame_received_mono > .20:
                    unmatched_results += 1
                    continue

                matched_results += 1
                last_result_timestamp_ms = matched_ts
                t_s = timestamp / 1000.0

                tracker.set_result(result)
                color_img = tracker.draw_skeleton(color_img)
                landmarks = tracker.get_all_landmarks_pixel(color_img)
                gesture_raw, gesture_score = tracker.get_gesture()
                gesture_valid = gesture_raw if (gesture_raw in GESTURE_ROT or gesture_raw in GESTURE_DO3) else None

                rot_cmd = 0
                confirmed = None
                if landmarks:
                    if self.sys.teleop_active:
                        confirmed = debouncer.update(gesture_valid, gesture_score, t_s)
                    else:
                        debouncer.reset()
                    rot_cmd = GESTURE_ROT.get(confirmed, 0)

                # A confirmed gesture can command DO3 even when wrist depth is missing.
                do3 = GESTURE_DO3.get(confirmed)
                if do3_command is not None:
                    if do3 != previous_do3:
                        do3_episode = frame_received_mono
                        previous_do3 = do3
                    # Refresh only a currently observed confirmed gesture, not
                    # the debouncer's retained value during its release grace.
                    observed = (do3 is not None and gesture_raw == confirmed
                                and gesture_score >= debouncer.min_score_by_label.get(confirmed,debouncer.min_score))
                    do3_command.write((do3,do3_episode) if observed else None,frame_received_mono)
                if sim_gripper and do3 is not None:
                    gripper_state = PYBULLET_GRIPPER[do3]

                log_data_dict = {
                    "wall_time_s": time.time(), "frame_timestamp_s": t_s,
                    "frame_received_mono_s": frame_received_mono,
                    "vision_processing_ms": None,
                    "mp_timestamp_ms": matched_ts, "mp_submit_mono_s": submit_mono, "mp_callback_mono_s": callback_mono,
                    "mp_callback_latency_ms": (callback_mono-submit_mono)*1000,
                    "rs_color_frame_no": color_no, "rs_depth_frame_no": depth_no,
                    "raw_pos": None, "filt_pos": None,
                    "gesture_raw": gesture_raw, "gesture_score": gesture_score,
                    "rot_cmd": rot_cmd, "gripper_state": gripper_state,
                    "teleop_active": self.sys.teleop_active,
                }

                if landmarks:
                    if do3_command is not None and do3 is not None:
                        cv2.putText(color_img, f"DO3 command: {do3}", (20, 90),
                                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 255), 2, cv2.LINE_AA)
                    elif sim_gripper:
                        g_color = (0, 0, 255) if gripper_state == "Close" else (0, 255, 0)
                        cv2.putText(color_img, f"Gripper: {gripper_state}", (20, 90),
                                    cv2.FONT_HERSHEY_SIMPLEX, 1, g_color, 2, cv2.LINE_AA)
                    
                    if self.sys.teleop_active:
                        g_txt, g_col = f"Gesture: {gesture_raw or '-'} ({gesture_score:.2f}) -> {confirmed or '-'}", (0, 255, 255)
                    else:
                        g_txt, g_col = f"Gesture: {gesture_raw or '-'} ({gesture_score:.2f}) | HOLD SPACE", (160, 160, 160)
                    cv2.putText(color_img, g_txt, (20, 130),
                                cv2.FONT_HERSHEY_SIMPLEX, 1, g_col, 2, cv2.LINE_AA)
                    cv2.putText(color_img, f"Rot: {ROT_TEXT[rot_cmd]}", (20, 170),
                                cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 255), 2, cv2.LINE_AA)

                    uTCP, vTCP = landmarks[TCP_INDEX]
                    P_TCP_3D = camera.extract_3d_coordinates(uTCP, vTCP, depth_frame, depth_arr)

                    if P_TCP_3D:
                        log_data_dict["raw_pos"] = P_TCP_3D
                        P_TCP_3D = tcp_filter.filter(P_TCP_3D, t_s)
                        log_data_dict["filt_pos"] = P_TCP_3D
                        
                        u_disp, v_disp = rs.rs2_project_point_to_pixel(camera.intrinsics, P_TCP_3D)
                        cv2.circle(color_img, (uTCP, vTCP), 8, (0, 255, 255), cv2.FILLED)
                        cv2.circle(color_img, (int(u_disp), int(v_disp)), 8, (255, 0, 255), cv2.FILLED)
                        cv2.putText(color_img, f"TCP: X:{P_TCP_3D[0]:.3f} Y:{P_TCP_3D[1]:.3f} Z:{P_TCP_3D[2]:.3f} m", (20, 50), 
                                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 255), 2, cv2.LINE_AA)

                        pose_publish_mono = time.perf_counter()
                        handoff_delays_ms.append(max(0.0, (pose_publish_mono-callback_mono)*1000))
                        log_data_dict['vision_processing_ms'] = (pose_publish_mono-frame_received_mono)*1000
                        pose_data = {"position": P_TCP_3D, "rot_cmd": rot_cmd, "gripper": gripper_state,
                                    "frame_received_mono": frame_received_mono,
                                    "vision_publish_mono": pose_publish_mono,
                                    "camera_frame_timestamp_ms": timestamp, "mp_timestamp_ms": matched_ts,
                                    "mp_submit_mono": submit_mono, "mp_callback_mono": callback_mono,
                                    "rs_color_frame_no": color_no, "rs_depth_frame_no": depth_no}
                        self.sys.shared_pose.write(pose_data, t_s)

                    else:
                        self.sys.shared_pose.write(None, t_s)
                        cv2.putText(color_img, "[Perception WARN]: NO TCP DEPTH", (20, 50), 
                                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2, cv2.LINE_AA)
                else:
                    self.sys.shared_pose.write(None, t_s)
                    cv2.putText(color_img, "[Perception WARN]: NO HAND DETECTED", (20, 50), 
                                cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2, cv2.LINE_AA)
                    tcp_filter.reset()
                    debouncer.reset()

                self.sys.shared_log.write_vision(log_data_dict)

                self.sys.shared_frame.write(color_img)
                time.sleep(0.01)

        finally:
            print("[Perception] Closing ...")
            print(f"[Perception] Matched={matched_results}, Unmatched callbacks={unmatched_results}, "
                  f"Superseded ready callbacks={superseded_results}, Evicted frames={evicted_frames}")
            if handoff_delays_ms:
                delays = sorted(handoff_delays_ms)
                p95_index = min(len(delays) - 1, int(.95 * len(delays)))
                print(f"[Perception HANDOFF] callback->pose publish: median="
                      f"{statistics.median(delays):.2f}ms, p95={delays[p95_index]:.2f}ms, "
                      f">25ms={sum(v > 25 for v in delays)}/{len(delays)}")
            tracker.close()
            camera_log.close()
            camera.stop()
