"""Non-blocking, EGM-specific time-series logger. All monotonic timestamps are PC-local."""
import csv
import os
import queue
import threading
import time

FIELDS = [
    't_mono_s','event','clutch_active','armed','inhibit','reason','guard_status',
    'frame_received_mono_s','vision_publish_mono_s','vision_frame_timestamp_ms',
    'perception_ms','vision_age_ms','egm_rx_interval_ms','egm_packet_process_ms',
    'hand_x_m','hand_y_m','hand_z_m',
    'raw_target_x_m','raw_target_y_m','raw_target_z_m',
    'ref_x_m','ref_y_m','ref_z_m','actual_x_m','actual_y_m','actual_z_m',
    'raw_target_error_mm','ref_follow_error_mm','target_ref_gap_mm',
    'command_speed_mm_s','actual_speed_mm_s','ref_speed_mm_s',
    'sigma_min_ref','actual_angular_speed_deg_s','actual_joint_speed_max_deg_s','shutdown_state',
    'q1_deg','q2_deg','q3_deg','q4_deg','q5_deg','q6_deg',
    'mci_state','rapid_state','motor_state','seq','dropped_rows',
    'vision_mp_timestamp_ms','vision_mp_submit_mono_s','vision_mp_callback_mono_s',
    'vision_rs_color_frame_no','vision_rs_depth_frame_no',
    'abb_seqno','abb_header_tm_ms','abb_feedback_sec','abb_feedback_usec',
    'abb_planned_sec','abb_planned_usec',
    'abb_planned_x_mm','abb_planned_y_mm','abb_planned_z_mm','abb_utilization_rate',
    'abb_dt_ms','abb_dt_source','abb_seq_step','egm_clock_fault','motion_dt_ms','rc_gap_tolerated','rc_relative_rx_delay_ms',
    'rot_cmd','selected_tool_axis','rotation_status','stop_type','stop_lead_deg','stop_ref_step_deg',
    'angular_ref_follow_error_deg','angular_target_error_deg','angular_ref_speed_deg_s',
    'rot_target_qw','rot_target_qx','rot_target_qy','rot_target_qz',
    'ref_qw','ref_qx','ref_qy','ref_qz',
    'actual_qw','actual_qx','actual_qy','actual_qz',
    'translation_status','linear_ref_accel_mm_s2','linear_ref_jerk_mm_s3',
    'angular_ref_accel_deg_s2','angular_ref_jerk_deg_s3',
    # EGM_DIAG_DESIRED_V_TIMING_V1: diagnostic extras; all old fields retained
    'diag_track_called',
    'diag_desired_v_x_m_s',
    'diag_desired_v_y_m_s',
    'diag_desired_v_z_m_s',
    'diag_desired_speed_mm_s',
    'diag_target_gap_before_motion_mm',
    'diag_motion_v_x_m_s',
    'diag_motion_v_y_m_s',
    'diag_motion_v_z_m_s',
    'diag_motion_a_x_m_s2',
    'diag_motion_a_y_m_s2',
    'diag_motion_a_z_m_s2',
    'diag_rx_mono_s',
    'diag_send_start_mono_s',
    'diag_send_end_mono_s',
    'diag_prev_loop_end_mono_s',
]

class EgmMetricsLogger:
    def __init__(self, session_prefix=None, out_dir='logs'):
        os.makedirs(out_dir, exist_ok=True)
        session_prefix = session_prefix or f'PB_{time.strftime("%Y%m%d_%H%M%S")}'
        self.path = os.path.join(out_dir, f'{session_prefix}_direct_met.csv')
        self.queue = queue.Queue(maxsize=8000)
        self.dropped = 0
        self.thread = threading.Thread(target=self._run, name='EgmMetricsWriter', daemon=True)
        self.thread.start()
        print('[EGM METRICS] Logging:', self.path)

    def push(self, row):
        try:
            self.queue.put_nowait(row)
        except queue.Full:
            self.dropped += 1

    def _run(self):
        with open(self.path,'w',newline='',encoding='utf-8',buffering=128*1024) as f:
            w = csv.DictWriter(f,fieldnames=FIELDS,extrasaction='ignore')
            w.writeheader()
            while True:
                row = self.queue.get()
                if row is None:
                    self.queue.task_done()
                    break
                w.writerow(row)
                self.queue.task_done()
            f.flush()

    def close(self):
        self.queue.put(None)
        self.thread.join(timeout=4)
        if self.dropped:
            print('[EGM METRICS] WARNING dropped rows:', self.dropped)
        print('[EGM METRICS] Saved:',self.path)
