"""Perception-only log for Direct EGM. Does not create old IK or PyBullet CSVs."""
import csv
import os
import queue
import threading

FIELDS = [
    "wall_time_s", "frame_timestamp_s", "raw_x", "raw_y", "raw_z",
    "filt_x", "filt_y", "filt_z", "gesture_raw", "gesture_score",
    "rot_cmd", "gripper_state", "teleop_active",
    "frame_received_mono_s",
    "mp_timestamp_ms", "mp_submit_mono_s", "mp_callback_mono_s", "mp_callback_latency_ms", 
    "rs_color_frame_no", "rs_depth_frame_no",
    "vision_processing_ms"]

class DirectVisionLogger:
    def __init__(self, prefix, out_dir="logs"):
        os.makedirs(out_dir, exist_ok=True)
        self.path = os.path.join(out_dir, f"{prefix}_direct_vision.csv")
        self._queue = queue.Queue(maxsize=4000)
        self.dropped = 0
        self._thread = threading.Thread(target=self._write, daemon=True)
        self._thread.start()
        print("[EGM VISION]", self.path)

    def write_vision(self, data):
        raw, filt = data.get("raw_pos"), data.get("filt_pos")
        row = {"frame_timestamp_s": data.get("frame_timestamp_s"),
               "gesture_raw": data.get("gesture_raw"),
               "gesture_score": data.get("gesture_score"),
               "rot_cmd": data.get("rot_cmd"),
               "gripper_state": data.get("gripper_state"),
               "teleop_active": int(bool(data.get("teleop_active"),),),
               "wall_time_s": data.get("wall_time_s"),
               "frame_received_mono_s": data.get("frame_received_mono_s"),
                "mp_timestamp_ms": data.get("mp_timestamp_ms"),
                "mp_submit_mono_s": data.get("mp_submit_mono_s"),
                "mp_callback_mono_s": data.get("mp_callback_mono_s"),
                "mp_callback_latency_ms": data.get("mp_callback_latency_ms"),
                "rs_color_frame_no": data.get("rs_color_frame_no"),
                "rs_depth_frame_no": data.get("rs_depth_frame_no"),
                "vision_processing_ms": data.get("vision_processing_ms"),
               }
        for prefix, pos in (("raw", raw),("filt", filt)):
            if pos is not None:
                for axis, value in zip("xyz",pos):
                    row[f"{prefix}_{axis}"] = float(value)
        try:
            self._queue.put_nowait(row)
        except queue.Full:
            self.dropped += 1

    def _write(self):
        with open(self.path, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=FIELDS)
            writer.writeheader()
            while True:
                item = self._queue.get()
                if item is None:
                    break
                writer.writerow(item)

    def close(self):
        self._queue.put(None)
        self._thread.join()
        if self.dropped:
            print(f"[EGM VISION] WARNING: dropped {self.dropped} frames")
