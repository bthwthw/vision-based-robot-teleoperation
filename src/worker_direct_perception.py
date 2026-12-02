"""Direct-only vision: preserve established RealSense playback + landmark pipeline.
The gesture recognizer model remains the hand landmark source; gesture *commands*
are not evaluated or published in translation-only EGM mode.
"""
import time
import cv2
import pyrealsense2 as rs
from src.module_camera import RealSenseNode
from src.module_tracker import HandTrackerNode
from src.module_filter import Position3DFilter

class DirectPerceptionWorker:
    def __init__(self, system):
        self.sys=system

    def run(self):
        camera = None
        tracker = None
        filt=Position3DFilter(min_cutoff=.005, beta=20., cutoff_max=15.,
                              reject_max_jump_mps=2.18, slew_limit_mps=1.0)
        try:
            camera=RealSenseNode(playback_file=self.sys.playback_file)
            tracker=HandTrackerNode(model_path='model/gesture_recognizer.task')
            while self.sys.is_running:
                img, depth, darr, timestamp = camera.get_frames()
                received=time.perf_counter()
                if img is None:
                    continue
                ts=float(timestamp)/1000.
                tracker.recognize_async(img, int(timestamp))
                points=tracker.get_all_landmarks_pixel(img)
                raw = filtered = None
                if points:
                    u,v=points[0]
                    raw=camera.extract_3d_coordinates(u,v,depth,darr)
                    if raw is not None:
                        filtered=filt.filter(raw,ts)
                        publish=time.perf_counter()
                        self.sys.shared_pose.write({
                            'position':filtered,
                            'frame_received_mono':received,
                            'vision_publish_mono':publish,
                            'camera_frame_timestamp_ms':timestamp,
                        },ts)
                        cv2.circle(img,(int(u),int(v)),8,(0,255,255),cv2.FILLED)
                        cv2.putText(img,'Hand XYZ (m): '+', '.join(f'{x:.3f}' for x in filtered),
                                    (18,42),cv2.FONT_HERSHEY_SIMPLEX,.7,(0,255,255),2)
                    else:
                        cv2.putText(img,'NO HAND DEPTH',(18,42),cv2.FONT_HERSHEY_SIMPLEX,.7,(0,0,255),2)
                else:
                    filt.reset()
                    cv2.putText(img,'NO HAND DETECTED',(18,42),cv2.FONT_HERSHEY_SIMPLEX,.7,(0,0,255),2)
                self.sys.shared_log.write_vision({
                    'frame_timestamp_s':ts,'raw_pos':raw,'filt_pos':filtered,
                    'teleop_active':self.sys.teleop_active,
                })
                self.sys.shared_frame.write(img)
                time.sleep(.01)
        except Exception as exc:
            self.sys.worker_errors.append(f'Perception: {exc}')
            self.sys.is_running=False
            print('[DIRECT PERCEPTION ERROR]',repr(exc))
        finally:
            print('[DIRECT PERCEPTION] Closed')
            if tracker is not None:
                tracker.close()
            if camera is not None:
                camera.stop()
