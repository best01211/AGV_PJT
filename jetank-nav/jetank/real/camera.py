"""Records camera video with a timestamp per frame, for building the SLAM map offline.

Timestamps use time.monotonic(), the same clock as the scan log, so SLAM poses
can be matched with sonar readings afterwards.
"""
import os
import threading
import time


class CameraRecorder(object):
    def __init__(self, hardware, folder):
        self._pipeline = hardware.camera_gstreamer
        self._video_path = os.path.join(folder, "video.avi")
        self._frames_path = os.path.join(folder, "frames.csv")
        self._stopping = threading.Event()
        self._thread = None
        self.frames = 0
        self.error = None

    def start(self):
        import cv2

        self._cv2 = cv2
        self._capture = cv2.VideoCapture(self._pipeline, cv2.CAP_GSTREAMER)
        ok, first = self._capture.read()
        if not ok or first is None:
            self._capture.release()
            raise RuntimeError("no frame from the camera pipeline; run hwcheck")
        self._thread = threading.Thread(target=self._record, args=(first,))
        self._thread.daemon = True
        self._thread.start()

    def _record(self, frame):
        size = (frame.shape[1], frame.shape[0])
        fourcc = self._cv2.VideoWriter_fourcc(*"MJPG")
        writer = self._cv2.VideoWriter(self._video_path, fourcc, 30.0, size)
        try:
            with open(self._frames_path, "w", encoding="utf-8") as times:
                while not self._stopping.is_set() and frame is not None:
                    writer.write(frame)
                    times.write("{},{:.6f}\n".format(self.frames, time.monotonic()))
                    self.frames += 1
                    ok, frame = self._capture.read()
                    if not ok:
                        self.error = "camera stopped delivering frames"
                        return
        finally:
            writer.release()
            self._capture.release()

    def stop(self):
        self._stopping.set()
        if self._thread is not None:
            self._thread.join()
