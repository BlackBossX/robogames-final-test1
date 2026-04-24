'''
Camera interface to start the TCP camera thread and receive frames from the camera server.
'''

import threading
import time
import cv2
import numpy as np

class Camera:
    """Camera interface using standard OpenCV VideoCapture (TCP/HTTP/UDP/USB)"""
    def __init__(self, host='127.0.0.1', port=9000):
        self.host = host
        self.port = port
        self.thread_stop_event = None
        self.camera_thread = None
        self.cap = None

    def start_thread(self, callback):
        """Start the camera capture thread"""
        if self.thread_stop_event is not None:
            return  # already running
        self.thread_stop_event = threading.Event()

        def camera_thread():
            sources = [
                f"tcp://{self.host}:{self.port}",
                f"http://{self.host}:{self.port}/stream.mjpg",
                f"http://{self.host}:{self.port}/?action=stream",
                f"http://{self.host}:{self.port}",
                f"udp://{self.host}:{self.port}",
                0  # Fallback to direct USB/Pi camera 0
            ]
            
            for src in sources:
                print(f"Trying video source: {src} ...")
                self.cap = cv2.VideoCapture(src)
                if self.cap.isOpened():
                    ret, frame = self.cap.read()
                    if ret:
                        print(f"+++ SUCCESSFULLY connected to: {src} +++")
                        break
                if self.cap:
                    self.cap.release()
                self.cap = None

            if self.cap is None or not self.cap.isOpened():
                print(f"FAILED to connect to any stream on port {self.port} or /dev/video0.")
                self.thread_stop_event.set()
                return

            try:
                while not self.thread_stop_event.is_set():
                    ret, frame = self.cap.read()
                    if ret:
                        callback(frame)
                    else:
                        time.sleep(0.01)
            except Exception as e:
                print(f"Camera thread error: {e}")
            finally:
                if self.cap:
                    self.cap.release()
                self.thread_stop_event.set()

        self.camera_thread = threading.Thread(target=camera_thread, daemon=True)
        self.camera_thread.start()

    def stop_thread(self):
        """Stop the camera capture thread"""
        if self.thread_stop_event is not None:
            self.thread_stop_event.set()
            if self.camera_thread is not None:
                self.camera_thread.join(timeout=2)
            self.thread_stop_event = None
            self.camera_thread = None

    def is_running(self):
        return self.thread_stop_event is not None and not self.thread_stop_event.is_set()
    
    def __del__(self):
        """Destructor to ensure threads are stopped"""
        self.stop_thread()