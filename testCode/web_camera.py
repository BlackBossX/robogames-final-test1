import cv2
import threading
import time
import numpy as np
from flask import Flask, Response, render_template_string

app = Flask(__name__)
latest_frame = None
frame_lock = threading.Lock()

def camera_thread():
    global latest_frame
    
    # Since we don't know what kind of stream is on port 9000, we check the most common formats.
    # It might be TCP, HTTP MJPG-Streamer, or UDP
    sources = [
        "tcp://127.0.0.1:9000",
        "http://127.0.0.1:9000/stream.mjpg",
        "http://127.0.0.1:9000/?action=stream",
        "http://127.0.0.1:9000",
        "udp://127.0.0.1:9000",
        0  # Fallback to direct USB/Pi camera 0
    ]
    
    cap = None
    for src in sources:
        print(f"Trying video source: {src} ...")
        cap = cv2.VideoCapture(src)
        if cap.isOpened():
            ret, frame = cap.read()
            if ret:
                print(f"+++ SUCCESSFULLY connected to: {src} +++")
                break
        if cap:
            cap.release()
        cap = None

    if cap is None or not cap.isOpened():
        print("FAILED to connect to any stream on port 9000 or /dev/video0.")
        return

    # Continuously read frames
    while True:
        ret, frame = cap.read()
        if ret:
            with frame_lock:
                latest_frame = frame.copy()
        else:
            time.sleep(0.01)

@app.route('/')
def index():
    return render_template_string('''
        <html>
            <head>
                <title>Drone Camera Feed</title>
                <style>
                    body { text-align: center; font-family: Arial, sans-serif; background-color: #222; color: #fff; }
                    img { border: 2px solid #555; border-radius: 5px; margin-top: 20px; max-width: 100%; }
                </style>
            </head>
            <body>
                <h1>Live Camera Stream</h1>
                <p>If the image is broken, OpenCV couldn't connect to port 9000.</p>
                <img src="/video_feed" width="640" height="480" />
            </body>
        </html>
    ''')

def generate_frames():
    global latest_frame
    while True:
        with frame_lock:
            frame = latest_frame
            
        if frame is None:
            # Yield a blank frame if nothing received yet
            blank = np.zeros((480, 640, 3), dtype=np.uint8)
            cv2.putText(blank, "Waiting for video feed...", (100, 240), 
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)
            ret, buffer = cv2.imencode('.jpg', blank)
            frame_bytes = buffer.tobytes()
        else:
            ret, buffer = cv2.imencode('.jpg', frame)
            frame_bytes = buffer.tobytes()

        yield (b'--frame\r\n'
               b'Content-Type: image/jpeg\r\n\r\n' + frame_bytes + b'\r\n')
        
        time.sleep(0.03)

@app.route('/video_feed')
def video_feed():
    return Response(generate_frames(), mimetype='multipart/x-mixed-replace; boundary=frame')

if __name__ == '__main__':
    # Start the OpenCV camera reader in the background
    t = threading.Thread(target=camera_thread, daemon=True)
    t.start()
    
    print("\n" + "="*50)
    print("Starting Web Server!")
    print("-> Open a browser on your main computer.")
    print("-> Go to: http://<raspberry-pi-ip-address>:5000")
    print("="*50 + "\n")
    
    app.run(host='0.0.0.0', port=5000, threaded=True)
