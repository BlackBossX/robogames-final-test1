import time
import cv2
import numpy as np
import threading
import sys
import os

# Add the parent directory to the system path so it can import from our Task folders
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

# Import the nicely stabilized takeoff logic and the camera feed
from Task_Red_StableTakeoff.control import Control
from Task.sensor import Camera
from flask import Flask, Response, render_template_string

# Web server setup
app = Flask(__name__)
web_frame = None
web_frame_lock = threading.Lock()

@app.route('/')
def index():
    return render_template_string('''
        <html>
            <head>
                <title>1.0m Hover & Red Line Detection Feed</title>
                <style>
                    body { text-align: center; font-family: Arial, sans-serif; background-color: #222; color: #fff; }
                    img { border: 2px solid #555; border-radius: 5px; margin-top: 20px; max-width: 100%; }
                </style>
            </head>
            <body>
                <h1>Live Hover Test Feed</h1>
                <p>Shows bounding boxes and the red line detection while hovering for 10s.</p>
                <img src="/video_feed" width="640" height="480" />
            </body>
        </html>
    ''')

def generate_frames():
    global web_frame
    while True:
        with web_frame_lock:
            frame = web_frame
            
        if frame is None:
            blank = np.zeros((480, 640, 3), dtype=np.uint8)
            cv2.putText(blank, "Waiting for OpenCV frames...", (100, 240), 
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)
            ret, buffer = cv2.imencode('.jpg', blank)
            frame_bytes = buffer.tobytes()
        else:
            ret, buffer = cv2.imencode('.jpg', frame)
            frame_bytes = buffer.tobytes()

        yield (b'--frame\r\n'
               b'Content-Type: image/jpeg\r\n\r\n' + frame_bytes + b'\r\n')
        
        time.sleep(0.05)

@app.route('/video_feed')
def video_feed():
    return Response(generate_frames(), mimetype='multipart/x-mixed-replace; boundary=frame')

def start_web_server():
    import logging
    log = logging.getLogger('werkzeug')
    log.setLevel(logging.ERROR)
    app.run(host='0.0.0.0', port=5000, threaded=True)

# Frame Processing logic tailored for Red
def process_frame(frame):
    global web_frame
    display = frame.copy()
    fh, fw = display.shape[:2]
    
    # Draw center crosshairs
    cv2.line(display, (fw//2 - 20, fh//2), (fw//2 + 20, fh//2), (0, 255, 255), 2)
    cv2.line(display, (fw//2, fh//2 - 20), (fw//2, fh//2 + 20), (0, 255, 255), 2)
    
    # Convert to HSV to detect the Red line
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    
    # Red bounds (requires two ranges as it wraps around 0/180)
    red_lower1 = np.array([0, 80, 80])
    red_upper1 = np.array([10, 255, 255])
    red_lower2 = np.array([160, 80, 80])
    red_upper2 = np.array([179, 255, 255])
    
    mask1 = cv2.inRange(hsv, red_lower1, red_upper1)
    mask2 = cv2.inRange(hsv, red_lower2, red_upper2)
    mask = cv2.bitwise_or(mask1, mask2)
    
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    mask = cv2.dilate(mask, np.ones((3, 3), np.uint8), iterations=2)
    
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    
    red_count = 0
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area > 500:  # MIN_CONTOUR_AREA
            red_count += 1
            x, y, w, h = cv2.boundingRect(cnt)
            # Draw a box around detected red objects
            cv2.rectangle(display, (x, y), (x+w, y+h), (0, 0, 255), 2)
            cv2.putText(display, "Red Line", (x, y-10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

    cv2.putText(display, f"Red Objects: {red_count}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)

    # Push the processed frame to the web server
    with web_frame_lock:
        web_frame = display

def main():
    print("Starting Web Server...")
    web_thread = threading.Thread(target=start_web_server, daemon=True)
    web_thread.start()
    
    print("\n" + "="*50)
    print("Testing 1.0m Hover + Red Line Detection over Web")
    print("-> Open a browser on your main computer.")
    print("-> Go to: http://<raspberry-pi-ip-address>:5000")
    print("="*50 + "\n")
    
    # 1. Connect to Drone using the new Stable Takeoff logic
    drone = Control()
    
    # 2. Start capturing camera feed and process immediately
    print("Connecting to Camera Feed...")
    cam = Camera(host='127.0.0.1', port=9000)
    cam.start_thread(process_frame)
    time.sleep(2)  # Give camera 2 seconds to warm up and fetch first frame

    # 3. Arm and Takeoff to 1.0m precisely
    drone.set_mode('GUIDED')
    drone.arm_motors()
    drone.takeoff(1.0)
    
    # 4. Hover for 10 seconds perfectly still while you watch the feed
    print("\nHovering and tracking for 10 seconds...")
    for i in range(10, 0, -1):
        print(f"Holding perfectly still... {i}s remaining")
        # You can continuously send zero velocity if you want it extra stiff, 
        # but ArduPilot holds position automatically in GUIDED mode.
        time.sleep(1)
        
    # 5. Land
    print("\nTime's up! Initiating Landing...")
    cam.stop_thread()
    drone.land()
    print("Test successfully completed.")

if __name__ == '__main__':
    main()