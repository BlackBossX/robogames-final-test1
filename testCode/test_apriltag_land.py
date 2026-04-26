import time
import cv2
import numpy as np
import threading
import sys
import os

# Add parent to path
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from Task_Red_StableTakeoff.control import Control
from Task.sensor import Camera
from flask import Flask, Response, render_template_string
from pymavlink import mavutil

# Web server setup
app = Flask(__name__)
web_frame = None
web_frame_lock = threading.Lock()

# Global states for autonomous control
drone = None
latest_camera_frame = None
autonomous_thread_active = True

@app.route('/')
def index():
    return render_template_string('''
        <html>
            <head>
                <title>AprilTag Centering & Landing Feed</title>
                <style>
                    body { text-align: center; font-family: Arial, sans-serif; background-color: #222; color: #fff; }
                    img { border: 2px solid #555; border-radius: 5px; margin-top: 20px; max-width: 100%; }
                </style>
            </head>
            <body>
                <h1>AprilTag Land Test</h1>
                <p>Shows AprilTag boxes, centering offsets, and autonomous landing status.</p>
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
            cv2.putText(blank, "Waiting for Camera...", (100, 240), 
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

# Callback to grab frames directly into processing logic
def camera_callback(frame):
    global latest_camera_frame
    latest_camera_frame = frame.copy()

def slow_accurate_takeoff(drone, target_altitude):
    print(f"Starting SLOW & ACCURATE liftoff sequence to {target_altitude}m...")
    # Buffer takeoff to safely leave ground effect
    drone.master.mav.command_long_send(
        drone.master.target_system, drone.master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0, 0, 0, 0, 0, 0, 0, 0.4
    )
    
    while True:
        msg = drone.master.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=1)
        if msg and msg.relative_alt / 1000.0 >= 0.2:
            print("Airborne! Ascending excruciatingly slow to avoid drift...")
            break
    
    # Push very slowly to target altitude
    while True:
        msg = drone.master.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=1)
        if not msg: continue
        current_alt = msg.relative_alt / 1000.0
        
        error = target_altitude - current_alt
        if error < 0.05:  # Within 5cm, stop perfectly
            print(f"Reached {target_altitude}m accurately. Hard Braking to hold height!")
            for _ in range(15):
                drone.set_velocity(0, 0, 0, 0)
                time.sleep(0.1)
            break
            
        climb_speed = max(0.05, min(0.15, error * 0.4))
        drone.set_velocity(0, 0, -climb_speed, 0)
        time.sleep(0.1)

def autonomous_landing_logic():
    global latest_camera_frame, drone, autonomous_thread_active, web_frame
    
    # ArUco Setup
    tag_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36H11)
    tag_params = cv2.aruco.DetectorParameters()
    tag_detector = cv2.aruco.ArucoDetector(tag_dict, tag_params)

    # Tuning constants for landing
    LOCK_THRESH_X   = 20        # px width allowable center deadzone (tigthened for accuracy)
    LOCK_THRESH_Y   = 20        # px height
    STABLE_NEED     = 10        # consecutive stable frames before landing
    
    TAG_ALIGN_P_LAT = 0.0015    # Proportional gain lateral
    TAG_ALIGN_P_FWD = 0.0015    # Proportional gain forward
    TAG_ALIGN_D_LAT = 0.0010    # Derivative gain lateral (dampens oscillation)
    TAG_ALIGN_D_FWD = 0.0010    # Derivative gain forward
    MAX_VEL         = 0.15      # m/s max drone correction speed
    
    stable = 0
    ex = 0
    ey = 0
    smooth_ex = 0.0
    smooth_ey = 0.0
    prev_ex = 0.0
    prev_ey = 0.0
    ALPHA = 0.15                # Slightly more responsive EMA
    
    search_ticks = 0            # Timer ticks for search pattern
    
    print("Beginning Tag Search & Center Routine...")

    while autonomous_thread_active:
        if latest_camera_frame is None:
            time.sleep(0.03)
            continue
            
        frame = latest_camera_frame.copy()
        
        fh, fw = frame.shape[:2]
        target_x = fw // 2
        target_y = fh // 2
        
        # Detect tags directly on the color image (Opencv ArUco will handle it automatically)
        # This preserves the color feed so you can run Red Line detection simultaneously
        corners, ids, _ = tag_detector.detectMarkers(frame)
        ex, ey = 0, 0
        tag_detected = False
        
        if ids is not None and len(ids) > 0:
            # Pick the largest tag
            best_area = 0
            best_corner = None
            best_id = None
            
            for i, tc in enumerate(corners):
                c = tc[0]
                w = np.linalg.norm(c[0] - c[1])
                h = np.linalg.norm(c[0] - c[3])
                area = w * h
                if area > best_area:
                    best_area = area
                    best_corner = tc
                    best_id = int(ids[i][0])
                    
            if best_corner is not None:
                tag_detected = True
                c = best_corner[0]
                cx = int(np.mean(c[:, 0]))
                cy = int(np.mean(c[:, 1]))
                ex = cx - target_x
                ey = cy - target_y
                
                # Draw on frame
                cv2.aruco.drawDetectedMarkers(frame, [best_corner], np.array([[best_id]]))
                cv2.circle(frame, (cx, cy), 10, (0, 255, 0), 2)
        
        # Draw Center Crosshairs
        cv2.drawMarker(frame, (target_x, target_y), (0, 255, 255), cv2.MARKER_CROSS, 18, 1)

        # Logic
        if tag_detected:
            search_ticks = 0 # Reset search timer
            
            # Smooth error
            smooth_ex = ALPHA * ex + (1.0 - ALPHA) * smooth_ex
            smooth_ey = ALPHA * ey + (1.0 - ALPHA) * smooth_ey
            
            centered = abs(ex) < LOCK_THRESH_X and abs(ey) < LOCK_THRESH_Y
            col = (0, 255, 0) if centered else (0, 180, 255)
            
            cv2.rectangle(frame, (0, 0), (fw, 32), (0, 0, 0), -1)
            cv2.putText(frame,
                        f"[TAG] raw=({ex:+d},{ey:+d}) stable={stable}/{STABLE_NEED}",
                        (6, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
                        
            if centered:
                stable += 1
                drone.set_velocity(0, 0, 0, 0)
                if stable >= STABLE_NEED:
                    cv2.putText(frame, "LANDING INIT", (fw//2 - 100, fh//2 - 50), cv2.FONT_HERSHEY_DUPLEX, 1, (0, 255, 0), 2)
                    with web_frame_lock:
                        web_frame = frame
                    print(f"LOCKED ON TARGET (stable {stable} frames)! Initiating Final Landing Sequence.")
                    drone.set_velocity(0, 0, 0, 0)
                    autonomous_thread_active = False # Stop the loop to land
                    break
            else:
                stable = 0
                # True PD (Proportional-Derivative) Control to rapidly stabilize without yo-yoing
                # +vy is right (increase cx), +vx is forward (increase cy)
                vx_c = -float(np.clip(smooth_ey * TAG_ALIGN_P_FWD + (smooth_ey - prev_ey) * TAG_ALIGN_D_FWD, -MAX_VEL, MAX_VEL))
                vy_c =  float(np.clip(smooth_ex * TAG_ALIGN_P_LAT + (smooth_ex - prev_ex) * TAG_ALIGN_D_LAT, -MAX_VEL, MAX_VEL))
                
                prev_ex = smooth_ex
                prev_ey = smooth_ey
                
                drone.set_velocity(vx_c, vy_c, 0, 0)
        else:
            # No tag seen -> Slow search pattern (hover, right, left, back, forward)
            stable = 0
            prev_ex = 0.0
            prev_ey = 0.0
            search_ticks += 1
            
            s_vx, s_vy = 0, 0
            # 1 tick ~= 0.05 seconds
            if search_ticks < 20:   # 1s
                s_vx, s_vy = 0, 0
                state_lbl = "HOVER"
            elif search_ticks < 60: # 2s @ 0.1m/s right
                s_vx, s_vy = 0, 0.1
                state_lbl = "SEARCH RIGHT"
            elif search_ticks < 140: # 4s @ 0.1m/s left
                s_vx, s_vy = 0, -0.1
                state_lbl = "SEARCH LEFT"
            elif search_ticks < 180: # 2s @ 0.1m/s right (back to center)
                s_vx, s_vy = 0, 0.1
                state_lbl = "RETURN CENTER"
            elif search_ticks < 220: # 2s @ 0.1m/s forward
                s_vx, s_vy = 0.1, 0
                state_lbl = "SEARCH FORWARD"
            elif search_ticks < 300: # 4s @ 0.1m/s backward
                s_vx, s_vy = -0.1, 0
                state_lbl = "SEARCH BACKWARD"
            elif search_ticks < 340: # 2s @ 0.1m/s forward (back to center)
                s_vx, s_vy = 0.1, 0
                state_lbl = "RETURN CENTER"
            else:
                search_ticks = 0     # loop
                s_vx, s_vy = 0, 0
                state_lbl = "HOVER"
                
            drone.set_velocity(s_vx, s_vy, 0, 0)
            
            cv2.rectangle(frame, (0, 0), (fw, 32), (0, 0, 0), -1)
            cv2.putText(frame, f"TAG LOST - {state_lbl} (ticks={search_ticks})", (30, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

        # Update Web Display
        with web_frame_lock:
            web_frame = frame
            
        time.sleep(0.05)


def main():
    global drone, autonomous_thread_active
    print("Starting Web Server...")
    web_thread = threading.Thread(target=start_web_server, daemon=True)
    web_thread.start()
    
    print("\n" + "="*50)
    print("Testing AprilTag Auto-Land Logic")
    print("-> Open a browser on your main computer.")
    print("-> Go to: http://<raspberry-pi-ip-address>:5000")
    print("="*50 + "\n")
    
    # 1. Connect Drone
    drone = Control()
    
    # 2. Start Camera Feed
    print("Connecting to Camera Feed...")
    cam = Camera(host='127.0.0.1', port=9000)
    cam.start_thread(camera_callback)
    time.sleep(2) 

    # 3. Takeoff with precisely stabilized red task logic (slow accurate custom)
    drone.set_mode('GUIDED')
    drone.arm_motors()
    slow_accurate_takeoff(drone, 1.3)
    
    # 4. Hand over control to autonomous vision thread
    try:
        autonomous_thread_active = True
        auto_landing_worker = threading.Thread(target=autonomous_landing_logic)
        auto_landing_worker.start()
        
        # Block the main thread right here until the landing thread decides it's time to land
        while autonomous_thread_active:
            time.sleep(1)
            
    except KeyboardInterrupt:
        print("\nInterrupted! Triggering Emergency Stop / Land.")
        autonomous_thread_active = False
    
    # 5. Land the drone securely
    print("\nDescending onto the AprilTag...")
    cam.stop_thread()
    drone.land()
    print("Test successfully completed.")

if __name__ == '__main__':
    main()