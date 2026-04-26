import time
import cv2
import numpy as np
import threading
import sys
import os

# Add the parent directory to the system path
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from Task_Red_StableTakeoff.control import Control
from Task.sensor import Camera
from flask import Flask, Response, render_template_string
from pymavlink import mavutil

# Web server setup
app = Flask(__name__)
web_frame = None
web_frame_lock = threading.Lock()

# Global states
drone = None
latest_camera_frame = None
is_flying = True

@app.route('/')
def index():
    return render_template_string('''
        <html>
            <head>
                <title>LOW-RES Red Line Follower Feed</title>
                <style>
                    body { text-align: center; font-family: Arial, sans-serif; background-color: #222; color: #fff; }
                    img { border: 2px solid #555; border-radius: 5px; margin-top: 20px; width: 640px; height: 480px; }
                </style>
            </head>
            <body>
                <h1>Live LOW-RES Red Line Follower</h1>
                <p>Tracking the red line at 320x240 for high performance.</p>
                <img src="/video_feed" />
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
            cv2.putText(blank, "Waiting for frames...", (100, 240), 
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

def camera_callback(frame):
    global latest_camera_frame
    # Downscale resolution to 320x240 for massive performance savings!
    # (cv2.INTER_AREA is the most efficient filter for downsampling)
    latest_camera_frame = cv2.resize(frame, (320, 240), interpolation=cv2.INTER_AREA)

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

def autonomous_flight_logic():
    global latest_camera_frame, drone, is_flying, web_frame
    
    # Tuning PID parameters
    FORWARD_SPEED = 0.15     # m/s
    TURN_P = 0.0015          # was 0.003, halved to reduce unwanted yaw
    TURN_D = 0.001
    LATERAL_P = 0.006        # was 0.002, increased 200%
    LATERAL_D = 0.001

    MAX_YAW_RATE = 0.15      # was 0.3, halved to cap yaw aggression
    MAX_LAT_VEL = 0.15       # m/s

    YAW_DEADBAND = 5         # pixels — ignore errors smaller than this to prevent yaw drift
    
    prev_ex = 0.0
    smooth_ex = 0.0
    ALPHA = 0.2              # EMA smoothing
    
    lost_frames = 0
    MAX_LOST_FRAMES = 400    # Give lots of time for search pattern before landing (was 50)
    search_ticks = 0
    
    print("Beginning Red Line Follow Sequence...")

    while is_flying:
        if latest_camera_frame is None:
            time.sleep(0.03)
            continue
            
        frame = latest_camera_frame.copy()
        display = frame.copy()
        fh, fw = frame.shape[:2]
        
        # 1. Isolate the bottom 40% of the screen for reliable line tracking
        roi_top = int(fh * 0.6)
        roi = frame[roi_top:fh, 0:fw]
        
        # 2. Convert to HSV & isolate Red
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        mask1 = cv2.inRange(hsv, np.array([0, 80, 80]), np.array([10, 255, 255]))
        mask2 = cv2.inRange(hsv, np.array([160, 80, 80]), np.array([179, 255, 255]))
        mask = cv2.bitwise_or(mask1, mask2)
        
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        mask = cv2.dilate(mask, np.ones((5, 5), np.uint8), iterations=2)
        
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        line_detected = False
        ex = 0
        
        if contours:
            # Find the largest contour (assuming it's the line)
            c = max(contours, key=cv2.contourArea)
            # Area threshold lowered to 100 because the frame is 4x smaller (res 320x240)
            if cv2.contourArea(c) > 100:
                line_detected = True
                M = cv2.moments(c)
                if M["m00"] != 0:
                    cx = int(M["m10"] / M["m00"])
                    cy = int(M["m01"] / M["m00"]) + roi_top  # Shift Y back to full frame size
                    
                    ex = cx - (fw // 2)
                    
                    # Draw detection
                    cv2.drawContours(display, [c], -1, (0, 0, 255), 2, offset=(0, roi_top))
                    cv2.circle(display, (cx, cy), 8, (0, 255, 0), -1)
                    cv2.line(display, (fw//2, cy), (cx, cy), (0, 255, 255), 2)
        
        if line_detected:
            lost_frames = 0  # Reset lost counter
            search_ticks = 0 # Reset search timer
            
            # Smooth the error
            smooth_ex = ALPHA * ex + (1.0 - ALPHA) * smooth_ex

            # Deadband — ignore tiny residual errors that cause yaw drift
            if abs(smooth_ex) < YAW_DEADBAND:
                smooth_ex = 0
            
            # PD Control
            yr_cmd = -(smooth_ex * TURN_P + (smooth_ex - prev_ex) * TURN_D)
            vy_cmd =  (smooth_ex * LATERAL_P + (smooth_ex - prev_ex) * LATERAL_D)
            prev_ex = smooth_ex
            
            # Clamp limits
            yr_cmd = float(np.clip(yr_cmd, -MAX_YAW_RATE, MAX_YAW_RATE))
            vy_cmd = float(np.clip(vy_cmd, -MAX_LAT_VEL, MAX_LAT_VEL))
            
            cv2.putText(display, f"TRACKING: ex={ex:.0f} yr={yr_cmd:.2f} vy={vy_cmd:.2f}",
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            
            # Send flight command
            drone.set_velocity(FORWARD_SPEED, vy_cmd, 0, yr_cmd)
        
        else:
            lost_frames += 1
            search_ticks += 1
            
            s_vx, s_vy = 0, 0
            state_lbl = "HOVER"
            
            if search_ticks < 20:   # 1s hover
                s_vx, s_vy = 0, 0
                state_lbl = "HOVER"
            elif search_ticks < 60: # 2s @ 0.1m/s right
                s_vx, s_vy = 0, 0.1
                state_lbl = "SEARCH RIGHT"
            elif search_ticks < 140: # 4s left
                s_vx, s_vy = 0, -0.1
                state_lbl = "SEARCH LEFT"
            elif search_ticks < 180: # 2s right center
                s_vx, s_vy = 0, 0.1
                state_lbl = "RETURN CENTER"
            elif search_ticks < 220: # 2s fwd
                s_vx, s_vy = 0.1, 0
                state_lbl = "SEARCH FORWARD"
            elif search_ticks < 300: # 4s back
                s_vx, s_vy = -0.1, 0
                state_lbl = "SEARCH BACKWARD"
            elif search_ticks < 340: # 2s fwd center
                s_vx, s_vy = 0.1, 0
                state_lbl = "RETURN CENTER"
            else:
                search_ticks = 0
                
            # Execute search
            drone.set_velocity(s_vx, s_vy, 0, 0)
            
            cv2.putText(display, f"LOST ({lost_frames}/{MAX_LOST_FRAMES}) - {state_lbl} (ticks={search_ticks})", 
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
            
            if lost_frames >= MAX_LOST_FRAMES:
                cv2.putText(display, "LANDING TRIGGERED", (fw//2 - 100, fh//2), 
                            cv2.FONT_HERSHEY_DUPLEX, 1, (0, 0, 255), 2)
                with web_frame_lock:
                    web_frame = display
                print(f"[FAILSAFE] Lost line for {MAX_LOST_FRAMES} frames. Triggering landing.")
                is_flying = False
                break
                
        # Draw ROI boundary
        cv2.line(display, (0, roi_top), (fw, roi_top), (255, 255, 255), 1)

        # Update Web Display
        with web_frame_lock:
            web_frame = display
            
        time.sleep(0.05)


def main():
    global drone, is_flying
    print("Starting Web Server...")
    web_thread = threading.Thread(target=start_web_server, daemon=True)
    web_thread.start()
    
    print("\n" + "="*50)
    print("Testing LOW-RES Red Line Follower (Auto-Land on end of line)")
    print("-> Open a browser on your main computer.")
    print("-> Go to: http://<raspberry-pi-ip-address>:5000")
    print("="*50 + "\n")
    
    drone = Control()
    
    print("Connecting to Camera Feed...")
    cam = Camera(host='127.0.0.1', port=9000)
    cam.start_thread(camera_callback)
    time.sleep(2) 

    # Takeoff to 1.0m using stable anti-overshoot logic (custom slow)
    drone.set_mode('GUIDED')
    drone.arm_motors()
    slow_accurate_takeoff(drone, 1.3)
    
    # Hand over to line-following loop
    try:
        is_flying = True
        auto_flight_worker = threading.Thread(target=autonomous_flight_logic)
        auto_flight_worker.start()
        
        while is_flying:
            time.sleep(1)
            
    except KeyboardInterrupt:
        print("\nInterrupted! Triggering Emergency Land.")
        is_flying = False
    
    print("\nLanding...")
    cam.stop_thread()
    drone.land()
    print("Test successfully completed.")

if __name__ == '__main__':
    main()