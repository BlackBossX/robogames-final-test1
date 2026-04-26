import time
from pymavlink import mavutil

def main():
    # 1. Connect to the drone
    print("Connecting to drone...")
    master = mavutil.mavlink_connection('udp:0.0.0.0:14550')
    master.wait_heartbeat()
    print(f"Connected! System ID: {master.target_system}")

    # 2. Change mode to GUIDED
    print("Setting mode to GUIDED...")
    mode_id = master.mode_mapping()['GUIDED']
    master.mav.set_mode_send(
        master.target_system,
        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        mode_id
    )
    time.sleep(2)

    # 3. Arm motors
    print("Arming motors...")
    master.arducopter_arm()
    master.motors_armed_wait()
    print("Motors armed!")

    # 4. Take off
    altitude = 1.0
    print(f"Taking off to {altitude} meters...")
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0, 0, 0, 0, 0, 0, 0, altitude
    )
    
    # Wait for the drone to reach the altitude
    time.sleep(10)

    # 5. Land
    print("Landing...")
    land_mode = master.mode_mapping()['LAND']
    master.mav.set_mode_send(
        master.target_system,
        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        land_mode
    )
    
    master.motors_disarmed_wait()
    print("Landed and disarmed successfully!")

if __name__ == '__main__':
    main()