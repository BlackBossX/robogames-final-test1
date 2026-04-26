import time
import sys
import os

# Allow imports from the project root
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from Task_Red_StableTakeoff.control import Control


def main():
    drone = Control()

    try:
        print("Setting mode to GUIDED...")
        drone.set_mode('GUIDED')

        print("Arming motors...")
        drone.arm_motors()

        print("Taking off to 1.0 m...")
        drone.takeoff(1.0)

        print("Hovering for 10 seconds...")
        for i in range(10, 0, -1):
            # Keep the drone commanded still during hover.
            drone.set_velocity(0, 0, 0, 0)
            print(f"Hover hold: {i}s remaining")
            time.sleep(1)

    except KeyboardInterrupt:
        print("Interrupted by user. Landing...")
    except Exception as e:
        print(f"Error during hover test: {e}")
    finally:
        print("Landing...")
        try:
            drone.land()
        except Exception as land_err:
            print(f"Landing command failed: {land_err}")


if __name__ == '__main__':
    main()
