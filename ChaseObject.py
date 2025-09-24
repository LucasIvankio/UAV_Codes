import cv2
import numpy as np
from utils import drone  # Assumes drone.py is in the same directory
import time
from utils import vision



def main():
    cap = vision.init_camera() 
    drone.init_drone()
    drone.arm()
    time.sleep(1)
    desired_yaw = drone.update_current_yaw()
    
    drone.takeoff(1.8)
    time.sleep(1)

    last_obj_center = None
    prev_time = time.time()
    while True:

        # Calculate delta_time
        current_time = time.time()
        delta_time = current_time - prev_time
        prev_time = current_time
        # Get object center and area ratio
        obj_center, area_ratio = vision.get_object_info('yellow')
        # Keep drone facing initial direction
        drone.set_yaw_simple(desired_yaw, False)
        # If object is detected, compute control PID and send velocity commands
        if obj_center:
            # Get X and Y coordinates of the object center
            cx, cy = obj_center
            # Compute control PID
            vx, vy = vision.compute_control_pid(cx, cy, area_ratio, delta_time)
            # Send velocity commands to the drone
            drone.send_ned_velocity(vx, vy, 0, 0)
            # Update last object center            
            last_obj_center = obj_center
        # If no object is detected, search for the object
        else:
            print("Searching object...")
            # Search for the object using the last known center
            found = vision.search_for_object(last_obj_center)
            # If object is found, update desired yaw
            # Otherwise, break the loop
            if found:
                desired_yaw = drone.update_current_yaw()
                prev_time = time.time()
            else:
                print("Object not found.")
                break

        
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()

    drone.land()
    drone.disarm()


if __name__ == "__main__":
    main()