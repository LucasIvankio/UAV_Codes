import cv2
import numpy as np
import time
from utils import drone 
# Camera settings
FRAME_WIDTH = 320
FRAME_HEIGHT = 240
FRAME_CENTER_X = FRAME_WIDTH // 2
FRAME_CENTER_Y = FRAME_HEIGHT // 2

# Object detection settings (HSV color range for filtering)
# Red color range (hue 0-10)
LOWER_RED = np.array([0, 120, 70])
UPPER_RED = np.array([10, 255, 255])

# Green color range (hue 40-70)
LOWER_GREEN = np.array([40, 70, 70])
UPPER_GREEN = np.array([70, 255, 255])

# Blue color range (hue 100-130)
LOWER_BLUE = np.array([100, 150, 0])
UPPER_BLUE = np.array([130, 255, 255])

# Yellow color range (hue 20-30)
LOWER_YELLOW = np.array([20, 100, 100])
UPPER_YELLOW = np.array([30, 255, 255])

# Control parameters
CENTER_TOLERANCE = 20  # pixels
AREA_TARGET = 0.1      # Target area ratio (50% of image)
AREA_TOLERANCE = 0.03  # Acceptable area error

# Velocity scaling factors (tune as needed)
VX_SCALE = 0.0015
VY_SCALE = 0.0015
VZ_SCALE = 0.5
MIN_ALTITUDE = 0.5 # Minimum altitude in meters
MAX_ALTITUDE = 2.0 # Maximum altitude in meters

MAX_SPEED = 0.1  # Maximum speed in m/s

def init_camera():
    global cap
    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        print("Error: Could not open camera.")
        return None
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_HEIGHT)
    cap.set(cv2.CAP_PROP_FPS, 10)
    return cap

def get_object_info(color='red'):
    ret, frame = cap.read()
    if not ret:
        return None, 0
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    # Choose color to detect: 'red', 'green', 'blue', or 'yellow'
    COLOR_TO_DETECT = color

    if COLOR_TO_DETECT == 'red':
        lower, upper = LOWER_RED, UPPER_RED
    elif COLOR_TO_DETECT == 'green':
        lower, upper = LOWER_GREEN, UPPER_GREEN
    elif COLOR_TO_DETECT == 'blue':
        lower, upper = LOWER_BLUE, UPPER_BLUE
    elif COLOR_TO_DETECT == 'yellow':
        lower, upper = LOWER_YELLOW, UPPER_YELLOW
    else:
        lower, upper = LOWER_RED, UPPER_RED  # Default to red

    mask = cv2.inRange(hsv, lower, upper)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None, 0
    largest = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(largest)
    M = cv2.moments(largest)
    if M["m00"] == 0:
        return None, 0
    cx = int(M["m10"] / M["m00"])
    cy = int(M["m01"] / M["m00"])
    area_ratio = area / (FRAME_WIDTH * FRAME_HEIGHT)
    cv2.circle(frame, (cx, cy), 5, (0, 0, 255), -1)
    cv2.rectangle(frame, 
                    (FRAME_CENTER_X-5, FRAME_CENTER_Y-5), 
                    (FRAME_CENTER_X+5, FRAME_CENTER_Y+5), 
                    (255,0,0), 2)
    cv2.imshow("Camera", frame)
    return (cx, cy), area_ratio

def compute_control_pid(cx, cy, area_ratio, dt=0.1):
    # PID gains (tune as needed)
    kP_x = 0.0015
    kI_x = 0.0002
    kD_x = 0.0007

    kP_y = 0.0015
    kI_y = 0.0002
    kD_y = 0.0007

    kP_z = 0.5
    kI_z = 0.05
    kD_z = 0.2

    # Static variables for PID state
    if not hasattr(compute_control_pid, "prev"):
        compute_control_pid.prev = {"dx": 0, "dy": 0, "dz": 0}
        compute_control_pid.integral = {"dx": 0, "dy": 0, "dz": 0}

    # Errors
    dx = cx - FRAME_CENTER_X
    dy = cy - FRAME_CENTER_Y
    dz = AREA_TARGET - area_ratio

    # Integrals
    compute_control_pid.integral["dx"] += dx * dt
    compute_control_pid.integral["dy"] += dy * dt
    compute_control_pid.integral["dz"] += dz * dt

    # Derivatives
    ddx = (dx - compute_control_pid.prev["dx"]) / dt
    ddy = (dy - compute_control_pid.prev["dy"]) / dt
    ddz = (dz - compute_control_pid.prev["dz"]) / dt

    # PID outputs
    vy = kP_x * dx + kI_x * compute_control_pid.integral["dx"] + kD_x * ddx
    vz = kP_y * dy + kI_y * compute_control_pid.integral["dy"] + kD_y * ddy
    vx = kP_z * dz + kI_z * compute_control_pid.integral["dz"] + kD_z * ddz

    # Save previous errors
    compute_control_pid.prev["dx"] = dx
    compute_control_pid.prev["dy"] = dy
    compute_control_pid.prev["dz"] = dz

    # Limit speeds to MAX_SPEED
    vx = max(min(vx, MAX_SPEED), -MAX_SPEED)
    vy = max(min(vy, MAX_SPEED), -MAX_SPEED)
    vz = max(min(vz, MAX_SPEED), -MAX_SPEED)

    # print(f"vx: {vx:.2f}, vy: {vy:.2f}, vz: {vz:.2f}")
    print(f"vx: {vx:.2f}, vy: {vy:.2f}")

    # return vx, vy, vz
    return vx, vy

def search_for_object(last_obj_center = None, yaw_rate=15, timeout=20):
    """
    Rotates the drone in place (yaw) until the object is detected or timeout is reached.
    On first run, searches clockwise. If last_obj_center is provided, uses its position
    to decide the next search orientation (left or right).
    last_obj_center: (cx, cy) or None
    yaw_rate: degrees per second to rotate (positive = clockwise)
    timeout: maximum time to search in seconds
    Returns True if object found, False otherwise.
    """

    start_time = time.time()
    found = False

    # Decide search direction: +yaw_rate (clockwise) or -yaw_rate (counterclockwise)
    # If last_obj_center is None, search clockwise
    # If last_obj_center[0] < FRAME_CENTER_X, search left (counterclockwise)
    # If last_obj_center[0] > FRAME_CENTER_X, search right (clockwise)
    if last_obj_center is None:
        search_yaw_rate = abs(yaw_rate)
    else:
        cx, _ = last_obj_center
        if cx < FRAME_CENTER_X:
            search_yaw_rate = -abs(yaw_rate)  # Search left
        else:
            search_yaw_rate = abs(yaw_rate)  # Search right

    while time.time() - start_time < timeout:
        ret, frame = cap.read()
        if not ret:
            continue
        obj_center, _ = get_object_info(frame)
        if obj_center:
            found = True
            print("Object found during search.")
            break
        # Rotate in yaw (positive = clockwise, negative = counterclockwise)
        print("Searching object...")
        drone.set_yaw_simple(drone.update_current_yaw() + search_yaw_rate * 0.5, False)
        time.sleep(0.1)
    return found

