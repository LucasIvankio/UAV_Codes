# drone module
# 
# USAGE INSTRUCTIONS:
# 1. Import this module in your script: from utils.drone import *
# 2. Connect to your drone using connect2drone(ip_address)
# 3. Set the desired flight mode using set_mode(mode)
# 4. Arm the drone using arm()
# 5. Take off to a specified altitude using takeoff(altitude)
# 6. Control movement with send_ned_velocity(vx, vy, vz, duration)
# 7. Hover at the current position using hover_at_position(duration)
# 8. Land the drone using land()
#
# Example:
# connect2drone('127.0.0.1')
# set_mode('GUIDED')
# arm()
# takeoff(10)
# send_ned_velocity(1, 0, 0, 5)
# hover_at_position(5)
# land()

from pymavlink import mavutil
import time
import math
import threading

def init_drone(ip_address=None):
    """
    Initialize the drone connection and set up necessary parameters.
    This function should be called before any other drone functions.
    Returns the current yaw of the drone.
    If ip_address is provided, connects to that address.
    If no IP address is provided, automatically tries to connect to 10.0.x.2 (x=1..5).
    Raises RuntimeError if connection fails.
    """
    global master
    master = None
    connect2drone(ip_address)
    start_listener()
    set_mode("GUIDED")

def connect2drone(ip_address=None):
    """
    Connect to the drone using the given IP address.
    If no IP address is provided, automatically try 10.0.x.2 (x=1..5).
    Must be called before any other function.
    """
    global master
    if ip_address:
        try:
            master = mavutil.mavlink_connection(f'udpin:{ip_address}:14551')
            master.wait_heartbeat(timeout=10)
            print("Heartbeat from system (system %u component %u)" % (master.target_system, master.target_component))
            return master
        except Exception as e:
            print(f"Failed to connect to {ip_address}: {e}")
            raise
    else:
        for x in range(1, 6):
            try:
                ip = f'10.0.{x}.2'
                print(f"Trying to connect to {ip}...")
                master = mavutil.mavlink_connection(f'udpin:{ip}:14551')
                master.wait_heartbeat(timeout=10)
                print("Heartbeat from system (system %u component %u)" % (master.target_system, master.target_component))

                return master
            except Exception as e:
                print(f"Failed to connect to {ip}: {e}")
        raise RuntimeError("Could not connect to any drone at 10.0.x.2 (x=1..5)")

def arm():
    """
    Arm the drone motors. Call after connecting and setting mode.
    """
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0, 1, 0, 0, 0, 0, 0, 0)
    master.motors_armed_wait()
    print("Armed!")

def disarm():
    """
    Disarm the drone motors. Call after connecting and setting mode.
    """
    print("Disarmed!")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0, 0, 0, 0, 0, 0, 0, 0)
    master.motors_armed_wait()
    print("Disarmed!")

def set_mode(mode, tgt_sys_id: int = 1, tgt_comp_id=1):
    """
    Set the drone's flight mode.
    Example modes: 'GUIDED', 'TAKEOFF', etc.
    """
    mode_id = master.mode_mapping()[mode]
    master.mav.command_long_send(tgt_sys_id, tgt_comp_id, mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                                0, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_id, 0, 0, 0, 0, 0)
    ack_msg = master.recv_match(type='COMMAND_ACK', blocking=True, timeout=3)
    print(f"Change Mode ACK:  {ack_msg}")

def takeoff(altitude):
    """
    Command the drone to take off to the specified altitude (meters).
    """
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0, 0, 0, 0, 0, 0, 0, altitude)
    print(f"Takeoff to {altitude}m")
    time.sleep(8)  # Wait for takeoff

def set_yaw(yaw_deg, relative=False, tolerance=2.0, timeout=10):
    """
    Set the drone's yaw to a specific heading (degrees).
    If relative=True, yaw is relative to current heading.
    Function returns only when the yaw cannot be set, or when the drone reaches the goal (within tolerance).
    """
    is_relative = 1 if relative else 0
    current_yaw = update_current_yaw()
    if current_yaw is None:
        print("Cannot set yaw: current yaw unknown.")
        return False

    if relative:
        target_yaw = (current_yaw + yaw_deg) % 360
        target_angle = yaw_deg
    else:
        target_yaw = yaw_deg % 360
        target_angle = yaw_deg

    # Set direction to 0 for autopilot to choose shortest path
    direction = 0

    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_CONDITION_YAW,
        0,
        target_angle,    # target angle, in degrees
        0,               # speed deg/s (0 = default)
        direction,       # direction: 0 = shortest
        is_relative,
        0, 0, 0)
    print(f"Set yaw to {yaw_deg:.2f} degrees (relative={relative}, direction=shortest)")

    # Wait until the drone reaches the target yaw or timeout
    start_time = time.time()
    while time.time() - start_time < timeout:
        current_yaw = update_current_yaw()
        if current_yaw is None:
            print("Failed to read yaw during yaw set.")
            return False
        error = abs((current_yaw - target_yaw + 180) % 360 - 180)
        print(f"Yaw error: {error:.2f}°")
        if error <= tolerance:
            print(f"Reached target yaw: {current_yaw:.2f}° (target: {target_yaw:.2f}°)")
            return True
        time.sleep(0.2)
    print("Timeout: Did not reach target yaw.")
    return False

def set_yaw_simple(yaw_deg, relative=False):
    """
    Set the drone's yaw to a specific heading (degrees).
    If relative=True, yaw is relative to current heading.
    Function returns only when the yaw cannot be set, or when the drone reaches the goal (within tolerance).
    """
    is_relative = 1 if relative else 0
    current_yaw = update_current_yaw()
    if current_yaw is None:
        print("Cannot set yaw: current yaw unknown.")
        return False

    if relative:
        target_yaw = (current_yaw + yaw_deg) % 360
        target_angle = yaw_deg
    else:
        target_yaw = yaw_deg % 360
        target_angle = yaw_deg

    # Set direction to 0 for autopilot to choose shortest path
    direction = 0

    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_CONDITION_YAW,
        0,
        target_angle,    # target angle, in degrees
        0,               # speed deg/s (0 = default)
        direction,       # direction: 0 = shortest
        is_relative,
        0, 0, 0)
    print(f"Set yaw to {yaw_deg:.2f} degrees (relative={relative}, direction=shortest)")
    return False

def send_ned_velocity(vx, vy, vz, duration):
    """
    Move the drone with specified velocities (m/s) in NED frame for 'duration' seconds.
    vx: forward/backward, vy: left/right, vz: up/down
    """
    print(f"Sending NED velocity: vx={vx} m/s, vy={vy} m/s, vz={vz} m/s for {duration} seconds")
    msg = master.mav.set_position_target_local_ned_encode(
        0,  # time_boot_ms (not used)
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_FRAME_BODY_FRD,
        0b0000111111000111,  # Only velocity enabled
        0, 0, 0,             # x, y, z positions (not used)
        vx, vy, vz,          # x, y, z velocity in m/s
        0, 0, 0,             # acceleration (not used)
        0, 0)
    end = time.time() + duration
    while time.time() < end:
        master.mav.send(msg)
        time.sleep(0.1)

def send_ned_velocity(vx, vy, vz, yaw_deg=None):
    """
    Move the drone with specified velocities (m/s) in NED frame.
    vx: forward/backward, vy: left/right, vz: up/down
    """
    print(f"Sending NED velocity: vx={vx} m/s, vy={vy} m/s, vz={vz} m/s")
    msg = master.mav.set_position_target_local_ned_encode(
        0,  # time_boot_ms (not used)
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_FRAME_BODY_FRD,
        0b0000111111000111,  # Only velocity enabled
        0, 0, 0,             # x, y, z positions (not used)
        vx, vy, vz,          # x, y, z velocity in m/s
        0, 0, 0,             # acceleration (not used)
        math.radians(yaw_deg) if yaw_deg is not None else 0, 0)
    master.mav.send(msg)

def send_ned_velocity_with_yaw(vx, vy, vz, duration):
    """
    Move the drone with specified velocities (m/s) in NED frame for 'duration' seconds,
    using the current yaw heading.
    vx: forward/backward, vy: left/right, vz: up/down
    """
    yaw_deg = update_current_yaw()
    print(f"Sending NED velocity: vx={vx} m/s, vy={vy} m/s, vz={vz} m/s for {duration} seconds with yaw {yaw_deg:.2f}°")
    msg = master.mav.set_position_target_local_ned_encode(
        0,  # time_boot_ms (not used)
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_FRAME_BODY_FRD,
        0b0000111111000111,  # Only velocity enabled
        0, 0, 0,             # x, y, z positions (not used)
        vx, vy, vz,          # x, y, z velocity in m/s
        0, 0, 0,             # acceleration (not used)
        math.radians(yaw_deg) if yaw_deg is not None else 0, 0)  # yaw, yaw_rate
    end = time.time() + duration
    while time.time() < end:
        master.mav.send(msg)
        time.sleep(0.1)

def hover_at_position(duration):
    """
    Hover at the current position for the specified duration (seconds).
    """
    print("Hovering for", duration,"seconds")
    send_ned_velocity(0, 0, 0, duration)

def land():
    """
    Land the drone safely.
    """
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_LAND,
        0, 0, 0, 0, 0, 0, 0, 0)
    print("Landing...")
    time.sleep(5)


def update_current_yaw():
    """
    Reads the current yaw (heading) from the drone and returns it (in degrees).
    Returns None if unable to read.
    """
    yaw_deg = get_latest_yaw()
    print(f"Current yaw: {yaw_deg:.2f} degrees")
    return yaw_deg


latest_attitude = None

def mavlink_listener():
    global latest_attitude, latest_rangefinder
    while True:
        msg = master.recv_match(type=['ATTITUDE', 'RANGEFINDER'], blocking=True, timeout=1)
        if msg:
            if msg.get_type() == 'ATTITUDE':
                latest_attitude = msg
            elif msg.get_type() == 'RANGEFINDER':
                latest_rangefinder = msg

def start_listener():
    t = threading.Thread(target=mavlink_listener, daemon=True)
    t.start()

def get_latest_yaw():
    if latest_attitude:
        return math.degrees(latest_attitude.yaw) % 360
    else:
        return None
    
def enable_rangefinder_stream(rate_hz=10):
    """
    Enable RANGEFINDER message stream at the specified rate (Hz).
    """
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
        0,
        mavutil.mavlink.MAVLINK_MSG_ID_RANGEFINDER,
        int(1e6 // rate_hz),  # interval in microseconds
        0, 0, 0, 0, 0)
    print(f"Enabled RANGEFINDER stream at {rate_hz} Hz.")

def get_current_altitude():
    """
    Returns the current altitude of the drone using the latest range finder sensor data.
    Returns None if data is unavailable.
    """
    global latest_rangefinder
    if latest_rangefinder and hasattr(latest_rangefinder, 'distance'):
        print(f"Current altitude (rangefinder): {latest_rangefinder.distance} meters")
        return latest_rangefinder.distance
    else:
        print("Rangefinder data unavailable.")
        return None
    
def print_all_mavlink_message_names(duration=5):
    """
    Prints the 'name' of all MAVLink messages received for the specified duration (seconds).
    """
    print(f"Listening for MAVLink message names for {duration} seconds...")
    end_time = time.time() + duration
    seen = set()
    while time.time() < end_time:
        msg = master.recv_match(blocking=False, timeout=0.5)
        if msg:
            name = msg.get_type()
            if name not in seen:
                print(name)
                seen.add(name)
