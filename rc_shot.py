#!/usr/bin/env python3
import os
import time
import argparse
from utils import drone
from datetime import datetime

# MAVLink
from pymavlink import mavutil

# Optional OpenCV fallback for capture
try:
    import cv2
    HAVE_CV2 = True
except Exception:
    HAVE_CV2 = False


def connect_mavlink(conn_str: str, baud: int):
    global master
    master = None
    master = drone.connect2drone()
    # Ask for RC updates ~10 Hz (older MAVLink way)
    try:
        master.mav.request_data_stream_send(
            master.target_system,
            master.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_RC_CHANNELS,
            10, 1
        )
    except Exception:
        pass  # Some firmwares ignore this; we'll still receive RC_CHANNELS
    # Newer method (best-effort; ignore errors if unsupported)
    try:
        master.mav.command_long_send(
            master.target_system,
            master.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
            0,
            mavutil.mavlink.MAVLINK_MSG_ID_RC_CHANNELS,
            int(1e6/10),  # 10 Hz in microseconds
            0,0,0,0,0
        )
    except Exception:
        pass
    return master


def read_channel_value(rc_msg, ch_index_1_based: int) -> int:
    """
    rc_msg is MAVLink_rc_channels_message; fields are chan1_raw..chan16_raw
    ch_index_1_based: 1..16
    Returns PWM (900..2100) or 0 if missing.
    """
    if not 1 <= ch_index_1_based <= 16:
        return 0
    return getattr(rc_msg, f'chan{ch_index_1_based}_raw', 0) or 0


def take_photo_opencv(cap, out_path: str):
    """
    Fallback using OpenCV on /dev/video* device (USB cams). Basic single-frame grab.
    """
    
    for _ in range(5):
        cap.read()
    ret, frame = cap.read()
    if not ret:
        raise RuntimeError("Failed to capture frame with OpenCV.")
    cv2.imwrite(out_path, frame)


def ensure_dir(path: str):
    os.makedirs(path, exist_ok=True)


def main():
    parser = argparse.ArgumentParser(description="Trigger a photo from RC switch via MAVLink.")
    parser.add_argument("--conn", default="udp:127.0.0.1:14550",
                        help="MAVLink connection string, e.g. 'udp:127.0.0.1:14550' or 'serial:/dev/ttyAMA0'")
    parser.add_argument("--baud", type=int, default=115200, help="Baud for serial connection (ignored for UDP)")
    parser.add_argument("--channel", type=int, default=12, help="RC channel index (1..16) mapped to your SH switch")
    parser.add_argument("--press-threshold", type=int, default=1700,
                        help="PWM threshold to consider switch 'pressed' (e.g., 1700)")
    parser.add_argument("--release-threshold", type=int, default=1300,
                        help="PWM threshold to consider 'released' (e.g., 1300)")
    parser.add_argument("--edge", choices=["rise", "fall", "both"], default="rise",
                        help="Trigger on rising, falling, or both edges")
    parser.add_argument("--save-dir", default="/home/drone01/Pictures/rc_shots", help="Local directory to save images")
    parser.add_argument("--prefix", default="shot", help="Filename prefix")
    parser.add_argument("--width", type=int, default=1920, help="Capture width (libcamera)")
    parser.add_argument("--height", type=int, default=1080, help="Capture height (libcamera)")
    parser.add_argument("--timeout-ms", type=int, default=800, help="libcamera capture timeout")
    parser.add_argument("--use-opencv", action="store_true",
                        help="Force OpenCV capture (if you don't have libcamera)")
    parser.add_argument("--opencv-device", type=int, default=0, help="OpenCV camera index")
    parser.add_argument("--cooldown-ms", type=int, default=300,
                        help="Min time between shots to avoid bounce (ms)")
    args = parser.parse_args()

    ensure_dir(args.save_dir)
    master = connect_mavlink(args.conn, args.baud)
    print("Connected. Waiting for RC switch events...")

    last_state = "unknown"
    last_shot_ms = 0

    if not HAVE_CV2:
        raise RuntimeError("OpenCV not available for fallback capture.")
    cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise RuntimeError("Could not open camera device with OpenCV.")
    # Warmup a couple frames

    def classify(pwm: int) -> str:
        if pwm >= args.press_threshold:
            return "pressed"
        if pwm <= args.release_threshold:
            return "released"
        return "mid"  # for 3-pos switch; we ignore unless edge='both' and you want mid transitions

    while True:
        msg = master.recv_match(type=["RC_CHANNELS"], blocking=True, timeout=3.0)
        if msg is None:
            continue
        pwm = read_channel_value(msg, args.channel)
        state = classify(pwm)

        # Edge detection
        triggered = False
        if last_state != "unknown":
            if args.edge in ("rise", "both") and last_state in ("released", "mid") and state == "pressed":
                triggered = True
            if args.edge in ("fall", "both") and last_state == "pressed" and state in ("released", "mid"):
                triggered = True

        if triggered:
            now_ms = int(time.time() * 1000)
            if now_ms - last_shot_ms >= args.cooldown_ms:
                ts = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
                filename = f"{args.prefix}_{ts}.jpg"
                local_path = os.path.join(args.save_dir, filename)
                try:
                    take_photo_opencv(cap, local_path)
                    print(f"[OK] Saved photo: {local_path}")

                except Exception as e:
                    print(f"[ERR] Capture error: {e}")
                last_shot_ms = now_ms

        last_state = state
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    cap.release()


if __name__ == "__main__":
    main()
