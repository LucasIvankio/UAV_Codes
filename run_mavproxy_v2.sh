#!/bin/bash

#Install arp-scan if not already installed

# Get wlan0 IP
WLAN0_IP=$(ip -4 addr show wlan0 | grep -oP '(?<=inet\s)\d+(\.\d+){3}')
if [ -z "$WLAN0_IP" ]; then
  echo "Could not determine wlan0 IP address."
  exit 1
fi

# Get network range (assumes /24 subnet)
NETWORK=$(echo $WLAN0_IP | awk -F. '{print $1"."$2"."$3".0/24"}')

# Scan for devices on the network (requires arp-scan)
if ! command -v arp-scan -a &> /dev/null; then
  echo "arp-scan not found. Please install it: sudo apt install arp-scan"
  exit 2
fi

# Get all IPs except the Pi's own IP, pick the first one
OTHER_IP=$(sudo arp -a | grep -oP '(\d+\.\d+\.\d+\.\d+)' | grep -v "^$WLAN0_IP$" | head -n 1)

if [ -z "$OTHER_IP" ]; then
  echo "No other device found on wlan0 network."
  exit 3
fi

echo "wlan0 IP: $WLAN0_IP"
echo "Detected device IP: $OTHER_IP"

mavproxy.py --master=/dev/ttyAMA0,921600 --out=udp:$WLAN0_IP:14551 --out=udp:$OTHER_IP:14550 &

# Start GStreamer MJPEG stream to the detected device
gst-launch-1.0 -v v4l2src device=/dev/video0 ! \
  image/jpeg,width=1280,height=720,framerate=30/1 ! \
  rtpjpegpay ! udpsink host=$OTHER_IP port=5000 sync=false async=false &