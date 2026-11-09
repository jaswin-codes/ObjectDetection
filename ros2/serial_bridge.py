"""Runs on Windows, started by serial_node.py: copies "pan,tilt" lines from stdin to the Arduino.

WSL can't open COM ports without usbipd and admin rights; a pipe to this script needs neither.
"""
import sys
import time

import serial

try:
    arduino = serial.serial_for_url(sys.argv[1], 115200, timeout=1)
except serial.SerialException as e:
    raise SystemExit(f"Could not open {sys.argv[1]}: {e}")
time.sleep(2)  # opening the port resets the Arduino
for line in sys.stdin:
    arduino.write(line.encode())
    arduino.flush()
