"""Watch the ESP32 sensor_check output and print only changes.

    python tools/serial_watch.py COM5 60      (port, seconds)
"""
import sys
import time

import serial

port = sys.argv[1] if len(sys.argv) > 1 else "COM5"
secs = float(sys.argv[2]) if len(sys.argv) > 2 else 60
s = serial.Serial(port, 115200, timeout=0.2)
t0, buf, last = time.time(), "", {}
print(f"watching {port} for {secs:.0f} s", flush=True)
while time.time() - t0 < secs:
    buf += s.read(4096).decode(errors="replace")
    *lines, buf = buf.split("\n")
    for line in lines:
        line = line.strip()
        key = line[:5]
        if key in ("FC-51", "MPU  ", "BME  ", "I2C d", "BME28", "BMP28", "MPU60", "BARO ") and last.get(key) != line[:40]:
            last[key] = line[:40]
            print(f"{time.time() - t0:5.1f} s  {line}", flush=True)
s.close()
print("done", flush=True)
