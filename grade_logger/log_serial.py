"""Save the ESP32's serial output to a CSV file.
Usage:  python log_serial.py <port> <file.csv>
  Mac:     python log_serial.py /dev/cu.usbserial-XXXX trail_run1.csv   (ls /dev/cu.* to find it)
  Windows: python log_serial.py COM5 trail_run1.csv
Close the Arduino Serial Monitor first (only one program can use the port).
Stop with Ctrl+C. Needs:  pip install pyserial
"""
import sys
import serial

port, out = sys.argv[1], sys.argv[2]
n = 0
with serial.Serial(port, 115200, timeout=1) as s, open(out, "w") as f:
    print(f"Logging {port} -> {out}. Ctrl+C to stop.")
    try:
        while True:
            line = s.readline().decode(errors="replace").strip()
            if not line:
                continue
            f.write(line + "\n")
            n += 1
            if line.startswith("#"):
                print(line)                      # status lines and MARKs
            elif n % 100 == 0:
                f.flush()
                print(f"{n} lines  last: {line}")
    except KeyboardInterrupt:
        pass
print(f"Saved {n} lines to {out}")
