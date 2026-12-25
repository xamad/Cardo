"""Send commands to the Launcher serial console without resetting the board (DTR/RTS kept low on open).

Usage: python launcher_console.py COMx "partitions" "version"
"""
import sys
import time

import serial

s = serial.Serial()
s.port, s.baudrate, s.timeout, s.write_timeout = sys.argv[1], 115200, 0.3, 3
s.dtr = False
s.rts = False
s.open()
s.reset_input_buffer()
for cmd in sys.argv[2:]:
    s.write((cmd + "\n").encode())
    time.sleep(3)
    print(">>", cmd)
    print(s.read(4000).decode(errors="replace").strip())
s.close()
