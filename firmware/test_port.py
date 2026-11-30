import time
import serial

ser = serial.Serial('/tmp/ttyV0', 115200, timeout=0)
rx = b''

ser.write(b'V,1.000,1.000\n')

while True:
    data = ser.read(ser.in_waiting or 1)
    rx += data
    while b'\n' in rx:
        line, rx = rx.split(b'\n', 1)
        text = line.decode('ascii', errors='ignore').strip()
        print('odebrano:', text)
    time.sleep(0.01)
