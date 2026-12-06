# Dev helper (CircuitPython version): restart code.py on the Pico and print its output until END/error or timeout.
import serial, sys, time
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 30
s = serial.Serial('/dev/ttyACM0', 115200, timeout=0.5)
s.write(b'\x03'); time.sleep(1.2); s.read(65536); s.write(b'\x04')
end = time.time() + secs; out = b''
while time.time() < end:
    out += s.read(8192)
    if b'END' in out or b'Error' in out or b'Traceback' in out and b'Done' in out: break
t = out.decode(errors='replace'); i = t.find('code.py output')
print(t[i:] if i >= 0 else t[-3000:])
