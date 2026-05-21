import serial, sys, time
port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB1"
baud = int(sys.argv[2]) if len(sys.argv) > 2 else 115200
s = serial.Serial(port, baud, timeout=0.1)
print(f"Listening on {port} at {baud}... tap RESET. Ctrl+C to stop.")
while True:
    d = s.read(256)
    if d:
        try:
            sys.stdout.write(d.decode("utf-8", errors="replace"))
        except:
            print(repr(d))
    sys.stdout.flush()
