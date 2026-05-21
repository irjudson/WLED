import serial, sys
port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB1"
s = serial.Serial(port, 115200, timeout=2)
s.write(b"hello")
data = s.read(10)
if data == b"hello":
    print("LOOPBACK OK - adapter works")
else:
    print(f"LOOPBACK FAIL - got: {repr(data)}")
