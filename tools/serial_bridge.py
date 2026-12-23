import os, sys, threading, serial
port, fifo, log = sys.argv[1], sys.argv[2], sys.argv[3]
if not os.path.exists(fifo):
    os.mkfifo(fifo)
s = serial.Serial()
s.port = port; s.baudrate = 115200; s.timeout = 0.1; s.dtr = False; s.rts = False
s.open()
f = open(log, 'ab', buffering=0)
def reader():
    while True:
        d = s.read(4096)
        if d:
            f.write(d)
threading.Thread(target=reader, daemon=True).start()
while True:
    with open(fifo, 'rb') as p:
        for line in p:
            s.write(line)
