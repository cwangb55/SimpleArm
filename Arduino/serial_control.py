import io
import serial
import time

def readsio_all(sio):
    while True:
        line = sio.readline()
        if not line:
            break 
        print(line, end='')

def readsio_last(sio):
    last = None
    while True:
        line = sio.readline()
        if not line:
            return last
        print(line, end='')
        last = line

# USB0: 7gp car control, USB1: CNC shield (Grbl)
ser0 = serial.Serial('/dev/ttyUSB1', 9600, timeout=1)  # open serial port
# ser1 = serial.Serial('/dev/ttyUSB1', 9600, timeout=1)  # open serial port
# print('7QP Car Control Module: %s; CNC Shield (Grbl): %s' % (ser0.name, ser1.name))         # check which port was really used
sio0 = io.TextIOWrapper(io.BufferedRWPair(ser0, ser0))
# sio1 = io.TextIOWrapper(io.BufferedRWPair(ser1, ser1))
# readsio_all(sio1)
time.sleep(3)
ser0.reset_output_buffer()
ser0.reset_input_buffer()
#sio0.write('$GUM') # This does not work
ser0.write(b'$U') # turn off gripper, ultrasonic and motor status report
command = sio0.readline()
print(command)
try:
    while True:
        command = sio0.readline()
        command = command[4:-1]
        print(command)
        if command == 'L':
            ser0.write(b'G60')
        elif command == 'R':
            ser0.write(b'G100')
        # elif command == 'L1':
        #     sio1.write('G1 X')
        # elif command == 'R1':
        #     sio1.write('G1 X')
        # elif command == 'L2':
        #     sio1.write('G1 Y')
        # elif command == 'R2':
        #     sio1.write('G1 Y')
        # elif command == 'U':
        #     sio1.write('G1 Z')
        # elif command == 'D':
        #     sio1.write('G1 Z')
        elif command == 'X':
            break
        time.sleep(0.1) 
    ser0.close()         
    # ser1.close()         
except Exception as e:
    ser0.close()         
    # ser1.close()
