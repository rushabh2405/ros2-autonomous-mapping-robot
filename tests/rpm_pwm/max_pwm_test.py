import serial
import time


SERIAL_PORT = '/dev/ttyACM0'
BAUD_RATE = 115200

TEST_RPM = 200.0
TEST_TIME = 4.0


ser = serial.Serial(
    SERIAL_PORT,
    BAUD_RATE,
    timeout=0.1
)

time.sleep(1.0)
ser.reset_input_buffer()

print('FLOOR MAX RPM TEST')
print('Commanding 200 RPM for 4 seconds')
print()

max_left = 0.0
max_right = 0.0

start_time = time.monotonic()

try:
    while time.monotonic() - start_time < TEST_TIME:

        command = f'{TEST_RPM:.1f},{TEST_RPM:.1f}\r\n'
        ser.write(command.encode())

        read_until = time.monotonic() + 0.1

        while time.monotonic() < read_until:

            if ser.in_waiting > 0:

                line = ser.readline().decode(
                    errors='ignore'
                ).strip()

                if line.startswith('RPM,'):

                    try:
                        parts = line.split(',')

                        left_rpm = abs(float(parts[1]))
                        right_rpm = abs(float(parts[2]))

                        print(
                            f'L: {left_rpm:6.1f} RPM | '
                            f'R: {right_rpm:6.1f} RPM'
                        )

                        max_left = max(max_left, left_rpm)
                        max_right = max(max_right, right_rpm)

                    except:
                        pass

finally:

    for _ in range(5):
        ser.write(b'0.0,0.0\r\n')
        time.sleep(0.05)

    ser.close()

print()
print(f'Max Left RPM : {max_left:.1f}')
print(f'Max Right RPM: {max_right:.1f}')
print('Robot stopped')
