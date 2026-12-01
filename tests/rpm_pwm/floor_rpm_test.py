import serial
import time


SERIAL_PORT = '/dev/ttyACM0'
BAUD_RATE = 115200

START_RPM = 60
END_RPM = 200
STEP_RPM = 10

HOLD_TIME = 4.0

# How close actual RPM must be to commanded RPM
# Example: 0.90 means actual must reach at least 90% of command
MIN_RATIO = 0.90


ser = serial.Serial(
    SERIAL_PORT,
    BAUD_RATE,
    timeout=0.1
)

time.sleep(1.0)
ser.reset_input_buffer()


def send_command(rpm):
    command = f'{rpm:.1f},{rpm:.1f}\r\n'
    ser.write(command.encode())


def stop_robot():
    for _ in range(5):
        ser.write(b'0.0,0.0\r\n')
        time.sleep(0.05)


print()
print('FLOOR RPM TEST')
print('Robot must have a long clear path.')
print()


best_rpm = 0

try:

    for command_rpm in range(
        START_RPM,
        END_RPM + 1,
        STEP_RPM
    ):

        print()
        print('-------------------------')
        print(f'Testing {command_rpm} RPM')
        print('-------------------------')

        ser.reset_input_buffer()

        left_samples = []
        right_samples = []

        start_time = time.monotonic()

        while time.monotonic() - start_time < HOLD_TIME:

            send_command(command_rpm)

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
                                f'CMD {command_rpm:3d} | '
                                f'L {left_rpm:6.1f} | '
                                f'R {right_rpm:6.1f}'
                            )

                            # Ignore first 1.5 seconds
                            # because motors are accelerating
                            if (
                                time.monotonic() - start_time
                                > 1.5
                            ):
                                left_samples.append(left_rpm)
                                right_samples.append(right_rpm)

                        except:
                            pass

        if len(left_samples) == 0:
            print('No valid RPM readings.')
            break

        avg_left = sum(left_samples) / len(left_samples)
        avg_right = sum(right_samples) / len(right_samples)

        left_ratio = avg_left / command_rpm
        right_ratio = avg_right / command_rpm

        print()
        print(f'Average left : {avg_left:.1f} RPM')
        print(f'Average right: {avg_right:.1f} RPM')

        if (
            left_ratio >= MIN_RATIO
            and
            right_ratio >= MIN_RATIO
        ):

            print('RESULT: PASS')
            best_rpm = command_rpm

        else:

            print('RESULT: FAIL')
            print('Robot can no longer maintain commanded RPM.')
            break

finally:

    stop_robot()
    ser.close()

    print()
    print('=========================')
    print(f'Highest reliable RPM: {best_rpm}')
    print('=========================')
    print('Robot stopped')
