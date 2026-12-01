
import serial
import time
import math

PORT = "/dev/ttyACM0"
BAUD = 115200

TARGET_RPM = 200.0
RUN_TIME = 4.0
WHEEL_RADIUS = 0.0325

COMMAND_INTERVAL = 0.1
POST_STOP_TIME = 1.5
FEEDBACK_TIMEOUT = 0.6

# Approximate STM32 RPM reporting interval
RPM_SAMPLE_DT = 0.1

left_distance = 0.0
right_distance = 0.0

left_running = 0.0
right_running = 0.0

samples = 0


def send(ser, left, right):
    ser.write(f"{left:.1f},{right:.1f}\n".encode())
    ser.flush()


with serial.Serial(PORT, BAUD, timeout=0.02) as ser:
    time.sleep(1)

    send(ser, 0, 0)
    time.sleep(0.3)
    ser.reset_input_buffer()

    print("\nTIME-BASED DISTANCE TEST")
    print("Target RPM: 200")
    print("Running time: 4 seconds")
    print("Starting in 3 seconds...")
    time.sleep(3)

    start = time.monotonic()
    last_command = start
    last_feedback = start
    stop_sent = False
    stop_time = None

    try:
        send(ser, TARGET_RPM, TARGET_RPM)

        while True:
            now = time.monotonic()
            elapsed = now - start

            if not stop_sent and elapsed >= RUN_TIME:
                send(ser, 0, 0)
                stop_sent = True
                stop_time = time.monotonic()
                print("\nSTOP COMMAND SENT")

            if not stop_sent and now - last_command >= COMMAND_INTERVAL:
                send(ser, TARGET_RPM, TARGET_RPM)
                last_command = now

            if stop_sent and now - stop_time >= POST_STOP_TIME:
                break

            line = ser.readline().decode(
                errors="ignore"
            ).strip()

            if not line.startswith("RPM,"):
                if time.monotonic() - last_feedback > FEEDBACK_TIMEOUT:
                    print("RPM feedback lost. Stopping.")
                    break
                continue

            try:
                _, l, r = line.split(",")
                l = float(l)
                r = float(r)
            except ValueError:
                continue

            last_feedback = time.monotonic()

            # Convert wheel RPM into distance per sample
            dl = (l / 60.0) * 2 * math.pi * WHEEL_RADIUS * RPM_SAMPLE_DT
            dr = (r / 60.0) * 2 * math.pi * WHEEL_RADIUS * RPM_SAMPLE_DT

            left_distance += dl
            right_distance += dr

            if not stop_sent:
                left_running += dl
                right_running += dr

            samples += 1

            avg = (left_distance + right_distance) / 2

            print(
                f"L: {l:6.1f} RPM | "
                f"R: {r:6.1f} RPM | "
                f"Distance: {avg * 100:.1f} cm"
            )

    finally:
        for _ in range(5):
            try:
                send(ser, 0, 0)
                time.sleep(0.05)
            except serial.SerialException:
                break

print("\n========== RESULTS ==========")
print(f"Samples received: {samples}")
print(
    f"Distance during commanded run: "
    f"{(left_running + right_running) * 50:.2f} cm"
)
print(
    f"Total estimated distance including stopping: "
    f"{(left_distance + right_distance) * 50:.2f} cm"
)
print(f"Left wheel total: {left_distance * 100:.2f} cm")
print(f"Right wheel total: {right_distance * 100:.2f} cm")
print("=============================")
print("Measure the actual physical distance.")
