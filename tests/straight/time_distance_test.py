
import serial
import time
import math

# -----------------------------
# Robot settings
# -----------------------------
PORT = "/dev/ttyACM0"
BAUD = 115200

TARGET_RPM = 200.0
RUN_TIME = 4.0
WHEEL_RADIUS = 0.03409

COMMAND_INTERVAL = 0.1
POST_STOP_TIME = 1.5
FEEDBACK_TIMEOUT = 0.6

# STM32 reports measured RPM approximately every 100 ms
RPM_SAMPLE_DT = 0.1

left_distance = 0.0
right_distance = 0.0

left_running = 0.0
right_running = 0.0

samples = 0
running_samples = 0
stopping_samples = 0


def send(ser, left, right):
    command = f"{left:.1f},{right:.1f}\n"
    ser.write(command.encode())
    ser.flush()


with serial.Serial(PORT, BAUD, timeout=0.02) as ser:

    time.sleep(1)

    send(ser, 0, 0)
    time.sleep(0.3)

    print("\nTIME-BASED DISTANCE TEST")
    print(f"Target RPM: {TARGET_RPM:.0f}")
    print(f"Running time: {RUN_TIME:.1f} seconds")
    print(f"Wheel radius: {WHEEL_RADIUS:.5f} m")
    print("Starting in 3 seconds...")

    time.sleep(3)

    # IMPORTANT: Clear old RPM readings after countdown
    ser.reset_input_buffer()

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

            # Stop after exactly 4 seconds of command time
            if not stop_sent and elapsed >= RUN_TIME:
                send(ser, 0, 0)
                stop_sent = True
                stop_time = time.monotonic()
                print("\nSTOP COMMAND SENT")

            # Refresh target RPM for STM32 watchdog
            if not stop_sent and now - last_command >= COMMAND_INTERVAL:
                send(ser, TARGET_RPM, TARGET_RPM)
                last_command = now

            # Continue measuring wheel motion after STOP
            if stop_sent and now - stop_time >= POST_STOP_TIME:
                break

            line = ser.readline().decode(
                errors="ignore"
            ).strip()

            if not line.startswith("RPM,"):
                if time.monotonic() - last_feedback > FEEDBACK_TIMEOUT:
                    print("\nERROR: RPM feedback lost.")
                    break
                continue

            try:
                _, l, r = line.split(",")
                l = float(l)
                r = float(r)
            except ValueError:
                continue

            last_feedback = time.monotonic()

            # Convert actual RPM to wheel distance
            dl = (
                l / 60.0
                * 2.0
                * math.pi
                * WHEEL_RADIUS
                * RPM_SAMPLE_DT
            )

            dr = (
                r / 60.0
                * 2.0
                * math.pi
                * WHEEL_RADIUS
                * RPM_SAMPLE_DT
            )

            left_distance += dl
            right_distance += dr

            samples += 1

            if not stop_sent:
                left_running += dl
                right_running += dr
                running_samples += 1
            else:
                stopping_samples += 1

            avg_distance = (
                left_distance + right_distance
            ) / 2.0

            print(
                f"{elapsed:5.2f}s | "
                f"L: {l:6.1f} RPM | "
                f"R: {r:6.1f} RPM | "
                f"Distance: {avg_distance * 100:6.1f} cm"
            )

    finally:
        # Always send stop commands
        for _ in range(5):
            try:
                send(ser, 0, 0)
                time.sleep(0.05)
            except serial.SerialException:
                break


running_distance = (
    left_running + right_running
) / 2.0

total_distance = (
    left_distance + right_distance
) / 2.0

stopping_distance = total_distance - running_distance

print("\n========== RESULTS ==========")

print(f"Running samples: {running_samples}")
print(f"Stopping samples: {stopping_samples}")
print(f"Total samples: {samples}")

print(
    f"Distance during 4-second run: "
    f"{running_distance * 100:.2f} cm"
)

print(
    f"Additional distance after STOP: "
    f"{stopping_distance * 100:.2f} cm"
)

print(
    f"Total encoder distance: "
    f"{total_distance * 100:.2f} cm"
)

print(
    f"Left wheel distance: "
    f"{left_distance * 100:.2f} cm"
)

print(
    f"Right wheel distance: "
    f"{right_distance * 100:.2f} cm"
)

print("=============================")
print("Measure actual physical distance with a ruler.")
