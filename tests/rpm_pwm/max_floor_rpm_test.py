
import serial
import time
import statistics

PORT = "/dev/ttyACM0"
BAUD = 115200

left_samples = []
right_samples = []
steady_left = []
steady_right = []

ser = None

try:
    ser = serial.Serial(PORT, BAUD, timeout=0.15)

    # Allow the serial connection to initialize
    time.sleep(2)
    ser.reset_input_buffer()

    print("\nMAXIMUM FLOOR RPM TEST")
    print("PWM: 999")
    print("Duration: 4 seconds")
    print("----------------------------")

    input("Press ENTER to start the test...")

    ser.reset_input_buffer()
    ser.write(b"TEST_PWM\n")
    ser.flush()

    start = time.monotonic()
    test_started = False
    test_complete = False
    stm_start = None

    while time.monotonic() - start < 6.5:
        line = ser.readline().decode(
            "utf-8", errors="ignore"
        ).strip()

        if not line:
            continue

        if "PWM TEST STARTED" in line:
            test_started = True
            stm_start = time.monotonic()
            print("STM32 test started")
            continue

        if "PWM TEST COMPLETE" in line:
            test_complete = True
            print("STM32 test completed")
            break

        if not test_started:
            continue

        if line.startswith("RPM,"):
            try:
                parts = line.split(",")
                left = float(parts[1])
                right = float(parts[2])

                elapsed = time.monotonic() - stm_start

                left_samples.append(left)
                right_samples.append(right)

                # Approximate steady-state interval
                if 2.0 <= elapsed <= 3.9:
                    steady_left.append(left)
                    steady_right.append(right)

                print(
                    f"{elapsed:5.2f}s | "
                    f"L: {left:7.1f} RPM | "
                    f"R: {right:7.1f} RPM"
                )

            except (ValueError, IndexError):
                continue

finally:
    if ser is not None:
        try:
            ser.write(b"STOP\n")
            ser.flush()
        except serial.SerialException:
            pass
        ser.close()

print("\n========== RESULTS ==========")

if left_samples and right_samples and test_complete:
    print(f"Samples: {len(left_samples)}")

    print(f"\nLEFT MOTOR")
    print(f"Maximum RPM : {max(left_samples):.1f}")
    print(f"Average RPM : {statistics.mean(left_samples):.1f}")

    print(f"\nRIGHT MOTOR")
    print(f"Maximum RPM : {max(right_samples):.1f}")
    print(f"Average RPM : {statistics.mean(right_samples):.1f}")

    if steady_left and steady_right:
        print("\nSTEADY-STATE AVERAGE (approx.)")
        print(f"Left  : {statistics.mean(steady_left):.1f} RPM")
        print(f"Right : {statistics.mean(steady_right):.1f} RPM")
else:
    print("Test incomplete or RPM feedback missing.")
    print("Check STM32 messages and serial connection.")

print("=============================")
