"""
main_IR_testing.py

Diagnostic/calibration tool for the IR line sensors. Select one sensor
(left/center/right) and it continuously prints:

    raw   : the sensor's immediate reading (0 or 1)
    level : the filtered value from the Goals 3 level filter (0..1)
    state : the filtered on-tape (1) / off-tape (0) decision

Use it to tune each module's potentiometer (raw should flip cleanly
between floor and tape) and to see how T_DETECTOR / THRESHOLD in IR.py
behave: slide the sensor quickly over a pothole or a small patch and
check that `state` does not flicker.
"""

import time
import RPi.GPIO as GPIO
from LineSensor import LineSensor

# --- GPIO pin assignments (BCM numbering), from your wiring ---
LEFT_PIN = 22
CENTER_PIN = 27
RIGHT_PIN = 17


def main():
    GPIO.setmode(GPIO.BCM)
    sensors = LineSensor(LEFT_PIN, CENTER_PIN, RIGHT_PIN)

    sensorMap = {
        "1": ("Left", sensors.left),
        "2": ("Center", sensors.center),
        "3": ("Right", sensors.right),
    }

    print("Select a sensor to monitor:")
    for key, (name, _) in sensorMap.items():
        print(f"  {key}: {name}")
    choice = input("> ").strip()

    if choice not in sensorMap:
        print("Invalid selection, defaulting to Center.")
        choice = "2"

    name, sensor = sensorMap[choice]
    print(f"\nMonitoring {name} sensor. Press Ctrl+C to stop.\n")

    try:
        lastPrint = 0
        while True:
            sensor.update()  # one filter step per program cycle

            now = time.time()
            if now - lastPrint >= 0.2:  # print ~5x/sec without a blocking sleep
                print(f"{name}: raw={sensor.raw}  level={sensor.level:.2f}  state={sensor.state}")
                lastPrint = now

    except KeyboardInterrupt:
        pass

    finally:
        GPIO.cleanup()


if __name__ == "__main__":
    main()
