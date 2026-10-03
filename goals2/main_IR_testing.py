"""
main_IR_testing.py

Diagnostic/calibration tool for the IR line sensors (Section 3.3).
Select one sensor (left/center/right) and continuously print its
reading so you can tune that module's onboard potentiometer.

NOTE: this MH-8 style sensor only exposes an already-thresholded
digital output pin -- there is no separate analog value available on
the Pi's GPIO (see IR.py), so only the digital reading is shown here.
If your sensor differs and truly exposes an analog voltage read
through an ADC (e.g. an MCP3008), add a readAnalog() method to IR.py
and print it alongside the digital value below.
"""

import time
import RPi.GPIO as GPIO
from LineSensor import LineSensor

# --- GPIO pin assignments (BCM numbering) -- EDIT to match your wiring ---
LEFT_PIN = 17
CENTER_PIN = 27
RIGHT_PIN = 22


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
            now = time.time()
            # Print ~5x/sec using an elapsed-time check instead of a
            # blocking time.sleep(), so the loop stays responsive.
            if now - lastPrint >= 0.2:
                value = sensor.read()
                print(f"{name} sensor -> digital: {value}")
                lastPrint = now

    except KeyboardInterrupt:
        pass

    finally:
        GPIO.cleanup()


if __name__ == "__main__":
    main()
