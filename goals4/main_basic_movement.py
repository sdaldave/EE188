"""
main_basic_movement.py

Diagnostic/calibration harness for the 11 movement behaviors
(STRAIGHT, VEER, STEER, TURN, HOOK, SPIN x left/right).

Loop (per manual Section 2.3): select a behavior -> run it -> stop ->
repeat, until quit.
"""

import RPi.GPIO as GPIO
from Motor import Motor
from DriveSystem import DriveSystem

# --- GPIO pin assignments (BCM numbering), from your wiring ---
LEFT_MOTOR_FWD = 8   # PIN_MOTOR1_LEGA
LEFT_MOTOR_BWD = 7   # PIN_MOTOR1_LEGB
RIGHT_MOTOR_FWD = 5  # PIN_MOTOR2_LEGB (swapped: right motor was wired reversed)
RIGHT_MOTOR_BWD = 6  # PIN_MOTOR2_LEGA (swapped: right motor was wired reversed)

# Deadband: lowest duty cycle (0-100) at which each wheel starts turning.
# Measure with main_motor_test.py, then edit these two numbers.
LEFT_MIN_DUTY = 50
RIGHT_MIN_DUTY = 50

MENU = {
    "1": ("STRAIGHT", lambda d: d.straight()),
    "2": ("VEER LEFT", lambda d: d.veerLeft()),
    "3": ("VEER RIGHT", lambda d: d.veerRight()),
    "4": ("STEER LEFT", lambda d: d.steerLeft()),
    "5": ("STEER RIGHT", lambda d: d.steerRight()),
    "6": ("TURN LEFT", lambda d: d.turnLeft()),
    "7": ("TURN RIGHT", lambda d: d.turnRight()),
    "8": ("HOOK LEFT", lambda d: d.hookLeft()),
    "9": ("HOOK RIGHT", lambda d: d.hookRight()),
    "10": ("SPIN LEFT", lambda d: d.spinLeft()),
    "11": ("SPIN RIGHT", lambda d: d.spinRight()),
}


def printMenu():
    print("\n--- Basic Movement Test ---")
    for key, (name, _) in MENU.items():
        print(f"  {key}: {name}")
    print("  q: Quit")


def main():
    GPIO.setmode(GPIO.BCM)

    leftMotor = Motor(LEFT_MOTOR_FWD, LEFT_MOTOR_BWD, LEFT_MIN_DUTY)
    rightMotor = Motor(RIGHT_MOTOR_FWD, RIGHT_MOTOR_BWD, RIGHT_MIN_DUTY)
    drive = DriveSystem(leftMotor, rightMotor)

    try:
        while True:
            printMenu()
            choice = input("Select behavior: ").strip()

            if choice.lower() == "q":
                break

            if choice in MENU:
                name, action = MENU[choice]
                print(f"Running {name}...")
                action(drive)
                print("Done.")
            else:
                print("Invalid selection.")

    except KeyboardInterrupt:
        pass

    finally:
        drive.stop()
        leftMotor.cleanup()
        rightMotor.cleanup()
        GPIO.cleanup()


if __name__ == "__main__":
    main()

