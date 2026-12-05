"""
main_motor_test.py

Finds each motor's deadband (the lowest duty cycle at which the wheel
actually turns). Put the robot on a stand with the wheels OFF the
ground. For the chosen motor and direction, the duty cycle steps up
from 10% to 100%; note the first value where the wheel starts turning
and use it as LEFT_MIN_DUTY / RIGHT_MIN_DUTY in the main files.
"""

import time
import RPi.GPIO as GPIO
from Motor import Motor

LEFT_MOTOR_FWD = 8
LEFT_MOTOR_BWD = 7
RIGHT_MOTOR_FWD = 5
RIGHT_MOTOR_BWD = 6


def main():
    GPIO.setmode(GPIO.BCM)
    motors = {
        "l": ("Left", Motor(LEFT_MOTOR_FWD, LEFT_MOTOR_BWD)),
        "r": ("Right", Motor(RIGHT_MOTOR_FWD, RIGHT_MOTOR_BWD)),
    }

    try:
        while True:
            m = input("Motor (l/r, q to quit): ").strip().lower()
            if m == "q":
                break
            if m not in motors:
                continue
            d = input("Direction (f/b): ").strip().lower()
            sign = 1 if d == "f" else -1
            name, motor = motors[m]

            for duty in range(10, 101, 5):
                print(f"{name} {'fwd' if sign > 0 else 'bwd'} duty {duty}")
                motor.setLevel(sign * duty)  # min_duty=0 -> raw duty
                start = time.time()
                while time.time() - start < 1.5:
                    pass
            motor.stop()
    except KeyboardInterrupt:
        pass
    finally:
        for _, motor in motors.values():
            motor.stop()
            motor.cleanup()
        GPIO.cleanup()


if __name__ == "__main__":
    main()
