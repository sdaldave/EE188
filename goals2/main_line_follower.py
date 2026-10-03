"""
main_line_follower.py

Closed-loop line-following behavior (Sections 4 & 5) using the IR line
sensor array and the movement behaviors calibrated in
main_basic_movement.py. Starts tracking immediately on launch.

Truth-table -> action mapping:
    State 3 (0,1,0) Centered      -> STRAIGHT
    State 4 (0,1,1) Slight left   -> VEER_RIGHT   (gentle correction)
    State 2 (0,0,1) Far left      -> STEER_RIGHT  (stronger correction)
    State 7 (1,1,0) Slight right  -> VEER_LEFT    (gentle correction)
    State 5 (1,0,0) Far right     -> STEER_LEFT   (stronger correction)
    State 6/8 (both/all sensors)  -> STRAIGHT     (treated as centered)
    State 1 (0,0,0) Off-track     -> see recovery logic below

Recovery logic (Section 5) for State 1:
    A fully-zero reading can mean two different things, so we need
    "additional information" to tell them apart, as the manual hints:
      (a) The robot was just mid-correction (drifting left/right) when
          the line vanished -> it was probably bumped off to the side.
          Recovery: SPIN toward the side it was last correcting
          towards, to sweep back onto the line.
      (b) The robot had been centered/straight for a while when the
          line vanished -> it probably drove off the physical end of
          the line. Recovery: perform a 180 deg TURN (reusing the
          already-calibrated turnLeft()/turnRight() behavior) and
          resume tracking in the opposite direction.
    We tell these apart with `centeredStreak`, a count of consecutive
    loop iterations spent centered right before the line was lost.

No time.sleep() is used in the control loop -- the loop free-runs and
reacts to the sensors every iteration, which is what closed-loop
control needs.
"""

import RPi.GPIO as GPIO
from Motor import Motor
from DriveSystem import DriveSystem
from LineSensor import LineSensor

# --- GPIO pin assignments (BCM numbering), from your wiring ---
LEFT_MOTOR_FWD = 8   # PIN_MOTOR1_LEGA
LEFT_MOTOR_BWD = 7   # PIN_MOTOR1_LEGB
RIGHT_MOTOR_FWD = 6  # PIN_MOTOR2_LEGA
RIGHT_MOTOR_BWD = 5  # PIN_MOTOR2_LEGB

LEFT_IR_PIN = 22
CENTER_IR_PIN = 27
RIGHT_IR_PIN = 17

# How many consecutive "centered" readings counts as "was driving
# straight for a while" -- tune this experimentally on your robot.
CENTERED_STREAK_THRESHOLD = 10


def main():
    GPIO.setmode(GPIO.BCM)

    leftMotor = Motor(LEFT_MOTOR_FWD, LEFT_MOTOR_BWD)
    rightMotor = Motor(RIGHT_MOTOR_FWD, RIGHT_MOTOR_BWD)
    drive = DriveSystem(leftMotor, rightMotor)
    sensors = LineSensor(LEFT_IR_PIN, CENTER_IR_PIN, RIGHT_IR_PIN)

    lastDirection = "RIGHT"  # default search direction before any correction happens
    centeredStreak = 0

    try:
        while True:
            state, (l, c, r) = sensors.getState()

            if state == 3:  # Centered
                drive.applyBehavior("STRAIGHT")
                centeredStreak += 1

            elif state == 4:  # Slight left -> gentle right correction
                drive.applyBehavior("VEER_RIGHT")
                lastDirection = "RIGHT"
                centeredStreak = 0

            elif state == 2:  # Far left -> stronger right correction
                drive.applyBehavior("STEER_RIGHT")
                lastDirection = "RIGHT"
                centeredStreak = 0

            elif state == 7:  # Slight right -> gentle left correction
                drive.applyBehavior("VEER_LEFT")
                lastDirection = "LEFT"
                centeredStreak = 0

            elif state == 5:  # Far right -> stronger left correction
                drive.applyBehavior("STEER_LEFT")
                lastDirection = "LEFT"
                centeredStreak = 0

            elif state in (6, 8):  # Wide/crossing line -> treat as centered
                drive.applyBehavior("STRAIGHT")
                centeredStreak += 1

            elif state == 1:  # Line lost entirely
                if centeredStreak >= CENTERED_STREAK_THRESHOLD:
                    # Was going straight for a while -> likely the end of the line.
                    drive.stop()
                    if lastDirection == "RIGHT":
                        drive.turnRight()
                    else:
                        drive.turnLeft()
                    # Flip so the next search (if needed) sweeps the other way.
                    lastDirection = "LEFT" if lastDirection == "RIGHT" else "RIGHT"
                else:
                    # Was mid-correction -> likely bumped off to one side.
                    if lastDirection == "RIGHT":
                        drive.applyBehavior("SPIN_RIGHT")
                    else:
                        drive.applyBehavior("SPIN_LEFT")
                centeredStreak = 0

    except KeyboardInterrupt:
        pass

    finally:
        drive.stop()
        leftMotor.cleanup()
        rightMotor.cleanup()
        GPIO.cleanup()


if __name__ == "__main__":
    main()
