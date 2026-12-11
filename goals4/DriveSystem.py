import time


class DriveSystem:
    """
    Robot-level movement class.

    Combines a left and right Motor object into the 11 required
    maneuvers: STRAIGHT, plus VEER / STEER / TURN / HOOK / SPIN, each
    performed left and right (1 + 5 + 5 = 11).

    Two ways to use a behavior:
      - straight(), veerLeft(), turnRight(), ... : BLOCK for `duration`
        seconds (default 4s, per the lab spec). Used by
        main_basic_movement.py to test/calibrate each maneuver in
        isolation.
      - applyBehavior(name): sets the motor levels immediately and
        returns right away (no blocking). Used by
        main_line_follower.py, which needs to re-read the sensors and
        re-decide every loop iteration instead of committing to a
        multi-second move.

    The power levels below are PLACEHOLDERS. Calibrate your robot with
    main_basic_movement.py and a meter stick (per Section 2.2 of the
    manual), then update the numbers in `self.behaviors`.
    """

    DEFAULT_DURATION = 4.0  # seconds, per lab spec (Section 2.2)

    def __init__(self, leftMotor, rightMotor):
        self.left = leftMotor
        self.right = rightMotor

        # behavior name -> (leftLevel, rightLevel), each -100..100
        # positive = forward, negative = backward, magnitude = speed
        self.behaviors = {
            "STRAIGHT":    (70,   85),
            "VEER_LEFT":   (58,   85),
            "VEER_RIGHT":  (85,   58),
            "STEER_LEFT":  (27,   85),
            "STEER_RIGHT": (85,   27),
            "TURN_LEFT":   (-49,  85),
            "TURN_RIGHT":  (85,  -49),
            "HOOK_LEFT":   (0,    85),
            "HOOK_RIGHT":  (85,    0),
            "SPIN_LEFT":   (-85,  85),
            "SPIN_RIGHT":  (85,  -85),
        }

    def applyBehavior(self, name):
        """Immediately sets motor levels for `name`. Does not block."""
        l, r = self.behaviors[name]
        self.left.setLevel(l)
        self.right.setLevel(r)

    def _runFor(self, name, duration):
        """
        Runs behavior `name` for `duration` seconds.

        Uses an elapsed-time poll (time.time()) rather than a single
        blocking time.sleep(), per the manual's request to move away
        from sleep-based timing -- this loop is the natural place to
        later add a bail-out condition (e.g. a bump sensor) without
        restructuring the timing logic.
        """
        self.applyBehavior(name)

        startTime = time.time()
        while (time.time() - startTime) < duration:
            pass  # could poll additional sensors/interrupts here later

        self.stop()

    def stop(self):
        """Stops both motors immediately."""
        self.left.stop()
        self.right.stop()

    # --- Straight ---
    def straight(self, duration=DEFAULT_DURATION):
        self._runFor("STRAIGHT", duration)

    # --- Left turns ---
    def veerLeft(self, duration=DEFAULT_DURATION):
        self._runFor("VEER_LEFT", duration)

    def steerLeft(self, duration=DEFAULT_DURATION):
        self._runFor("STEER_LEFT", duration)

    def turnLeft(self, duration=DEFAULT_DURATION):
        self._runFor("TURN_LEFT", duration)

    def hookLeft(self, duration=DEFAULT_DURATION):
        self._runFor("HOOK_LEFT", duration)

    def spinLeft(self, duration=DEFAULT_DURATION):
        self._runFor("SPIN_LEFT", duration)

    # --- Right turns ---
    def veerRight(self, duration=DEFAULT_DURATION):
        self._runFor("VEER_RIGHT", duration)

    def steerRight(self, duration=DEFAULT_DURATION):
        self._runFor("STEER_RIGHT", duration)

    def turnRight(self, duration=DEFAULT_DURATION):
        self._runFor("TURN_RIGHT", duration)

    def hookRight(self, duration=DEFAULT_DURATION):
        self._runFor("HOOK_RIGHT", duration)

    def spinRight(self, duration=DEFAULT_DURATION):
        self._runFor("SPIN_RIGHT", duration)



