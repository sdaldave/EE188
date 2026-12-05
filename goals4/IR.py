"""
IR.py

Low-level IR class for one IR sensor module.

Goals 3, Section 5 (Detectors, Estimators, and Filters): besides the
plain read(), each sensor now keeps a FILTERED estimate of whether it
is on the tape, using the manual's "level" accumulator. update() is
called ONCE per program cycle and does one small step of the filter,
so no time is ever spent collecting and averaging a batch of readings:

    level = level + dt / T_DETECTOR * (raw - level)   # running average
    state = 1 if level > THRESHOLD else 0

  raw    : what the sensor says right now (0 or 1)
  level  : smoothed value between 0 and 1
  state  : the filtered on-tape (1) / off-tape (0) decision

Tuning (the two numbers below):
  T_DETECTOR : the filter's memory in seconds. Bigger = smoother, but
               slower to notice a real edge (a real edge is noticed
               after about 0.7 * T_DETECTOR). A <1 cm pothole, patch or
               false branch is ignored when T_DETECTOR is more than
               about 1.5 * (1 cm / robot speed), e.g.
                   30 cm/s -> 0.05 s or more
                   20 cm/s -> 0.075 s or more
                   15 cm/s -> 0.10 s or more
               The default 0.06 s is fine from about 30 cm/s up. If
               your robot is slower, features last longer on the
               sensor, so raise T_DETECTOR. Also re-check it whenever
               you change the PWM / speed.
  THRESHOLD  : level above which the state turns on. 0.5 treats short
               bright and short dark blips the same way.
"""

import time
import RPi.GPIO as GPIO

INVERT = False      # True if the sensor reads 1 on the white floor and 0 on the black tape

T_DETECTOR = 0.06   # seconds -- effective memory of the filter
THRESHOLD = 0.5     # level above which the filtered state is "on tape"


class IR:
    """
    Wraps a single IR sensor module's digital output pin. The MH-8
    style module has an onboard comparator (the blue potentiometer)
    that already converts the reflectance into one HIGH/LOW signal --
    1 means "on the dark line" after calibration.
    """

    def __init__(self, pin, tDetector=T_DETECTOR, threshold=THRESHOLD):
        self.pin = pin
        self.tDetector = tDetector
        self.threshold = threshold

        GPIO.setup(self.pin, GPIO.IN)

        self.raw = 0          # latest raw reading
        self.level = 0.0      # filtered level, 0..1
        self.state = 0        # filtered on/off decision
        self._tLast = time.time()
        self._primed = False  # first update() just copies the raw value

    def read(self):
        """Returns the raw digital reading (0 or 1). No filtering."""
        value = GPIO.input(self.pin)
        return (1 - value) if INVERT else value

    def update(self, now=None):
        """
        One step of the level filter. Call once per program cycle.
        Returns the filtered state (0 or 1).
        """
        if now is None:
            now = time.time()
        dt = now - self._tLast
        self._tLast = now

        self.raw = self.read()

        if not self._primed:
            self.level = float(self.raw)
            self._primed = True
        else:
            # Cap the step at 1: after a long pause (e.g. waiting for a
            # typed command) the level simply snaps to the raw reading.
            alpha = min(dt / self.tDetector, 1.0)
            self.level = self.level + alpha * (self.raw - self.level)

        self.state = 1 if self.level > self.threshold else 0
        return self.state
