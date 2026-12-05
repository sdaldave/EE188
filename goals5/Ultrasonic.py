"""
Ultrasonic.py

Low-level + robot-level class for the HC-SR04 ultrasonic sensor (Goals 5).

WIRING  (physical header pin numbers; BCM/GPIO numbers in brackets)
    HC-SR04 VCC  -> pin 4   (5 V)
    HC-SR04 TRIG -> pin 16  (GPIO23)       Pi OUTPUT -> sensor input, safe as is
    HC-SR04 ECHO -> 1 kOhm -> [node] -> pin 18 (GPIO24)
                               [node] -> 2 kOhm -> GND
    HC-SR04 GND  -> pin 20  (GND)

    ECHO is a 5 V output. Pi GPIOs are 3.3 V and NOT 5 V tolerant, so ECHO
    must NEVER go straight to a GPIO: the 1k/2k divider brings it to 3.3 V.

SAFETY BUILT INTO THIS FILE
  * ECHO is only ever set up as an INPUT (with a pull-down); this file never
    drives that pin. Only TRIG is an output.
  * The constructor refuses pins that are already used by the motors, IR
    sensors or I2C (magnetometer), or that are equal to each other.
  * It refuses to start if ECHO is already HIGH while idle (wrong wiring).
  * Every wait loop has a timeout, so the program can never hang on the sensor.
  * A new measurement is never started within MIN_INTERVAL of the last one.

HOW IT IS USED
  measure() / check() : robot STOPPED. Blocking, fresh readings.
  update()            : robot MOVING. Call once per program cycle, like
                        LineSensor.update(). It only measures when 60 ms have
                        passed (~2 ms of work), and filters the result so a
                        single stray echo never counts as an obstacle.
"""

import time
import RPi.GPIO as GPIO

TRIG_PIN = 23
ECHO_PIN = 24

# GPIOs already used elsewhere on this robot: motors, IR sensors, I2C
RESERVED_PINS = {5, 6, 7, 8, 17, 22, 27, 2, 3}

SPEED_OF_SOUND = 343.0      # m/s at room temperature (about 331.3 + 0.606 * degrees C)

# Obstacle detection range. Shorter is safer (Section 4.3); tune and report it.
OBSTACLE_RANGE_CM = 20.0
MIN_INTERVAL = 0.06         # s between triggers (datasheet: >= 60 ms)
CONFIRM_COUNT = 2           # consecutive agreeing readings needed to change the filtered state

TRIG_PULSE = 0.00002        # s (the sensor needs at least 10 us)
ECHO_IDLE_TIMEOUT = 0.05    # s -- ECHO should already be LOW before a trigger
RISE_TIMEOUT = 0.005        # s -- the sensor should start its echo this soon after the trigger
FALL_MARGIN = 0.0005        # s -- extra wait after the longest echo we care about
FAULT_WARNING = 5           # consecutive faults before printing a warning


class SensorFault(Exception):
    """The sensor did not behave like an HC-SR04 (no response, or ECHO stuck HIGH)."""


class Ultrasonic:
    def __init__(self, trigPin=TRIG_PIN, echoPin=ECHO_PIN, maxCm=OBSTACLE_RANGE_CM):
        for pin in (trigPin, echoPin):
            if not isinstance(pin, int) or not 4 <= pin <= 27:
                raise ValueError(f"GPIO{pin} is not a usable BCM pin (use 4..27).")
            if pin in RESERVED_PINS:
                raise ValueError(f"GPIO{pin} is already used by a motor, IR sensor or I2C.")
        if trigPin == echoPin:
            raise ValueError("TRIG and ECHO must be different pins.")

        self.trig = trigPin
        self.echo = echoPin
        self.maxCm = maxCm

        # ECHO first, as an input only; then TRIG as an output that starts LOW.
        GPIO.setup(self.echo, GPIO.IN, pull_up_down=GPIO.PUD_DOWN)
        GPIO.setup(self.trig, GPIO.OUT, initial=GPIO.LOW)
        if GPIO.input(self.echo):
            raise RuntimeError("ECHO reads HIGH while idle: check the wiring and the 1k/2k divider.")

        self.blocked = False        # filtered decision: obstacle within maxCm
        self.distance = None        # latest reading in cm (None = nothing in range)
        self.faults = 0             # consecutive SensorFaults
        self.lastDuration = 0.0     # s the latest reading took, trigger to result
        self._streak = 0
        self._tLast = 0.0           # perf_counter time of the latest trigger

    # ------------------------------------------------------------------
    # one measurement
    # ------------------------------------------------------------------

    def _pulse(self, maxCm):
        """
        One trigger -> echo pulse width in seconds, or None if nothing came
        back within maxCm. Raises SensorFault if the sensor never answered.
        """
        clock = time.perf_counter

        t = clock()
        while GPIO.input(self.echo):                    # must be idle before we trigger
            if clock() - t > ECHO_IDLE_TIMEOUT:
                raise SensorFault("ECHO stuck HIGH")

        GPIO.output(self.trig, GPIO.HIGH)
        time.sleep(TRIG_PULSE)
        GPIO.output(self.trig, GPIO.LOW)
        self._tLast = clock()

        deadline = self._tLast + RISE_TIMEOUT           # wait for ECHO to go HIGH
        while not GPIO.input(self.echo):
            if clock() > deadline:
                raise SensorFault("no echo signal (check 5 V, TRIG and ECHO wiring)")
        rise = clock()

        limit = rise + 2 * (maxCm / 100.0) / SPEED_OF_SOUND + FALL_MARGIN
        while GPIO.input(self.echo):                    # ECHO stays HIGH for the round trip
            if clock() > limit:
                return None                             # nothing within range
        return clock() - rise

    def read_pulse(self, maxCm=None):
        """Blocking. Waits out MIN_INTERVAL if needed, then returns the echo width (s) or None."""
        maxCm = self.maxCm if maxCm is None else maxCm
        wait = self._tLast + MIN_INTERVAL - time.perf_counter()
        if wait > 0:
            time.sleep(wait)
        start = time.perf_counter()
        try:
            return self._pulse(maxCm)
        finally:
            self.lastDuration = time.perf_counter() - start

    def measure(self, maxCm=None):
        """Blocking. Distance in cm, or None if nothing is within maxCm (default: the obstacle range)."""
        maxCm = self.maxCm if maxCm is None else maxCm
        width = self.read_pulse(maxCm)
        if width is None:
            return None
        cm = width * SPEED_OF_SOUND * 100.0 / 2.0       # d = v * t / 2
        return cm if cm <= maxCm else None

    def _read_near(self):
        """One reading -> True if an obstacle is in range. A sensor fault counts as 'clear' (with a warning)."""
        try:
            self.distance = self.measure()
            self.faults = 0
            return self.distance is not None
        except SensorFault as e:
            self.distance = None
            self.faults += 1
            if self.faults == FAULT_WARNING:
                print(f"WARNING: ultrasonic sensor not working ({e}) -- obstacles will NOT be seen!")
            return False

    # ------------------------------------------------------------------
    # robot stopped
    # ------------------------------------------------------------------

    def check(self):
        """Robot stationary: best-of-3 vote on fresh readings (about 0.12-0.18 s). True = obstacle ahead."""
        near = far = 0
        while near < 2 and far < 2:
            if self._read_near():
                near += 1
            else:
                far += 1
        return near >= 2

    # ------------------------------------------------------------------
    # robot moving
    # ------------------------------------------------------------------

    def reset(self):
        """Forget the filtered state (call when the robot starts a new leg)."""
        self.blocked = False
        self._streak = 0

    def update(self):
        """
        Call once per program cycle. Measures only when MIN_INTERVAL has
        passed, then needs CONFIRM_COUNT readings in a row that disagree
        with the current state before it changes. Returns self.blocked.
        """
        if time.perf_counter() - self._tLast < MIN_INTERVAL:
            return self.blocked

        near = self._read_near()
        if near == self.blocked:
            self._streak = 0
        else:
            self._streak += 1
            if self._streak >= CONFIRM_COUNT:
                self.blocked = near
                self._streak = 0
        return self.blocked

    def cleanup(self):
        """Leaves TRIG LOW. (GPIO.cleanup() at program exit turns both pins back into inputs.)"""
        GPIO.output(self.trig, GPIO.LOW)
