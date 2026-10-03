import sys
import RPi.GPIO as GPIO


def _suppress_known_pwm_cleanup_bug(unraisable):
    """
    rpi-lgpio (the Raspberry Pi OS Bookworm compatibility shim behind
    RPi.GPIO) has a known harmless bug: a PWM object's automatic
    __del__ can fire *after* GPIO.cleanup() has already closed the
    chip handle, raising a TypeError. This always happens after our
    program has already finished correctly, so we quietly drop just
    that one specific error here and let anything else print as
    normal (installed once, at import time, for the whole program).
    """
    if (isinstance(unraisable.exc_value, TypeError)
            and type(unraisable.object).__name__ == "PWM"):
        return
    sys.__unraisablehook__(unraisable)


sys.unraisablehook = _suppress_known_pwm_cleanup_bug


class Motor:
    """
    Low-level motor class.

    Controls a single DC motor using two GPIO pins (one per spin
    direction), each driven by software PWM for speed control. This
    assumes a driver (e.g. L298N, DRV8833, TB6612) where PWM-ing the
    forward pin spins the motor forward, PWM-ing the backward pin spins
    it backward, and holding both LOW coasts/stops it.
    """

    PWM_FREQ = 1000  # Hz -- software PWM frequency

    def __init__(self, pin_forward, pin_backward):
        """
        pin_forward  : BCM GPIO pin that drives the motor forward
        pin_backward : BCM GPIO pin that drives the motor backward
        """
        self.pin_forward = pin_forward
        self.pin_backward = pin_backward

        GPIO.setup(self.pin_forward, GPIO.OUT)
        GPIO.setup(self.pin_backward, GPIO.OUT)

        self.pwm_forward = GPIO.PWM(self.pin_forward, self.PWM_FREQ)
        self.pwm_backward = GPIO.PWM(self.pin_backward, self.PWM_FREQ)

        self.pwm_forward.start(0)
        self.pwm_backward.start(0)

    def setLevel(self, level):
        """
        Sets the motor's speed and direction in one call.

        level : -100 (full reverse) ... 0 (stop) ... 100 (full forward)
        """
        level = max(-100, min(100, level))  # clamp to valid duty-cycle range

        if level >= 0:
            self.pwm_forward.ChangeDutyCycle(level)
            self.pwm_backward.ChangeDutyCycle(0)
        else:
            self.pwm_forward.ChangeDutyCycle(0)
            self.pwm_backward.ChangeDutyCycle(-level)

    def stop(self):
        """Stops the motor (both PWM duty cycles to 0)."""
        self.pwm_forward.ChangeDutyCycle(0)
        self.pwm_backward.ChangeDutyCycle(0)

    def cleanup(self):
        """Stops the PWM signals. Call once at program exit."""
        self.pwm_forward.stop()
        self.pwm_backward.stop()
