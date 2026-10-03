import RPi.GPIO as GPIO


class IR:
    """
    Low-level IR class.

    Wraps a single IR sensor module's digital output pin. The MH-8
    style module used in this lab has an onboard comparator (the blue
    potentiometer) that already converts the raw reflectance signal
    into one HIGH/LOW digital output -- there's no separate analog
    channel wired to the Pi's GPIO, matching the behavior of the
    provided senseIR.py sample. If you swap in a sensor with a true
    analog line (read through an ADC like an MCP3008), add a
    readAnalog() method here.
    """

    def __init__(self, pin):
        self.pin = pin
        GPIO.setup(self.pin, GPIO.IN)

    def read(self):
        """Returns the digital reading (0 or 1) from the sensor."""
        return GPIO.input(self.pin)
