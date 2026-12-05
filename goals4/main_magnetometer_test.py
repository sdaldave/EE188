"""
main_magnetometer_test.py

Checks that the GY-271 / HW-246 magnetometer is wired and working.
Auto-detects which chip is on the board:

    0x1E -> HMC5883L        0x0D -> QMC5883L

and prints the raw magnetic field (x, y, z), the field strength, and a
compass angle ~5 times per second. Motors are NOT used.

How to read the output (hold the robot flat and level):
  * Angle : turn the robot slowly by hand one full circle. The angle
            should sweep smoothly through 0..360 and come back to where
            it began. Jumps or a flat number = problem.
  * Strength : should stay roughly constant while you turn it flat.
            If it swings a lot, something magnetic (motor, battery
            wire, screws) is close to the sensor -- move the sensor away.
  * Z     : should barely change while you turn it flat.
Install the library first if needed:  sudo apt install python3-smbus
"""

import math
import time

try:
    from smbus2 import SMBus
except ImportError:
    from smbus import SMBus

BUS_NUMBER = 1          # the Pi's main I2C bus (pins 3 and 5)
ADDR_HMC5883L = 0x1E
ADDR_QMC5883L = 0x0D


def to_signed(value):
    return value - 65536 if value > 32767 else value


def find_chip(bus):
    """Returns 'HMC5883L', 'QMC5883L' or None, by trying each known address."""
    for name, addr in (("HMC5883L", ADDR_HMC5883L), ("QMC5883L", ADDR_QMC5883L)):
        try:
            bus.read_byte(addr)
            return name
        except OSError:
            pass
    return None


def start_chip(bus, chip):
    if chip == "HMC5883L":
        bus.write_byte_data(ADDR_HMC5883L, 0x00, 0x70)   # 8-sample average, 15 Hz
        bus.write_byte_data(ADDR_HMC5883L, 0x01, 0x20)   # gain 1.3 Ga
        bus.write_byte_data(ADDR_HMC5883L, 0x02, 0x00)   # continuous measurement
    else:
        bus.write_byte_data(ADDR_QMC5883L, 0x0B, 0x01)   # set/reset period
        bus.write_byte_data(ADDR_QMC5883L, 0x09, 0x1D)   # 512 oversample, 8 G, 200 Hz, continuous


def read_xyz(bus, chip):
    """Returns the raw (x, y, z) field readings."""
    if chip == "HMC5883L":
        d = bus.read_i2c_block_data(ADDR_HMC5883L, 0x03, 6)       # order: X, Z, Y (big-endian)
        x = to_signed((d[0] << 8) | d[1])
        z = to_signed((d[2] << 8) | d[3])
        y = to_signed((d[4] << 8) | d[5])
    else:
        d = bus.read_i2c_block_data(ADDR_QMC5883L, 0x00, 6)       # order: X, Y, Z (little-endian)
        x = to_signed((d[1] << 8) | d[0])
        y = to_signed((d[3] << 8) | d[2])
        z = to_signed((d[5] << 8) | d[4])
    return x, y, z


def main():
    bus = SMBus(BUS_NUMBER)

    chip = find_chip(bus)
    if chip is None:
        print("No magnetometer found at 0x1E or 0x0D.")
        print("Check: I2C enabled? SDA->pin 3, SCL->pin 5, VCC->3.3V (pin 1), GND->pin 6.")
        print("Run  i2cdetect -y 1  and tell me what address (if any) shows up.")
        return

    print(f"Found {chip}. Turn the robot slowly by hand. Ctrl+C to stop.\n")
    start_chip(bus, chip)
    lastPrint = 0

    try:
        while True:
            if time.time() - lastPrint >= 0.2:
                x, y, z = read_xyz(bus, chip)
                strength = math.sqrt(x * x + y * y + z * z)
                angle = math.degrees(math.atan2(y, x)) % 360
                print(f"x={x:6d}  y={y:6d}  z={z:6d}   strength={strength:7.0f}   angle={angle:5.1f} deg")
                lastPrint = time.time()
    except KeyboardInterrupt:
        pass
    finally:
        bus.close()


if __name__ == "__main__":
    main()
