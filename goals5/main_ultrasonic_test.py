"""
main_ultrasonic_test.py

Diagnostic/calibration tool for the HC-SR04. Motors are NOT used.
BEFORE the first run read the wiring/safety notes at the top of Ultrasonic.py.

    1  Live distance      : check readings against a ruler
    2  Speed of sound     : lab report 1.1 -- robot ~1 m from a wall, t -> v = 2d/t
    3  Sensing latency    : lab report 1.3 -- how long a reading takes, and what that
                            means in centimetres of robot travel
    4  Filtered detector  : what the robot actually uses while driving; slide a box in
                            and out to find / confirm OBSTACLE_RANGE_CM (lab report 4.3)
"""

import time
import statistics
import RPi.GPIO as GPIO
from Ultrasonic import (Ultrasonic, TRIG_PIN, ECHO_PIN, SPEED_OF_SOUND,
                        MIN_INTERVAL, CONFIRM_COUNT, OBSTACLE_RANGE_CM)

SAMPLES = 20


def ask_float(prompt, default):
    answer = input(f"{prompt} [{default}]: ").strip()
    try:
        return float(answer) if answer else default
    except ValueError:
        return default


def live(sonar):
    print("Live distance (0-100 cm). Ctrl+C to go back.")
    while True:
        d = sonar.measure(maxCm=100)
        print("no echo (> 100 cm)" if d is None else f"{d:6.1f} cm   (took {sonar.lastDuration * 1000:.1f} ms)")
        time.sleep(0.1)


def speed_of_sound(sonar):
    d = ask_float("Distance from sensor face to wall, metres", 1.0)
    print(f"Taking {SAMPLES} readings...")
    widths = []
    for _ in range(SAMPLES):
        w = sonar.read_pulse(maxCm=d * 100 * 1.5)
        if w is not None:
            widths.append(w)
    if len(widths) < SAMPLES // 2:
        print(f"Only {len(widths)} usable echoes -- aim the sensor square at a flat wall and retry.")
        return
    t = statistics.mean(widths)
    spread = statistics.stdev(widths) if len(widths) > 1 else 0.0
    v = 2 * d / t
    print(f"  mean t = {t * 1000:.3f} ms  (std {spread * 1000:.3f} ms, {len(widths)} readings)")
    print(f"  v_sound = 2d / t = {v:.1f} m/s     (nominal {SPEED_OF_SOUND:.0f} m/s, error {100 * (v - SPEED_OF_SOUND) / SPEED_OF_SOUND:+.1f} %)")


def latency(sonar):
    speed = ask_float("Robot driving speed, cm/s", 25.0)
    print(f"Taking {SAMPLES} readings at the current obstacle position (run once WITH and once WITHOUT an obstacle in range)...")
    times = []
    for _ in range(SAMPLES):
        sonar.read_pulse()
        times.append(sonar.lastDuration)
    mean = statistics.mean(times)
    print(f"  one reading, trigger -> result: min {min(times) * 1000:.2f}  mean {mean * 1000:.2f}  max {max(times) * 1000:.2f} ms")

    worst = MIN_INTERVAL + max(times)                       # obstacle appears just after a reading
    declared = (CONFIRM_COUNT - 1) * MIN_INTERVAL + worst   # plus the extra confirming reading(s)
    print(f"  worst-case time from an obstacle appearing to the robot declaring it: {declared * 1000:.0f} ms")
    print(f"  at {speed:g} cm/s the robot travels {speed * declared:.1f} cm in that time (plus the time to stop/spin).")


def detector(sonar):
    print(f"Filtered detector, range {sonar.maxCm:g} cm. Prints on every change. Ctrl+C to go back.")
    last = None
    while True:
        blocked = sonar.update()
        if blocked != last:
            print(f"{'OBSTACLE' if blocked else 'clear   '}   latest reading: "
                  f"{'none' if sonar.distance is None else f'{sonar.distance:.1f} cm'}")
            last = blocked


MENU = {"1": ("Live distance", live), "2": ("Speed of sound", speed_of_sound),
        "3": ("Sensing latency", latency), "4": ("Filtered obstacle detector", detector)}


def main():
    GPIO.setmode(GPIO.BCM)
    try:
        sonar = Ultrasonic(TRIG_PIN, ECHO_PIN, OBSTACLE_RANGE_CM)
    except (ValueError, RuntimeError) as e:
        print(f"Refusing to start: {e}")
        GPIO.cleanup()
        return

    try:
        while True:
            print("\n--- Ultrasonic test ---")
            for key, (name, _) in MENU.items():
                print(f"  {key}: {name}")
            print("  q: Quit")
            choice = input("Select: ").strip().lower()
            if choice == "q":
                break
            if choice in MENU:
                try:
                    MENU[choice][1](sonar)
                except KeyboardInterrupt:
                    print()
            else:
                print("Invalid selection.")
    except KeyboardInterrupt:
        pass
    finally:
        sonar.cleanup()
        GPIO.cleanup()


if __name__ == "__main__":
    main()
