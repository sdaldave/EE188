"""
main_navigation.py 

    f / forward   
    r / right     
    l / left      
    c / calibrate  
    a / auto      
    s / stop      
    e / exit      

"""

import os
import time
import queue
import threading
import functools
from http.server import ThreadingHTTPServer, SimpleHTTPRequestHandler
from urllib.parse import urlparse, parse_qs
import RPi.GPIO as GPIO
from Motor import Motor
from DriveSystem import DriveSystem
from LineSensor import LineSensor
from Explorer import Explorer
from RobotMap import RobotMap, DIRECTIONS, DIR_VECTORS, STATE_NAMES, CONNECTED, DEAD_END, UNEXPLORED

# --- GPIO pin assignments (BCM numbering), from your wiring ---
LEFT_MOTOR_FWD = 8   # PIN_MOTOR1_LEGA
LEFT_MOTOR_BWD = 7   # PIN_MOTOR1_LEGB
RIGHT_MOTOR_FWD = 5  # PIN_MOTOR2_LEGB (swapped: right motor was wired reversed)
RIGHT_MOTOR_BWD = 6  # PIN_MOTOR2_LEGA (swapped: right motor was wired reversed)

# Deadband: lowest duty (0-100) at which each wheel starts turning (find with main_motor_test.py)
LEFT_MIN_DUTY = 50
RIGHT_MIN_DUTY = 50

LEFT_IR_PIN = 22
CENTER_IR_PIN = 27
RIGHT_IR_PIN = 17

# Where the map file goes: next to this program. The HTTP server must be
# started in this same folder (see above).
SERVE_DIR = os.path.dirname(os.path.abspath(__file__))
MAP_FILE = os.path.join(SERVE_DIR, "map_data.csv")
HTTP_PORT = 8000

# --- Calibration -- TUNE THESE on the real robot ---
PULL_FORWARD_DURATION = 0.25     # s to keep rolling after an intersection is detected, so the axle ends up over its middle
LEAVE_NODE_HOLDOFF = 0.30        # s after starting a leg during which intersections are ignored
# --- Slow-down checks for false intersections and potholes (all in plain seconds) ---
CREEP_LEVEL = 25                 # motor level (0-100) for the slow check crawl; raise it if the wheels stall
INTERSECTION_CONFIRM_TIME = 0.20 # s -- after a wide reading first appears it must keep going this long to be a real intersection
                                 # (a ~1 cm false branch is over almost at once; a real ~5 cm one keeps going)
                                 # real intersections skipped -> make it SHORTER; false branches still stopping it -> LONGER
CONFIRM_DROPOUT = 0.06          # s -- a wide reading may flicker off this briefly during the check without failing it
FALSE_BRANCH_HOLDOFF = 0.08     # s after rejecting a false branch during which wide readings are ignored
GAP_MAX_TIME = 0.33              # s -- a missing line shorter than this (pothole, <= 1 cm) is crossed, not treated as a dead end
                                 # still turning around at potholes -> make it LONGER
PIVOT_SPEED = 55                 # duty % while rotating in place (lower = steadier, too low may stall)
PIVOT_RATE_DEG_PER_S = 180.0     # how fast the robot rotates at PIVOT_SPEED -- use the 'c' command to measure it
PIVOT_LEAVE_CONFIRM = 0.03       # s the center sensor must be off the tape before it counts as "left it"
PIVOT_TAPE_CONFIRM = 0.07        # s the center sensor must see tape before it counts as a path (skips <1 cm patches)
PATH_CENTER_OFFSET_DEG = 15.0    # degrees between the sensor FIRST seeing a path and the path's middle
PIVOT_TIMEOUT = 8.0              # s -- give up rotating if no path shows up
LOST_SWEEP_ANGLE_DEG = 50.0      # how far each way to look for a lost path before deciding it is a dead end
U_TURN_DIRECTION = "RIGHT"       # which way to spin when turning around at a dead end
CAL_SPIN_SECONDS = 1.0           # how long the 'c' command spins

# Normal line tracking (filtered sensor state -> movement)
TRACKING_RESPONSE = {
    3: "STRAIGHT",
    4: "VEER_RIGHT",
    2: "STEER_RIGHT",
    7: "VEER_LEFT",
    5: "STEER_LEFT",
}

COMMANDS = {
    "f": "forward", "forward": "forward",
    "r": "right", "right": "right",
    "l": "left", "left": "left",
    "c": "calibrate", "calibrate": "calibrate",
    "a": "auto", "auto": "auto",
    "s": "stop", "stop": "stop",
    "e": "exit", "exit": "exit", "q": "exit",
}


# ----------------------------------------------------------------------
# Low-level helpers
# ----------------------------------------------------------------------

def spin(drive, direction):
    """Starts rotating in place ("RIGHT" = clockwise, "LEFT" = counterclockwise)."""
    sign = 1 if direction == "RIGHT" else -1
    drive.left.setLevel(sign * PIVOT_SPEED)
    drive.right.setLevel(-sign * PIVOT_SPEED)


def wait_for_center(sensors, wantState, confirmDuration, deadline):
    """
    Keeps stepping the sensor filter until the center sensor has been
    `wantState` (1 = tape, 0 = off the tape) continuously for
    confirmDuration seconds. Returns the time that confirmed run began,
    or None if `deadline` passes first.
    """
    runStart = None
    while time.time() < deadline:
        left, center, right = sensors.update()
        if center == wantState:
            if runStart is None:
                runStart = time.time()
            if time.time() - runStart >= confirmDuration:
                return runStart
        else:
            runStart = None
    return None


def rotate_to_next_path(drive, sensors, direction):
    left, center, right = sensors.update()
    startedOnTape = bool(center)

    startTime = time.time()
    deadline = startTime + PIVOT_TIMEOUT
    spin(drive, direction)

    if startedOnTape:
        # first get off the path we are sitting on
        if wait_for_center(sensors, 0, PIVOT_LEAVE_CONFIRM, deadline) is None:
            drive.stop()
            return None, startedOnTape

    edgeTime = wait_for_center(sensors, 1, PIVOT_TAPE_CONFIRM, deadline)
    drive.stop()

    if edgeTime is None:
        return None, startedOnTape

    angle = PIVOT_RATE_DEG_PER_S * (edgeTime - startTime) + PATH_CENTER_OFFSET_DEG
    return angle, startedOnTape


def sweep_for_path(drive, sensors, firstDirection):
    """
    The line was lost: look for it a little way to each side (about
    LOST_SWEEP_ANGLE_DEG). Returns True (and stops) as soon as any
    sensor sees tape, False if nothing turned up.
    """
    sweepTime = LOST_SWEEP_ANGLE_DEG / PIVOT_RATE_DEG_PER_S
    otherDirection = "LEFT" if firstDirection == "RIGHT" else "RIGHT"

    # one way, then back across the middle to the other side
    for direction, duration in ((firstDirection, sweepTime), (otherDirection, 2 * sweepTime)):
        spin(drive, direction)
        endTime = time.time() + duration
        while time.time() < endTime:
            left, center, right = sensors.update()
            if left or center or right:
                drive.stop()
                return True

    drive.stop()
    return False


def calibrate_spin(drive):
    """Spins right for CAL_SPIN_SECONDS and asks how far it went, to find the spin rate."""
    global PIVOT_RATE_DEG_PER_S

    print(f"\nThe robot will spin RIGHT for {CAL_SPIN_SECONDS:g} s. Note where it points before and after.")
    read_terminal_line("Press Enter to start... ")

    spin(drive, "RIGHT")
    endTime = time.time() + CAL_SPIN_SECONDS
    while time.time() < endTime:
        pass
    drive.stop()

    answer = read_terminal_line("How many degrees did it rotate? (blank to skip) ").strip()
    if not answer:
        return
    try:
        degrees = float(answer)
    except ValueError:
        print("Not a number -- spin rate unchanged.")
        return

    PIVOT_RATE_DEG_PER_S = degrees / CAL_SPIN_SECONDS
    print(f"Spin rate set to {PIVOT_RATE_DEG_PER_S:.0f} deg/s for this run.")
    print(f"To keep it, set PIVOT_RATE_DEG_PER_S = {PIVOT_RATE_DEG_PER_S:.0f} at the top of the file.")


# ----------------------------------------------------------------------
# Commands from the terminal AND from MATLAB
# ----------------------------------------------------------------------

commandQueue = queue.Queue()      # items are (source, text): source is "term" or "matlab"
stateLock = threading.Lock()
webState = {"busy": False}        # True while a command is running / queued
stopEvent = threading.Event()     # set by "stop"; auto-explore checks it between steps


class RobotRequestHandler(SimpleHTTPRequestHandler):

    def do_GET(self):
        url = urlparse(self.path)
        if url.path != "/cmd":
            super().do_GET()
            return

        text = parse_qs(url.query).get("c", [""])[0].strip().lower()
        if text not in COMMANDS:
            reply = "unknown"
        elif COMMANDS[text] == "calibrate":
            reply = "terminal-only"   # calibration asks questions in the terminal
        elif COMMANDS[text] == "stop":
            stopEvent.set()           # allowed even while the robot is busy
            reply = "ok"
        else:
            with stateLock:
                if webState["busy"]:
                    reply = "busy"
                else:
                    webState["busy"] = True
                    commandQueue.put(("matlab", text))
                    reply = "ok"

        body = reply.encode()
        self.send_response(200)
        self.send_header("Content-Type", "text/plain")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def end_headers(self):
        self.send_header("Cache-Control", "no-store")  # MATLAB must always get the newest map
        super().end_headers()

    def log_message(self, *args):
        pass  # keep the robot's terminal clean


def start_server():
    """Starts the HTTP server in a background thread. Returns it (or None if the port is taken)."""
    handler = functools.partial(RobotRequestHandler, directory=SERVE_DIR)
    try:
        server = ThreadingHTTPServer(("", HTTP_PORT), handler)
    except OSError:
        print(f"WARNING: port {HTTP_PORT} is already in use, so MATLAB control is OFF.")
        print("         Stop the old server (pkill -f http.server) and run this program again.")
        return None
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


def terminal_reader():
    """Background thread: every line typed in the terminal goes into the command queue."""
    while True:
        try:
            line = input()
        except EOFError:
            return
        text = line.strip().lower()
        if COMMANDS.get(text) == "stop":
            stopEvent.set()           # act at once: the main thread may be busy exploring
            print("[stop requested]")
        else:
            commandQueue.put(("term", text))


def read_terminal_line(prompt):
    """Waits for a line typed in the terminal (used by the calibrate command)."""
    print(prompt, end="", flush=True)
    while True:
        source, text = commandQueue.get()
        if source == "term":
            return text


# ----------------------------------------------------------------------
# Navigation
# ----------------------------------------------------------------------

class Navigator:
    def __init__(self, drive, sensors, robotMap, onChange=None):
        """onChange: optional function called every time the map changes, so it can
        be saved at once and MATLAB shows the map building up live."""
        self.drive = drive
        self.sensors = sensors
        self.map = robotMap
        self.onChange = onChange
        self.pos = None     # (x, y) of the node we are at; None until the first intersection
        self.heading = 0    # 0..7, 0 = North (the direction we started facing)
        drive.behaviors["CREEP"] = (CREEP_LEVEL, CREEP_LEVEL)   # slow, straight: used for the checks below

    def _sync_map(self):
        self.map.robotPos = self.pos
        self.map.heading = self.heading

    def _changed(self):
        """Tells the program the map just changed (it saves the CSV for MATLAB)."""
        if self.onChange:
            self.onChange()

    def report(self):
        if self.pos is None:
            print(f"Not at an intersection yet (facing {DIRECTIONS[self.heading]}).")
            return
        states = self.map.nodes[self.pos]
        summary = ", ".join(f"{DIRECTIONS[d]}={STATE_NAMES[states[d]]}" for d in range(8))
        print(f"At node {self.pos}, facing {DIRECTIONS[self.heading]}")
        print(f"  {summary}")

    # --- Turn Right / Turn Left ---------------------------------------

    def turn(self, direction):
        sign = 1 if direction == "RIGHT" else -1
        angle, startedOnTape = rotate_to_next_path(self.drive, self.sensors, direction)

        if angle is None:
            print("No path found while rotating -- stopped.")
            return None

        steps = max(1, int(round(angle / 45.0)))   # how many 45-degree steps we turned
        newHeading = (self.heading + sign * steps) % 8

        if self.pos is not None:
            # the direction we started in: a path if the sensor was on tape
            if startedOnTape:
                self.map.markPath(self.pos, self.heading)
            else:
                self.map.markNoPath(self.pos, self.heading)
            # directions we swept past without seeing anything
            for k in range(1, steps):
                self.map.markNoPath(self.pos, self.heading + sign * k)
            # the path we stopped on
            self.map.markPath(self.pos, newHeading)

        self.heading = newHeading
        self._sync_map()
        self._changed()
        return steps    # how many 45-degree steps it turned (None = no path found)

    # --- Move Forward --------------------------------------------------

    def move_forward(self):
        if self.pos is not None:
            left, center, right = self.sensors.update()
            if not center:
                self.map.markNoPath(self.pos, self.heading)
                self._sync_map()
                self._changed()
                print("No path ahead -- staying put.")
                return
            self.map.markPath(self.pos, self.heading)
            self.map.moving = True          # MATLAB now draws the robot on its way along this path
            self._sync_map()
            self._changed()

        startPos = self.pos
        deadEndTurned = self.follow_path()
        self.arrive(startPos, deadEndTurned)

    def pull_forward(self):
        """Rolls on a little so the wheel axle ends up over the middle of the intersection."""
        self.drive.straight(duration=PULL_FORWARD_DURATION)

    def confirm_intersection(self):
        """
        A wide reading (all sensors on tape) just appeared. Slow right
        down and keep going straight a short distance: a real
        intersection (~5 cm wide) keeps reading wide, a false branch or
        patch (~1 cm) is over almost at once. Returns True only for a
        real intersection.
        """
        drive, sensors = self.drive, self.sensors
        drive.applyBehavior("CREEP")
        startTime = time.time()
        endTime = startTime + INTERSECTION_CONFIRM_TIME
        lastWide = startTime

        while time.time() < endTime:
            state, _ = sensors.getState()
            if state in (6, 8):
                lastWide = time.time()
            elif time.time() - lastWide > CONFIRM_DROPOUT:
                print(f"  (false branch ignored: wide for only {lastWide - startTime:.2f} s of {INTERSECTION_CONFIRM_TIME:.2f} s)")
                return False
        print("  (intersection confirmed)")
        return True

    def cross_gap(self):
        drive, sensors = self.drive, self.sensors
        drive.applyBehavior("CREEP")
        startTime = time.time()
        endTime = startTime + GAP_MAX_TIME

        while time.time() < endTime:
            state, _ = sensors.getState()
            if state != 1:
                print(f"  (gap crossed: line back after {time.time() - startTime:.2f} s of {GAP_MAX_TIME:.2f} s)")
                return True
        print(f"  (no line for {GAP_MAX_TIME:.2f} s -- not a pothole)")
        return False

    def follow_path(self):
        drive, sensors = self.drive, self.sensors
        lastDirection = "RIGHT"        # side of the most recent correction, used to pick which way to look first
        lastState = 3                  # last normal tracking state seen
        deadEndTurned = False
        ignoreIntersectionsUntil = time.time() + LEAVE_NODE_HOLDOFF

        while True:
            state, _ = sensors.getState()

            if state in TRACKING_RESPONSE:
                drive.applyBehavior(TRACKING_RESPONSE[state])
                lastState = state
                if state in (4, 2):
                    lastDirection = "RIGHT"
                elif state in (7, 5):
                    lastDirection = "LEFT"

            elif state in (6, 8):  # perpendicular extension under the sensors: maybe an intersection
                if time.time() < ignoreIntersectionsUntil:
                    drive.applyBehavior("STRAIGHT")
                elif self.confirm_intersection():
                    self.pull_forward()
                    return deadEndTurned
                else:
                    ignoreIntersectionsUntil = time.time() + FALSE_BRANCH_HOLDOFF

            else:  # state 1: no path under any sensor
                # Just drifted off to one side (far left / far right)? Then look for the line at once.
                # Otherwise it may be a pothole: creep over it before deciding anything.
                if lastState not in (2, 5) and self.cross_gap():
                    continue  # tape is back -- it was only a gap

                drive.stop()
                if sweep_for_path(drive, sensors, lastDirection):
                    continue  # found it again (gently pushed off, or a sharp bend) -- tracking resumes

                print("Dead end -- turning around.")
                rotate_to_next_path(drive, sensors, U_TURN_DIRECTION)
                self.heading = (self.heading + 4) % 8
                deadEndTurned = True
                ignoreIntersectionsUntil = time.time() + LEAVE_NODE_HOLDOFF

    def arrive(self, startPos, deadEndTurned):
        back = (self.heading + 4) % 8   # the direction we just came from

        if startPos is None:
            # the first intersection found becomes (0, 0)
            newPos = (0, 0)
            backState = DEAD_END if deadEndTurned else UNEXPLORED
        elif deadEndTurned:
            # we are back at the node we left; the path we left by is a dead end
            newPos = startPos
            backState = DEAD_END
        else:
            dx, dy = DIR_VECTORS[self.heading]
            newPos = (startPos[0] + dx, startPos[1] + dy)
            backState = CONNECTED
            self.map.setState(startPos, self.heading, CONNECTED)  # the path we left by joins two intersections

        self.map.addNode(newPos)
        self.map.setState(newPos, back, backState)
        self.pos = newPos
        self.map.moving = False
        self._sync_map()
        self._changed()


# ----------------------------------------------------------------------
# Main loop
# ----------------------------------------------------------------------

def next_command():
    """Waits for the next command from the terminal or MATLAB. Returns the command name."""
    print("\nCommand: [f]orward, [l]eft, [r]ight, [a]uto-explore, [s]top, [c]alibrate spin, [e]xit > ", end="", flush=True)
    while True:
        source, text = commandQueue.get()
        if text in COMMANDS:
            if source == "matlab":
                print(f"[from MATLAB] {text}")
            return COMMANDS[text]
        print("Unknown command. > ", end="", flush=True)


def main():
    GPIO.setmode(GPIO.BCM)

    leftMotor = Motor(LEFT_MOTOR_FWD, LEFT_MOTOR_BWD, LEFT_MIN_DUTY)
    rightMotor = Motor(RIGHT_MOTOR_FWD, RIGHT_MOTOR_BWD, RIGHT_MIN_DUTY)
    drive = DriveSystem(leftMotor, rightMotor)
    sensors = LineSensor(LEFT_IR_PIN, CENTER_IR_PIN, RIGHT_IR_PIN, filtered=True)

    robotMap = RobotMap()
    navigator = Navigator(drive, sensors, robotMap, onChange=lambda: robotMap.save(MAP_FILE))
    robotMap.save(MAP_FILE)
    explorer = Explorer(navigator, robotMap, stopEvent, onStep=lambda: robotMap.save(MAP_FILE))

    server = start_server()
    threading.Thread(target=terminal_reader, daemon=True).start()

    print(f"Map file: {MAP_FILE}")
    if server:
        print(f"MATLAB can download the map and send commands on port {HTTP_PORT}.")

    try:
        while True:
            command = next_command()
            with stateLock:
                webState["busy"] = True

            if command == "exit":
                break
            elif command == "forward":
                navigator.move_forward()
            elif command == "right":
                navigator.turn("RIGHT")
            elif command == "left":
                navigator.turn("LEFT")
            elif command == "auto":
                result = explorer.run()
                print(f"Auto-explore finished: {result}.")
            elif command == "calibrate":
                calibrate_spin(drive)

            robotMap.save(MAP_FILE)
            navigator.report()

            with stateLock:
                webState["busy"] = False

    except KeyboardInterrupt:
        pass

    finally:
        if server:
            server.shutdown()
        drive.stop()
        leftMotor.cleanup()
        rightMotor.cleanup()
        GPIO.cleanup()
        print("Robot shut down.")


if __name__ == "__main__":
    main()
