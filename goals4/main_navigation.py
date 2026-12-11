"""
main_navigation.py  --  Goals 4: Navigation, Mapping and Auto-explore

    f / forward   follow the path ahead to the next intersection. If the
                  path ends in a dead end the robot turns around by
                  itself and follows it back. If there is no path ahead,
                  it stays where it is.
    r / right     rotate in place clockwise until it finds the next path
    l / left      rotate in place counterclockwise until it finds the next path
    c / calibrate measure the spin rate (needed to tell 45 deg apart)
    a / auto      AUTO-EXPLORE (Goals 4): explore the whole map by itself
    s / stop      stop an auto-explore (works while the robot is busy)
    e / exit      stop the program and shut the robot down safely

While it moves, it builds the map (RobotMap.py) and saves it to
map_data.csv after every command, for MATLAB to download and draw.

-----------------------------------
Section 5 (filters)  : sensors = LineSensor(..., filtered=True), so all
                       decisions use the level filter in IR.py.
Section 2.2 (pull forward): on detecting an intersection the robot keeps
                       rolling for PULL_FORWARD_DURATION so its wheel
                       axle -- the pivot point -- ends up over the middle
                       of the intersection before it turns.
Section 3 (to MATLAB): the CSV is written next to this program. This
                       program starts its OWN small HTTP server (port
                       8000) that serves the CSV AND accepts commands from
                       map_visualizer.m, so you do NOT need to run
                       "python3 -m http.server" yourself (if one is still
                       running, stop it: pkill -f http.server).
Section 4 (the map)  : see RobotMap.py for the CSV layout.

How it knows which compass direction a path is in
-------------------------------------------------
Paths in the map are 45 degrees apart or more, so every path is in one
of 8 compass directions. While rotating, the robot spins at a steady
rate (PIVOT_RATE_DEG_PER_S), notes WHEN the center sensor first sees a
path, converts that time into an angle, and rounds it to the nearest 45
degrees. Everything is measured relative to the robot's own heading; the
first intersection it finds becomes (0, 0), and the heading it starts
with is called North.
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

LEFT_IR_PIN = 17
CENTER_IR_PIN = 27
RIGHT_IR_PIN = 22

# Where the map file goes: next to this program. The HTTP server must be
# started in this same folder (see above).
SERVE_DIR = os.path.dirname(os.path.abspath(__file__))
MAP_FILE = os.path.join(SERVE_DIR, "map_data.csv")
HTTP_PORT = 8000

# --- Calibration -- TUNE THESE on the real robot ---
PULL_FORWARD_DURATION = 0.37     # s to keep rolling after an intersection is detected, so the axle ends up over its middle
LEAVE_NODE_HOLDOFF = 0.40        # s after starting a leg during which intersections are ignored
PIVOT_SPEED = 38                 # duty % while rotating in place (lower = steadier, too low may stall)
PIVOT_RATE_DEG_PER_S = 180.0     # how fast the robot rotates at PIVOT_SPEED -- use the 'c' command to measure it
PIVOT_LEAVE_CONFIRM = 0.03       # s the center sensor must be off the tape before it counts as "left it"
PIVOT_TAPE_CONFIRM = 0.04        # s the center sensor must see tape before it counts as a path (skips <1 cm patches)
PATH_CENTER_OFFSET_DEG = 15.0    # degrees between the sensor FIRST seeing a path and the path's middle
PIVOT_TIMEOUT = 5.0              # s -- give up rotating if no path shows up
LOST_SWEEP_ANGLE_DEG = 50.0      # how far each way to look for a lost path before deciding it is a dead end
U_TURN_DIRECTION = "RIGHT"       # which way to spin when turning around at a dead end
CAL_SPIN_SECONDS = 2.0           # how long the 'c' command spins

# --- Thin lines and white gaps ---
CREEP_LEVEL = 18                 # slow crawl used to time a wide reading and to pull forward
INTERSECTION_MIN_TIME = 0.1     # s -- thin lines still detected: RAISE.  real intersections skipped: LOWER
INTERSECTION_MAX_TIME = 1.5      # s -- a wide reading this long is always an intersection
WIDE_DROPOUT = 0.08              # s -- ignores flicker while timing
FALSE_BRANCH_HOLDOFF = 0.04      # s -- pause after rejecting a thin line
GAP_MAX_TIME = 0.9              # s -- keep going straight over a white gap this long
GAP_BEHAVIOR = {2: "VEER_RIGHT", 5: "VEER_LEFT"}   # if the robot was a bit off-centre when a gap began,
                                                  # keep correcting gently through it instead of giving up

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
    """
    Rotates in place until the center sensor finds the next path, then
    stops. Returns (angleDeg, startedOnTape):
      angleDeg      : estimated angle from the starting heading to the
                      MIDDLE of the path that was found (None if no path
                      turned up before PIVOT_TIMEOUT)
      startedOnTape : True if a path was already under the center
                      sensor when the rotation began (i.e. a path
                      straight ahead)
    """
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
    """
    Serves files from this folder (so MATLAB can download map_data.csv)
    and also understands   GET /cmd?c=<f|l|r|a|s|e>   from MATLAB. A command
    is refused with "busy" while the robot is still executing the last one.
    """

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
    def __init__(self, drive, sensors, robotMap):
        self.drive = drive
        self.sensors = sensors
        self.map = robotMap
        self.pos = None       # (x, y) of the node we are at; None until the first intersection
        self.heading = 0      # 0..7, 0 = North (the direction we started facing)
        self.cameFrom = None  # heading that leads back to the node we just arrived from
                              # (Explorer tries this path last)

    def _sync_map(self):
        self.map.robotPos = self.pos
        self.map.heading = self.heading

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
            # NOTE: the starting heading is deliberately NOT marked here. At an
            # intersection the center sensor is always on tape, so "startedOnTape"
            # says nothing about whether a path leaves in that direction. A full
            # 360-degree scan marks it correctly when it comes back round.

            # directions we swept past without seeing anything
            for k in range(1, steps):
                self.map.markNoPath(self.pos, self.heading + sign * k)
            # the path we stopped on
            self.map.markPath(self.pos, newHeading)

        self.heading = newHeading
        self._sync_map()
        return steps    # how many 45-degree steps it turned (None = no path found)

    # --- Move Forward --------------------------------------------------

    def move_forward(self):
        if self.pos is not None:
            left, center, right = self.sensors.update()
            if not (left or center or right):
                self.map.markNoPath(self.pos, self.heading)
                self._sync_map()
                print("No path ahead -- staying put.")
                return
            self.map.markPath(self.pos, self.heading)

        startPos = self.pos
        flips, deadEnd = self.follow_path()
        self.arrive(startPos, flips, deadEnd)

    def pull_forward(self):
        """Crawls on a little so the wheel axle ends up over the middle of the intersection."""
        self.drive.behaviors["CREEP"] = (CREEP_LEVEL, CREEP_LEVEL)
        self.drive.applyBehavior("CREEP")
        endTime = time.time() + PULL_FORWARD_DURATION
        while time.time() < endTime:
            pass
        self.drive.stop()

    def check_intersection(self):
        """Crawls on and times a wide reading. True = real intersection, False = thin line."""
        self.drive.behaviors["CREEP"] = (CREEP_LEVEL, CREEP_LEVEL)
        self.drive.applyBehavior("CREEP")
        startTime = lastWide = time.time()
        while True:
            state, _ = self.sensors.getState()
            now = time.time()
            if state in (6, 8):
                lastWide = now
            if now - lastWide > WIDE_DROPOUT:
                wideFor = lastWide - startTime
                real = wideFor >= INTERSECTION_MIN_TIME
                print(f"  ({'intersection' if real else 'thin line ignored'}: wide for {wideFor:.2f} s)")
                return real
            if now - startTime > INTERSECTION_MAX_TIME:
                print("  (intersection: still wide)")
                return True

    def cross_gap(self, behavior="STRAIGHT"):
        """Keeps going over a missing line. True = carry on, False = line really gone."""
        self.drive.applyBehavior(behavior)
        startTime = time.time()
        while time.time() - startTime < GAP_MAX_TIME:
            state, _ = self.sensors.getState()
            if state != 1:
                print(f"  (gap bypassed: {time.time() - startTime:.2f} s)")
                return True
        print("  (no line -- not a gap)")
        return False

    def follow_path(self):
        """
        Line following (filtered sensors) until an intersection is
        reached and the robot has pulled forward and stopped. Turns
        around by itself at a dead end.
        Returns (flips, deadEnd):
          flips   : how many 180-degree turns it made on the way
          deadEnd : True if a dead end was met
        """
        drive, sensors = self.drive, self.sensors
        lastDirection = "RIGHT"        # side of the most recent correction, used to pick which way to look first
        lastState = 3                  # last normal tracking state seen
        flips = 0
        deadEnd = False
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

            elif state in (6, 8):  # perpendicular extension under the sensors: an intersection
                if time.time() < ignoreIntersectionsUntil:
                    drive.applyBehavior("STRAIGHT")
                elif self.check_intersection():
                    self.pull_forward()
                    return flips, deadEnd
                else:
                    ignoreIntersectionsUntil = time.time() + FALSE_BRANCH_HOLDOFF

            else:  # state 1: no path under any sensor
                if self.cross_gap(GAP_BEHAVIOR.get(lastState, "STRAIGHT")):
                    continue  # it was only a gap
                drive.stop()
                if sweep_for_path(drive, sensors, lastDirection):
                    continue  # found it again (gently pushed off, or a sharp bend) -- tracking resumes

                print("Dead end -- turning around.")
                rotate_to_next_path(drive, sensors, U_TURN_DIRECTION)
                self.heading = (self.heading + 4) % 8
                flips += 1
                deadEnd = True
                ignoreIntersectionsUntil = time.time() + LEAVE_NODE_HOLDOFF

    def arrive(self, startPos, flips, deadEnd):
        """
        Updates position and map after reaching an intersection.
        startPos : the node we left (None if we started mid-path)
        flips    : how many 180-degree turns happened on the way. Odd =
                   we are back at startPos; even = we reached the far node.
        deadEnd  : a dead end was met on the way
        """
        back = (self.heading + 4) % 8   # the path we just came along, seen from this node
        self.cameFrom = back
        returned = flips % 2 == 1

        if startPos is None:
            # the first intersection found becomes (0, 0)
            newPos = (0, 0)
            backState = DEAD_END if deadEnd else UNEXPLORED
        elif returned:
            # back at the node we left: the path we left by is a dead end
            newPos = startPos
            backState = DEAD_END if deadEnd else None
        else:
            dx, dy = DIR_VECTORS[self.heading]
            newPos = (startPos[0] + dx, startPos[1] + dy)
            backState = CONNECTED
            self.map.setState(startPos, self.heading, CONNECTED)  # the path we left by joins two intersections

        self.map.addNode(newPos)
        if backState is not None:
            self.map.setState(newPos, back, backState)
        self.pos = newPos
        self._sync_map()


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
    navigator = Navigator(drive, sensors, robotMap)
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
