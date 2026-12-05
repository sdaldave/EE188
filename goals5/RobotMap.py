"""
RobotMap.py

The robot's map and its CSV export (Goals 3, Sections 3 and 4).

The map is a set of NODES (intersections). Each node sits at integer
grid coordinates (X, Y) -- one grid step is one 50 cm side -- and has 8
possible path connections: N, NE, E, SE, S, SW, W, NW. Each connection
is in one of five states:

    0 unknown     not observed yet
    1 unconnected observed, no path there
    2 unexplored  a path was detected but not traversed yet
    3 connected   traversed and confirmed to join two intersections
    4 dead end    traversed, leads nowhere
    5 blocked     (Goals 5) an obstacle is on the path right now. Temporary:
                  it OVERRIDES the state above while the obstacle is there.
                  The real state is kept underneath and comes back as soon
                  as the block is cleared.

CSV encoding (one row per node, one header row), same idea as the
manual's sample table:

    R,X,Y,N,NE,E,SE,S,SW,W,NW,H

    R  : 1 if the robot is at this node, else 0
    X,Y: the node's grid position (the first node found is 0,0)
    N..NW : the 8 connection states above
    H  : the robot's heading (0=N, 1=NE, 2=E, ... 7=NW). Only used on
         the row where R = 1, so the plot can draw the arrow the right
         way round.

How it reaches MATLAB (Section 3): save() writes the file into the
program's own folder; the Pi's HTTP server (started in that folder)
serves it, and map_visualizer.m downloads and plots it every second.
save() writes to a temporary file first and then swaps it in, so
MATLAB can never download a half-written file.
"""

import csv
import os

DIRECTIONS = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"]
DIR_VECTORS = [(0, 1), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1), (-1, 0), (-1, 1)]

UNKNOWN, UNCONNECTED, UNEXPLORED, CONNECTED, DEAD_END, BLOCKED = 0, 1, 2, 3, 4, 5
STATE_NAMES = ["unknown", "unconnected", "unexplored", "connected", "dead end", "blocked"]

CSV_HEADER = ["R", "X", "Y"] + DIRECTIONS + ["H"]


class RobotMap:
    def __init__(self):
        self.nodes = {}        # (x, y) -> list of 8 REAL connection states (never BLOCKED)
        self.blocked = set()   # {((x, y), direction)}: paths with an obstacle on them right now
        self.robotPos = None   # (x, y) of the node the robot is at
        self.heading = 0       # 0..7, see DIRECTIONS

    def addNode(self, pos):
        """Creates the node if it is new (all 8 connections unknown)."""
        if pos not in self.nodes:
            self.nodes[pos] = [UNKNOWN] * 8

    def setState(self, pos, direction, state):
        """Forces a connection state."""
        self.addNode(pos)
        self.nodes[pos][direction % 8] = state

    def markPath(self, pos, direction):
        """A path was detected there: unknown/unconnected -> unexplored."""
        self.addNode(pos)
        if self.nodes[pos][direction % 8] in (UNKNOWN, UNCONNECTED):
            self.nodes[pos][direction % 8] = UNEXPLORED

    def markNoPath(self, pos, direction):
        """Looked there and found nothing: unknown -> unconnected."""
        self.addNode(pos)
        if self.nodes[pos][direction % 8] == UNKNOWN:
            self.nodes[pos][direction % 8] = UNCONNECTED

    # --- Goals 5: blocked paths ----------------------------------------

    def _otherEnd(self, pos, direction):
        """The (node, direction) at the far end of the path leaving `pos` in `direction`."""
        dx, dy = DIR_VECTORS[direction % 8]
        return (pos[0] + dx, pos[1] + dy), (direction + 4) % 8

    def setBlocked(self, pos, direction):
        """An obstacle is on this path. Also blocks the far end if that node is already known."""
        direction %= 8
        self.addNode(pos)
        self.blocked.add((pos, direction))
        other, back = self._otherEnd(pos, direction)
        if other in self.nodes and self.nodes[other][back] in (UNEXPLORED, CONNECTED):
            self.blocked.add((other, back))

    def clearBlocked(self, pos, direction):
        """The obstacle is gone: the path (and its far end) return to their real state."""
        direction %= 8
        self.blocked.discard((pos, direction))
        self.blocked.discard(self._otherEnd(pos, direction))

    def isBlocked(self, pos, direction):
        return (pos, direction % 8) in self.blocked

    def effectiveStates(self, pos):
        """The 8 states of a node as seen by Dijkstra / the explorer / MATLAB: BLOCKED overrides the real one."""
        states = list(self.nodes[pos])
        for d in range(8):
            if (pos, d) in self.blocked:
                states[d] = BLOCKED
        return states

    def save(self, path):
        """Writes the whole map to `path` as CSV (atomically)."""
        tmpPath = path + ".tmp"
        with open(tmpPath, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(CSV_HEADER)
            for (x, y) in sorted(self.nodes):
                states = self.effectiveStates((x, y))
                here = (self.robotPos == (x, y))
                writer.writerow([1 if here else 0, x, y] + states + [self.heading if here else 0])
        os.replace(tmpPath, path)

