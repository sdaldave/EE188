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

CSV encoding (one row per node, one header row), same idea as the
manual's sample table:

    R,X,Y,N,NE,E,SE,S,SW,W,NW,H,M

    R  : 1 if the robot is at this node, else 0
    X,Y: the node's grid position (the first node found is 0,0)
    N..NW : the 8 connection states above
    H  : the robot's heading (0=N, 1=NE, 2=E, ... 7=NW). Only used on
         the row where R = 1, so the plot can draw the arrow the right
         way round.
    M  : 1 on the robot's row while it is driving along a path (between
         two intersections), else 0. MATLAB uses it to draw the robot
         arrow half-way along the path it is on, so the map moves live.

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

UNKNOWN, UNCONNECTED, UNEXPLORED, CONNECTED, DEAD_END = 0, 1, 2, 3, 4
STATE_NAMES = ["unknown", "unconnected", "unexplored", "connected", "dead end"]

CSV_HEADER = ["R", "X", "Y"] + DIRECTIONS + ["H", "M"]


class RobotMap:
    def __init__(self):
        self.nodes = {}        # (x, y) -> list of 8 connection states
        self.robotPos = None   # (x, y) of the node the robot is at
        self.heading = 0       # 0..7, see DIRECTIONS
        self.moving = False    # True while the robot is driving between two intersections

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

    def save(self, path):
        """Writes the whole map to `path` as CSV (atomically)."""
        tmpPath = path + ".tmp"
        with open(tmpPath, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(CSV_HEADER)
            for (x, y), states in sorted(self.nodes.items()):
                here = (self.robotPos == (x, y))
                writer.writerow([1 if here else 0, x, y] + states
                                + [self.heading if here else 0, 1 if (here and self.moving) else 0])
        os.replace(tmpPath, path)