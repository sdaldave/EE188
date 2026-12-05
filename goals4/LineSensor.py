"""
LineSensor.py

Robot-level sensing class. Combines three IR sensors (left, center,
right) into one line sensor array and reports the combined state as
the 1-8 numbers of the manual's truth table:

    state = (left * 4) + (center * 2) + right + 1

        1 = 0,0,0  Off-track          5 = 1,0,0  Far right
        2 = 0,0,1  Far left           6 = 1,0,1  (both outer sensors)
        3 = 0,1,0  Centered           7 = 1,1,0  Slight right
        4 = 0,1,1  Slight left        8 = 1,1,1  All three on line

filtered=False (default) : states come straight from the raw readings,
    exactly like Goals 2, so the older programs behave as before.
filtered=True : states come from the level filter in IR.py (Goals 3,
    Section 5). Call update() -- or getState(), which calls it -- ONCE
    per program cycle.
"""

import time
from IR import IR


class LineSensor:
    def __init__(self, leftPin, centerPin, rightPin, filtered=False):
        self.left = IR(leftPin)
        self.center = IR(centerPin)
        self.right = IR(rightPin)
        self.filtered = filtered

    def read(self):
        """Returns the raw (left, center, right) 0/1 tuple."""
        return (self.left.read(), self.center.read(), self.right.read())

    def update(self):
        """
        One filter step for all three sensors. Returns the (left,
        center, right) states -- filtered if filtered=True, raw if not.
        """
        now = time.time()
        states = (self.left.update(now), self.center.update(now), self.right.update(now))
        if self.filtered:
            return states
        return (self.left.raw, self.center.raw, self.right.raw)

    def getState(self):
        """Returns (stateNumber 1-8, (left, center, right)). One update per call."""
        l, c, r = self.update()
        state = (l * 4) + (c * 2) + r + 1
        return state, (l, c, r)
