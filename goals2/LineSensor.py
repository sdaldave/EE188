from IR import IR


class LineSensor:
    """
    Robot-level sensing class.

    Combines three IR sensors (left, center, right) into one line
    sensor array and reports the combined state as the 1-8 numbers
    used in the manual's Section 4 truth table:

        state = (left * 4) + (center * 2) + right + 1

    which lines up 1:1 with the table:
        1 = 0,0,0  Off-track
        2 = 0,0,1  Far left
        3 = 0,1,0  Centered
        4 = 0,1,1  Slight left
        5 = 1,0,0  Far right
        6 = 1,0,1  (both outer sensors, center off)
        7 = 1,1,0  Slight right
        8 = 1,1,1  All three on line

    Each sensor must already be calibrated (Section 3.3) so a "1"
    means "on the dark line" and "0" means "on the background".
    """

    def __init__(self, leftPin, centerPin, rightPin):
        self.left = IR(leftPin)
        self.center = IR(centerPin)
        self.right = IR(rightPin)

    def read(self):
        """Returns the raw (left, center, right) 0/1 tuple."""
        return (self.left.read(), self.center.read(), self.right.read())

    def getState(self):
        """Returns (stateNumber 1-8, (left, center, right))."""
        l, c, r = self.read()
        state = (l * 4) + (c * 2) + r + 1
        return state, (l, c, r)
