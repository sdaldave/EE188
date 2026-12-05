"""
Explorer.py  --  Goals 4: Auto-exploration

Adds the fourth command, AUTO-EXPLORE, on top of the three Goals 3
commands. It contains NO new movement behaviours: it only decides which
of Navigator.turn() / Navigator.move_forward() to call next (the
"logic tree" of the handout), and in what order.

The loop, per the handout's pseudocode (s = the robot's intersection):

    LOOP:
      if s has UNKNOWN paths:        do a 360-degree turn (scan_360)
      if s has UNEXPLORED paths:     turn to one of them, then forward
      else:                          Dijkstra -> go to the nearest
                                     intersection that still has
                                     unexplored / unknown paths
      if no intersection has any:    END (map fully explored)

Dijkstra's algorithm (Section 3): the nodes are the intersections in the
map and the links are the CONNECTED paths. Moving between intersections
along N/E/S/W costs 1, along a diagonal costs sqrt(2) = 1.4. The result
is C (cost to reach each node) and M (the previous node on the cheapest
route), from which the route is read back from the goal to the start.

Goals 5 (blocked paths): a blocked path is simply left out of the graph
(neighbors() and needs_work() look at map.effectiveStates(), where BLOCKED
overrides the real state), so Dijkstra "runs as usual". Blocked paths are
re-checked only when nothing else is left to explore (recheck_blocked): the
robot goes to the nearest blocked path, faces it, and the Navigator
re-measures it -- if the obstacle is gone, exploration simply continues
through it. If every blocked path is still blocked, it waits RECHECK_WAIT
seconds and tries again, until the obstacles are removed or stop is pressed.

Stopping: the program sets `stopEvent` (typing s, or the Stop button in
MATLAB). It is checked between steps, so the robot finishes the move it
is in the middle of and then stops.
"""

import heapq
import math

from RobotMap import (DIRECTIONS, DIR_VECTORS, STATE_NAMES,
                      UNKNOWN, UNCONNECTED, UNEXPLORED, CONNECTED, DEAD_END)

STRAIGHT_COST = 1.0
DIAGONAL_COST = math.sqrt(2)

MAX_TURNS_PER_SCAN = 12      # safety limit for one 360-degree scan
MAX_TURNS_TO_HEADING = 10    # safety limit when turning to a chosen heading
MAX_ACTIONS = 1000           # safety limit for a whole auto-explore run
RECHECK_WAIT = 3.0           # s to wait when every remaining path is still blocked


# ----------------------------------------------------------------------
# Dijkstra's algorithm on the map
# ----------------------------------------------------------------------

def link_cost(direction):
    """Cost of one link: 1 for N/E/S/W (even indexes), sqrt(2) for diagonals."""
    return STRAIGHT_COST if direction % 2 == 0 else DIAGONAL_COST


def neighbors(robotMap, pos):
    """Returns [(neighbourNode, cost, direction)] for every CONNECTED, unblocked path leaving `pos`."""
    result = []
    for direction, state in enumerate(robotMap.effectiveStates(pos)):
        if state == CONNECTED:
            dx, dy = DIR_VECTORS[direction]
            other = (pos[0] + dx, pos[1] + dy)
            if other in robotMap.nodes:
                result.append((other, link_cost(direction), direction))
    return result


def dijkstra(robotMap, start):
    """
    Cheapest cost from `start` to every node.
    Returns (C, M): C[node] = cost (inf if unreachable),
                    M[node] = the node you come from on the cheapest route.
    """
    C = {node: math.inf for node in robotMap.nodes}
    M = {}
    C[start] = 0.0
    queue = [(0.0, start)]                      # the queue Q, cheapest first

    while queue:
        cost, h = heapq.heappop(queue)          # h = the "hot-seat" node
        if cost > C[h]:
            continue                            # stale entry
        for a, step, _ in neighbors(robotMap, h):
            newCost = C[h] + step               # C'[a] = C[h] + cost(h -> a)
            if newCost < C[a] - 1e-9:           # better than what we knew
                C[a] = newCost
                M[a] = h
                heapq.heappush(queue, (newCost, a))
    return C, M


def route_from(M, start, goal):
    """Reads the route start -> goal back out of M. Returns a list of nodes, or None."""
    route = [goal]
    while route[-1] != start:
        if route[-1] not in M:
            return None
        route.append(M[route[-1]])
    route.reverse()
    return route


def needs_work(states):
    """True if a node still has an unknown or unexplored heading."""
    return UNKNOWN in states or UNEXPLORED in states


def nearest_work_node(robotMap, start):
    """
    The cheapest-to-reach node (other than `start`) that still has
    unknown/unexplored headings. Returns (node, route), or None if there
    is none reachable.
    """
    C, M = dijkstra(robotMap, start)
    candidates = [n for n in robotMap.nodes
                  if n != start and needs_work(robotMap.effectiveStates(n)) and C[n] < math.inf]
    if not candidates:
        return None
    goal = min(candidates, key=lambda n: (C[n], n))
    return goal, route_from(M, start, goal)


# ----------------------------------------------------------------------
# Auto-explore
# ----------------------------------------------------------------------

class Explorer:
    def __init__(self, navigator, robotMap, stopEvent, onStep=None):
        """
        navigator : the Navigator from main_navigation.py (turn / move_forward)
        robotMap  : the RobotMap it is filling in
        stopEvent : threading.Event; when set, auto-explore stops at the next step
        onStep    : optional function called after every step (used to save the map for MATLAB)
        """
        self.nav = navigator
        self.map = robotMap
        self.stopEvent = stopEvent
        self.onStep = onStep
        self.checked = set()     # blocked (node, direction) already re-checked in this round

    # --- small helpers -------------------------------------------------

    def stopped(self):
        return self.stopEvent.is_set()

    def _step(self):
        if self.onStep:
            self.onStep()

    def _circular_distance(self, a, b):
        return min((a - b) % 8, (b - a) % 8)

    # --- building blocks made only from turn / forward -------------------

    def scan_360(self):
        """
        Turns right all the way round (8 x 45 deg). Each turn() stops on
        the next path and records it; directions it sweeps past without
        seeing a path are recorded as unconnected. Returns False if
        stopped.
        """
        nav = self.nav
        print(f"Scanning 360 degrees at node {nav.pos}...")
        total = 0
        for _ in range(MAX_TURNS_PER_SCAN):
            if self.stopped():
                return False
            steps = nav.turn("RIGHT")
            if steps is None:
                print("Scan: no further path found, ending the scan.")
                break
            self._step()
            total += steps
            if total >= 8:      # back round to where we started
                break

        # Anything still unknown was swept past with no path: unconnected.
        states = self.map.nodes[nav.pos]
        for d in range(8):
            if states[d] == UNKNOWN:
                self.map.setState(nav.pos, d, UNCONNECTED)
        self._step()
        return True

    def turn_to(self, target):
        """
        Turns (the shorter way, using turn left/right) until the robot
        faces compass heading `target`. Returns True when it does.
        """
        nav = self.nav
        for _ in range(MAX_TURNS_TO_HEADING):
            if nav.heading == target:
                return True
            if self.stopped():
                return False
            diff = (target - nav.heading) % 8
            direction = "RIGHT" if diff <= 4 else "LEFT"
            if nav.turn(direction) is None:
                return False
            self._step()
        return nav.heading == target

    def direction_between(self, a, b):
        """The heading that leads from node a to the adjacent node b along a connected path."""
        for direction, state in enumerate(self.map.nodes[a]):
            dx, dy = DIR_VECTORS[direction]
            if state == CONNECTED and (a[0] + dx, a[1] + dy) == b:
                return direction
        return None

    def follow_route(self, route):
        """
        Drives node to node along a route. Returns True if it reached the
        last node, None if a path on the way turned out to be blocked (the
        robot is back at the node before it: re-plan), False if it stopped
        or got lost.
        """
        nav = self.nav
        for a, b in zip(route, route[1:]):
            if self.stopped():
                return False
            direction = self.direction_between(a, b)
            if direction is None:
                print(f"No connected path from {a} to {b}.")
                return False
            if not self.turn_to(direction):
                return False
            nav.move_forward()
            self._step()
            if nav.pos != b:
                if nav.pos == a and self.map.isBlocked(a, direction):
                    print(f"The path {a} -> {b} is blocked. Re-planning.")
                    return None
                print(f"Expected to reach {b} but I am at {nav.pos}. Stopping.")
                return False
        return True

    def recheck_blocked(self, pos):
        """
        Only blocked paths are left. Goes to the nearest one not yet looked
        at in this round and faces it (the Navigator re-measures whenever it
        faces a path). Returns None to carry on, or a result string to end.
        """
        C, M = dijkstra(self.map, pos)
        reachable = [(C[n], n, d) for n, d in self.map.blocked if C.get(n, math.inf) < math.inf]
        if not reachable:
            print("Blocked paths remain but I cannot reach any of them.")
            return "unreachable"

        todo = sorted(t for t in reachable if (t[1], t[2]) not in self.checked)
        if not todo:                                    # whole round done, all still blocked
            self.checked.clear()
            print(f"Everything left is still blocked. Waiting {RECHECK_WAIT:g} s...")
            return "stopped" if self.stopEvent.wait(RECHECK_WAIT) else None

        _, node, d = todo[0]
        if node != pos:
            print(f"Only blocked paths left. Going to {node} to re-check {DIRECTIONS[d]}.")
            ok = self.follow_route(route_from(M, pos, node))
            if ok is None:
                return None                             # something else got blocked: re-plan
            if not ok:
                return "stopped" if self.stopped() else "lost"
        if not self.turn_to(d):
            return "stopped" if self.stopped() else "lost"

        self.nav.refresh_blocked()                      # in case we were already facing it
        self.checked.add((node, d))
        self.checked.add(self.map._otherEnd(node, d))   # both ends of one path are one obstacle
        self._step()
        print(f"{node} {DIRECTIONS[d]} is " + ("still blocked." if self.map.isBlocked(node, d) else "clear now."))
        return None

    # --- the auto-explore command ------------------------------------------

    def run(self):
        """
        Explores until every node is fully explored or stop is requested.
        Returns "done", "stopped", "lost", "unreachable" or "failed".
        """
        nav = self.nav
        self.stopEvent.clear()

        if nav.pos is None:
            print("Auto-explore: driving to the first intersection...")
            nav.move_forward()
            self._step()
            if nav.pos is None:
                print("Auto-explore: no intersection found.")
                return "failed"

        for _ in range(MAX_ACTIONS):
            if self.stopped():
                print("Auto-explore stopped.")
                return "stopped"

            pos = nav.pos
            states = self.map.effectiveStates(pos)      # BLOCKED paths are neither unknown nor unexplored

            # 1. unknown headings here -> look all the way round
            if UNKNOWN in states:
                self.checked.clear()
                if not self.scan_360():
                    print("Auto-explore stopped.")
                    return "stopped"
                continue

            # 2. an unexplored path here -> take the one needing the least turning
            unexplored = [d for d in range(8) if states[d] == UNEXPLORED]
            if unexplored:
                self.checked.clear()
                d = min(unexplored, key=lambda t: self._circular_distance(t, nav.heading))
                print(f"Node {pos}: exploring {DIRECTIONS[d]}.")
                if not self.turn_to(d):
                    return "stopped" if self.stopped() else "lost"
                nav.move_forward()
                self._step()
                if (nav.pos == pos and self.map.nodes[pos][d] == UNEXPLORED
                        and not self.map.isBlocked(pos, d)):     # blocked is not the same as "no path"
                    print(f"Nothing found to the {DIRECTIONS[d]} -- marking it unconnected.")
                    self.map.setState(pos, d, UNCONNECTED)
                    self._step()
                continue

            # 3. this node is done -> Dijkstra to the nearest node with work left
            found = nearest_work_node(self.map, pos)
            if found is None and self.map.blocked:
                # 4. nothing else left, but some paths are blocked -> look at them again
                result = self.recheck_blocked(pos)
                if result is not None:
                    print("Auto-explore stopped." if result == "stopped" else f"Auto-explore: {result}.")
                    return result
                continue
            if found is None:
                leftover = [n for n, s in self.map.nodes.items() if needs_work(s)]
                if leftover:
                    print(f"Unexplored paths remain at {leftover} but I cannot reach them.")
                    return "unreachable"
                print("Map fully explored.")
                return "done"

            self.checked.clear()
            goal, route = found
            print(f"Node {pos} is explored. Going to {goal} via {route}.")
            if self.follow_route(route) is False:       # None = blocked on the way: just plan again
                return "stopped" if self.stopped() else "lost"

        print("Auto-explore: action limit reached, stopping.")
        return "failed"
