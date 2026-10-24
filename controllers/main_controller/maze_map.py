"""
maze_map.py  --  place this file inside controllers/main_controller/

Grid map + frontier exploration + shortest path for the 9 x 4 maze.

Coordinates
-----------
A cell is (col, row).  col = 0..8 (left -> right), row = 0..3 where row 0 is the
row you ENTER the maze from (bottom row in the Webots view).  Directions are
fixed compass directions in the maze frame:

    NORTH = row + 1,  EAST = col + 1,  SOUTH = row - 1,  WEST = col - 1

The default start is cell (0, 0) facing NORTH (bottom-left corner, entering
from Section 1).  Change `start` / `heading` if your entrance differs.

How the controller should use it
--------------------------------
    maze = MazeMap()                        # when the maze entrance is detected

    # every time the robot is centred in a NEW cell:
    f, l, r = walls_from_sensors(reading_f, reading_l, reading_r)
    maze.observe(f, l, r, floor)            # floor: "BLUE"/"GREEN"/"RED"/other
    status, actions = maze.plan_next()

    # status: "EXPLORE"  -> run `actions`, then observe + plan_next() again
    #         "GOTO_END" -> run `actions` (shortest path to the red cell)
    #         "ARRIVED"  -> stop, light maze.majority() LED
    #         "NO_END"   -> whole maze explored but no red cell was seen
    #
    # actions is a list of "L", "R", "B" (turn 90 left / 90 right / 180) and "F"
    # (drive forward exactly one cell).  After the robot really performs each
    # action, call maze.apply(action) so the map's pose stays in sync.
"""

from collections import deque

NORTH, EAST, SOUTH, WEST = 0, 1, 2, 3
DELTA = {NORTH: (0, 1), EAST: (1, 0), SOUTH: (0, -1), WEST: (-1, 0)}

# A wall is "present" if the sensor reads under ~15 cm (raw 300). A centred robot
# reads ~9 cm (raw ~180) on the sides and ~8 cm (raw ~160) at the front when there
# is a wall, and more than ~30 cm when the cell is open.
WALL_RAW_THRESHOLD = 300.0


def walls_from_sensors(raw_front, raw_left, raw_right, threshold=WALL_RAW_THRESHOLD):
    """Convert raw distance readings to (front_wall, left_wall, right_wall).
    Only call this when the robot is centred in the cell and aligned with it."""
    return raw_front < threshold, raw_left < threshold, raw_right < threshold


class MazeMap:
    def __init__(self, cols=9, rows=4, start=(0, 0), heading=NORTH, end_weight=0.5):
        self.cols = cols
        self.rows = rows
        self.start = start
        self.pos = start
        self.heading = heading
        self.end_weight = end_weight   # how strongly to prefer targets near the end cell

        self.wall = {}        # (cell, direction) -> True (wall) / False (open); absent = unknown
        self.visited = set()
        self.tiles = {}       # cell -> "BLUE" / "GREEN"
        self.end_cell = None

        # The outer boundary is known from the rulebook (fixed arena size), which is
        # not hard-coding the maze: it says nothing about interior walls.
        for c in range(cols):
            self._set_wall((c, 0), SOUTH, True)
            self._set_wall((c, rows - 1), NORTH, True)
        for r in range(rows):
            self._set_wall((0, r), WEST, True)
            self._set_wall((cols - 1, r), EAST, True)

    # ------------------------------------------------------------------ helpers
    def in_bounds(self, cell):
        return 0 <= cell[0] < self.cols and 0 <= cell[1] < self.rows

    def neighbor(self, cell, d):
        dx, dy = DELTA[d]
        return (cell[0] + dx, cell[1] + dy)

    def _set_wall(self, cell, d, value):
        """Set a wall on one edge, mirrored on the neighbouring cell's side."""
        value = bool(value)
        self.wall[(cell, d)] = value
        nb = self.neighbor(cell, d)
        if self.in_bounds(nb):
            self.wall[(nb, (d + 2) % 4)] = value

    # ------------------------------------------------------------- observation
    def observe(self, front, left, right, floor=None):
        """Record the walls (relative to the robot) and floor colour of the
        current cell. If a later reading disagrees with an earlier one, the
        newer reading wins."""
        h = self.heading
        self._set_wall(self.pos, h, front)
        self._set_wall(self.pos, (h - 1) % 4, left)
        self._set_wall(self.pos, (h + 1) % 4, right)
        self.visited.add(self.pos)

        if floor in ("BLUE", "GREEN"):
            self.tiles[self.pos] = floor
        elif floor == "RED" and self.pos != self.start:
            # The red tile at the start belongs to the transition zone, not the end cell.
            self.end_cell = self.pos

    # ------------------------------------------------------------- tile counts
    def counts(self):
        blue = sum(1 for v in self.tiles.values() if v == "BLUE")
        green = sum(1 for v in self.tiles.values() if v == "GREEN")
        return blue, green

    def majority(self):
        """"BLUE", "GREEN", or None if tied (or nothing seen yet)."""
        blue, green = self.counts()
        if blue > green:
            return "BLUE"
        if green > blue:
            return "GREEN"
        return None

    def majority_decided(self):
        """True if the colour lead is bigger than the number of unvisited cells,
        so no remaining tiles could change the result. The bound is loose
        (every unvisited cell is assumed able to hold a tile), so it usually only
        becomes true late in the exploration."""
        blue, green = self.counts()
        unvisited = self.cols * self.rows - len(self.visited)
        return abs(blue - green) > unvisited

    # ---------------------------------------------------------------- planning
    def _bfs(self, src):
        """BFS over cells joined by known-open edges. Unvisited cells are
        reached but not expanded, because their other edges are unknown."""
        dist = {src: 0}
        parent = {src: None}
        queue = deque([src])
        while queue:
            cell = queue.popleft()
            if cell != src and cell not in self.visited:
                continue
            for d in range(4):
                if self.wall.get((cell, d)) is False:
                    nb = self.neighbor(cell, d)
                    if self.in_bounds(nb) and nb not in dist:
                        dist[nb] = dist[cell] + 1
                        parent[nb] = cell
                        queue.append(nb)
        return dist, parent

    @staticmethod
    def _path(parent, target):
        path = []
        cell = target
        while cell is not None:
            path.append(cell)
            cell = parent[cell]
        path.reverse()
        return path

    def _direction(self, a, b):
        for d in range(4):
            if self.neighbor(a, d) == b:
                return d
        raise ValueError(f"cells {a} and {b} are not adjacent")

    def actions_for_path(self, path):
        """Turn a list of cells (starting at the current cell) into actions."""
        actions = []
        h = self.heading
        for a, b in zip(path, path[1:]):
            d = self._direction(a, b)
            turn = (d - h) % 4
            if turn == 1:
                actions.append("R")
            elif turn == 2:
                actions.append("B")
            elif turn == 3:
                actions.append("L")
            actions.append("F")
            h = d
        return actions

    def _pick_frontier(self):
        """Nearest unvisited cell that is reachable through known-open edges.
        Once the end cell is known, targets nearer to it are preferred so the
        exploration tends to finish close to where the robot has to end up."""
        dist, parent = self._bfs(self.pos)
        candidates = [c for c in dist if c not in self.visited]
        if not candidates:
            return None

        def score(c):
            s = dist[c]
            if self.end_cell is not None:
                s += self.end_weight * (abs(c[0] - self.end_cell[0]) + abs(c[1] - self.end_cell[1]))
            return (s, dist[c], c)

        target = min(candidates, key=score)
        return self._path(parent, target)

    def _path_to_end(self):
        dist, parent = self._bfs(self.pos)
        if self.end_cell in dist:
            return self._path(parent, self.end_cell)
        return None

    def plan_next(self, allow_early_stop=False):
        """Decide what to do from the current (already observed) cell.
        Returns (status, actions) -- see the module docstring.

        allow_early_stop: if True, stop exploring as soon as the majority colour
        is mathematically decided and the end cell is known."""
        if self.end_cell is not None and allow_early_stop and self.majority_decided():
            return self._go_to_end()

        path = self._pick_frontier()
        if path is not None:
            return "EXPLORE", self.actions_for_path(path)

        # Nothing left to explore.
        if self.end_cell is None:
            return "NO_END", []
        return self._go_to_end()

    def _go_to_end(self):
        if self.pos == self.end_cell:
            return "ARRIVED", []
        path = self._path_to_end()
        if path is None:
            return "NO_END", []
        return "GOTO_END", self.actions_for_path(path)

    # ------------------------------------------------------------- pose update
    def apply(self, action):
        """Update the stored pose after the robot has performed `action`."""
        if action == "L":
            self.heading = (self.heading - 1) % 4
        elif action == "R":
            self.heading = (self.heading + 1) % 4
        elif action == "B":
            self.heading = (self.heading + 2) % 4
        elif action == "F":
            self.pos = self.neighbor(self.pos, self.heading)
        else:
            raise ValueError(f"unknown action {action!r}")