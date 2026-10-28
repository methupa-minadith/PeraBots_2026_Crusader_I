"""
Coordinates
-----------
A cell is (col, row).  col = 0..8 (left -> right), row = 0..3 where row 0 is the
row the robot enter the maze from.

"""

from collections import deque

NORTH, EAST, SOUTH, WEST = 0, 1, 2, 3
DELTA = {NORTH: (0, 1), EAST: (1, 0), SOUTH: (0, -1), WEST: (-1, 0)}

#The raw sensor value under which the robot recognizes a wall
WALL_RAW_THRESHOLD = 300.0

#Return booleans indicating walls' existence through sensor readings
def walls_from_sensors(raw_front, raw_left, raw_right, threshold=WALL_RAW_THRESHOLD):
    return raw_front < threshold, raw_left < threshold, raw_right < threshold


class MazeMap:
    def __init__(self, cols=9, rows=4, start=(0, 0), heading=NORTH, end_weight=0.5):
        self.cols = cols
        self.rows = rows
        self.start = start
        self.pos = start
        self.heading = heading
        self.end_weight = end_weight   # tells how strongly to prefer targets near the end cell

        self.wall = {}        # (cell, direction) -> True (wall) / False (open); absent = unknown
        self.visited = set()
        self.tiles = {}       # cell -> "BLUE" / "GREEN"
        self.end_cell = None

        # Setting the walls in the outer boundary which is already known
        for c in range(cols):
            self._set_wall((c, 0), SOUTH, True)
            self._set_wall((c, rows - 1), NORTH, True)
        for r in range(rows):
            self._set_wall((0, r), WEST, True)
            self._set_wall((cols - 1, r), EAST, True)

    # ------------------------------------------------------------------
    #Identifies if a given cell is inside the bounds of the maze
    def in_bounds(self, cell):
        return 0 <= cell[0] < self.cols and 0 <= cell[1] < self.rows

    #Return the neighbouring cell for a given cell in the given direction
    def neighbor(self, cell, d):
        dx, dy = DELTA[d]
        return (cell[0] + dx, cell[1] + dy)
    
    #Sets a wall on the edge of the cell in the given direction and mirrors it on the neighbouring cell's side
    def _set_wall(self, cell, d, value):
        value = bool(value)
        self.wall[(cell, d)] = value
        nb = self.neighbor(cell, d)
        if self.in_bounds(nb):
            self.wall[(nb, (d + 2) % 4)] = value

    # -------------------------------------------------------------
    #Record the walls (relative to the robot) and the floor colour(if it is blue or green) of the current cell
    def observe(self, front, left, right, floor=None):
        h = self.heading
        self._set_wall(self.pos, h, front)
        self._set_wall(self.pos, (h - 1) % 4, left)
        self._set_wall(self.pos, (h + 1) % 4, right)
        self.visited.add(self.pos)

        if floor in ("BLUE", "GREEN"):
            self.tiles[self.pos] = floor
        #Record the end cell if found
        elif floor == "RED" and self.pos != self.start:
            # The red tile at the start belongs to the transition zone, not the end cell.
            self.end_cell = self.pos

    # -------------------------------------------------------------
    #Return the blue and green tile counts from the tiles dictionary
    def counts(self):
        blue = sum(1 for v in self.tiles.values() if v == "BLUE")
        green = sum(1 for v in self.tiles.values() if v == "GREEN")
        return blue, green
    
    #Return the majority colour or None if the color counts are equal    
    def majority(self):
        """"BLUE", "GREEN", or None if tied (or nothing seen yet)."""
        blue, green = self.counts()
        if blue > green:
            return "BLUE"
        if green > blue:
            return "GREEN"
        return None

    # ----------------------------------------------------------------
    #Using breadth first search over cells joined by known open edges(without walls)
    def _bfs(self, src):
        #Stores distance to each cell from the current cell
        dist = {src: 0}
        #Stores the path to each cell from the current cell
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

    #Construct and return the path(the order of cells to traverse) from the current cell to the target cell using parent dictionary
    @staticmethod
    def _path(parent, target):
        path = []
        cell = target
        while cell is not None:
            path.append(cell)
            cell = parent[cell]
        path.reverse()
        return path
    
    #Return the direction to move towards to go from a cell to an adjacent cell
    def _direction(self, a, b):
        for d in range(4):
            if self.neighbor(a, d) == b:
                return d
        raise ValueError(f"cells {a} and {b} are not adjacent")

    #Turn the list of cells in the path into actions which are needed to traverse through them 
    def actions_for_path(self, path):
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

    #Identifies the nearest unvisited cell that is reachable through known open edges and selects it as the next target cell
    def _pick_frontier(self):
        dist, parent = self._bfs(self.pos)
        candidates = [c for c in dist if c not in self.visited]
        if not candidates:
            return None
        
        #Once the end cell is known, targets nearer to it are preferred so the exploration tends to finish close to where the robot has to end up.
        def score(c):
            s = dist[c]
            if self.end_cell is not None:
                s += self.end_weight * (abs(c[0] - self.end_cell[0]) + abs(c[1] - self.end_cell[1]))
            return (s, dist[c], c)

        target = min(candidates, key=score)
        return self._path(parent, target)

    #
    def _path_to_end(self):
        dist, parent = self._bfs(self.pos)
        if self.end_cell in dist:
            return self._path(parent, self.end_cell)
        return None

    #Decides what to do next from the current (already observed) cell.
    #Returns status, actions couple
    def plan_next(self):
        path = self._pick_frontier()
        if path is not None:
            return "EXPLORE", self.actions_for_path(path)

        # Nothing left to explore. Going to last cell
        if self.end_cell is not None:
            return self._go_to_end()

        #End cell is not identified after traversing the whole maze(Error situation)
        return "NO_END", []

    #Returns the status,actions couple for going to the end cell
    def _go_to_end(self):
        if self.pos == self.end_cell:
            return "ARRIVED", []
        path = self._path_to_end()
        if path is None:
            return "NO_END", []
        return "GOTO_END", self.actions_for_path(path)

    # -------------------------------------------------------------
    #Updates the stored pose of the robot after it has performed an action
    def apply(self, action):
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