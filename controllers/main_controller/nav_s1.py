"""
Section 1 (obstacle field) navigator:  odometry -> occupancy grid -> A* -> pure pursuit.
"""

import math
import heapq
import time
# Arena geometry (Arena.proto)
# ----------------------------------------------------------------------------
FIELD_W = 2.44
FIELD_H = 1.22
WALL_IN = 0.006                  # inner face of the 1.2 cm boundary walls is 6 mm inside the field edge
GATE_X0, GATE_X1 = 0.101, 0.339  # clear opening in the top wall
GATE_CX = 0.22                   # centre of the opening
NORTH_YAW = math.pi / 2.0        # IMU yaw when the robot points along the maze's NORTH axis
START_XY = (2.33, 0.15)          # robot origin at the start (start zone centre area)

# Robot geometry (TwoWheelRobot.proto / Arena.wbt)
# ----------------------------------------------------------------------------
WHEEL_R = 0.02
AXLE = 0.064
AXLE_X = 0.01                    #Axle midpoint is 1 cm ahead of the robot origin
RAW_PER_M = 2000.0
RAW_MAX = 1000.0

#name -> (x, y, ray angle) in the robot frame
SENSORS = {
    "f": (0.04, 0.0, 0.0),
    "r": (0.02, -0.03, -math.pi / 2),
    "rf": (0.04, -0.03, -math.pi / 4),
    "l": (0.02, 0.03, math.pi / 2),
    "lf": (0.04, 0.03, math.pi / 4),
}

ZONE = 0.25         #Width of the starting zone
RIGHT_WALL_X = FIELD_W - WALL_IN    #X coordinate of the right wall near the starting zone
BOTTOM_WALL_Y = WALL_IN             #Y coordinate of the bottom wall near the starting zone
F_AHEAD = SENSORS["f"][0] - AXLE_X      # front sensor is 0.03 m ahead of the axle

# Tuning
# ----------------------------------------------------------------------------
CRUISE_WHEEL = 5.0       #rad/s wheel speed on open ground
MAX_WHEEL = 6.0          #Hard cap of wheel speed
GATE_WHEEL = 3.0         #Wheel speed when inside the transition area 
ACC_WHEEL = 0.7          # Max wheel-speed change per step (rad/s) (Acceleration limit)

RES = 0.025              # grid resolution (m)
HARD_R = 0.06            # cells closer than this to an obstacle are forbidden
SOFT_R = 0.13            # cost penalty region
SOFT_W = 2.5             # Gain value for the soft region penalty
HIT_INC, FREE_DEC, L_MAX, L_MIN = 2.0, 0.2, 4.0, -2.0 #Values related to the occupation probability score
OCC_ON, OCC_OFF = 1.0, 0.5 #Threshold for considering a cell occupied or free
MAX_FREE_RANGE = 0.40    #Considered range of the distance sensor ray when there is no hit

LOOKAHEAD = 0.10         #Lookahead value for the pure pursuit algorithm
K_W = 3.0                #Gain from heading error to turn rate in pure pursuit
W_MAX = 2.5
TURN_IN, TURN_OUT = 0.75, 0.35 #Thresholds for toggling on an inplace turn and toggling off it 

WALL_SNAP_TOL = 0.03     
WALL_SNAP_ALPHA = 0.08

NX = int(math.ceil(FIELD_W / RES)) #Total no of grid cells in x direction
NY = int(math.ceil(FIELD_H / RES)) #Total no of grid cells in y direction
N = NX * NY


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def clamp(v, lo, hi):
    return max(lo, min(hi, v))

#Returns the grid cells within a given radius of the origin point(0,0) with the distance to origin point
def _offsets(radius):
    n = int(math.ceil(radius / RES))
    out = []
    for dy in range(-n, n + 1):
        for dx in range(-n, n + 1):
            d = math.hypot(dx, dy) * RES
            if d <= radius:
                out.append((dx, dy, d))
    return out

#Identifies the grid cells fall into the hard radius inflation area
HARD_OFFS = [(dx, dy) for dx, dy, d in _offsets(HARD_R)]
#Identifies the grid cells fall into the soft radius inflation area
SOFT_OFFS = [(dx, dy, int(100.0 * (1.0 - d / SOFT_R) ** 2)) for dx, dy, d in _offsets(SOFT_R)]
#Stores all possible 8 directions that can be used to travel between cells with the physical travel distance needed
DIRS = [(1, 0, RES), (-1, 0, RES), (0, 1, RES), (0, -1, RES),
        (1, 1, RES * 1.4142), (1, -1, RES * 1.4142), (-1, 1, RES * 1.4142), (-1, -1, RES * 1.4142)]


class ObstacleNavigator:
    def __init__(self, dt=0.016, start_xy=START_XY, cruise_wheel=CRUISE_WHEEL):
        self.dt = dt
        self.t = 0.0
        self.cruise = cruise_wheel * WHEEL_R          # m/s
        self.start_xy = start_xy

        # odometry
        self._phi = None
        self.th = 0.0
        self.ax = self.ay = 0.0                        # axle midpoint
        self.x, self.y = start_xy                      # robot origin

        # map
        #A list to store the occupation probability values of grid cells
        self.L = [0.0] * N
        #An array to store the binary occupied status of cells
        self.occ = bytearray(N)
        #An array to store the static boundary walls
        self.static = bytearray(N)
        #A list to store the cells fall into the hard radius region of some obstacle
        self.hard = [0] * N
        #A list to store the cells fall into the soft radius region of some obstacle
        self.soft = [0] * N
        self._build_static()

        # A set to store the cells just below the gate
        self.goal_set = set()
        for iy in range(NY):
            for ix in range(NX):
                cx, cy = (ix + 0.5) * RES, (iy + 0.5) * RES
                if abs(cx - GATE_CX) <= 0.045 and 1.00 <= cy <= 1.06:
                    self.goal_set.add(iy * NX + ix)
        #Centre of the goal strip in grid units
        self.goal_c = (GATE_CX / RES - 0.5, 1.025 / RES - 0.5)

        self.state = "LOCALISE"
        #Stores the current phase of the localise state (0=find x coordinate, 1=find y coordinate)
        self._loc_phase = 0
        #Stores the front sensor readings for each phase
        self._loc_samples = []
        #Stores the calculated x,y coordinates of the axle center
        self._loc_ax = None

        self.pts = []
        self.seg = 0
        self.seg_cells = []
        self._turning = False
        self._last_replan = -10.0
        self.replans = 0
        self._replan_log = []
        self.plan_fail = 0
        self._scan_acc = 0.0
        self._scan_prev = 0.0
        self._scan_t0 = 0.0
        self._after_scan_forget = False
        self._stable = 0
        self._prog_ref = (self.x, self.y, 0.0)
        self._prog_t = 0.0
        self._stuck_count = 0
        self._last_cmd = (0.0, 0.0)
        self.d = {k: 1.0 for k in SENSORS}
        self.last_plan_ms = 0.0

    # ------------------------------------------------------------------ map

    #Identifies the grid cell coordinates from the given coordinates
    def _cell(self, x, y):
        return int(x / RES), int(y / RES)

    #Identifies the cells  belong to boundary walls 
    def _build_static(self):
        rects = [(-0.006, 0.006, -0.01, FIELD_H),                 # left
                 (FIELD_W - 0.006, FIELD_W + 0.006, -0.01, FIELD_H),  # right
                 (-0.01, FIELD_W, -0.006, 0.006),                    # bottom
                 (-0.006, GATE_X0, FIELD_H - 0.006, FIELD_H + 0.006),    # top left
                 (GATE_X1, FIELD_W + 0.006, FIELD_H - 0.006, FIELD_H + 0.006)]  # top right
        eps = 0.004
        for iy in range(NY):
            for ix in range(NX):
                x0, x1, y0, y1 = ix * RES, (ix + 1) * RES, iy * RES, (iy + 1) * RES
                for rx0, rx1, ry0, ry1 in rects:
                    if min(x1, rx1) - max(x0, rx0) > eps and min(y1, ry1) - max(y0, ry0) > eps:
                        i = iy * NX + ix
                        self.static[i] = 1
                        self.L[i] = L_MAX
                        break
        for i in range(N):
            if self.static[i]:
                self._set_occ(i, True)

    #Set the occupation status of a given cell and generate the hard and soft radii inflation areas around it
    def _set_occ(self, i, val):
        self.occ[i] = 1 if val else 0
        ix, iy = i % NX, i // NX
        sgn = 1 if val else -1
        hard, soft = self.hard, self.soft
        for dx, dy in HARD_OFFS:
            x, y = ix + dx, iy + dy
            if 0 <= x < NX and 0 <= y < NY:
                hard[y * NX + x] += sgn
        for dx, dy, w in SOFT_OFFS:
            x, y = ix + dx, iy + dy
            if 0 <= x < NX and 0 <= y < NY:
                soft[y * NX + x] += sgn * w

    #Wipe away everything learned about obstacles (keeps the boundary walls).
    def forget(self):
        for i in range(N):
            if self.occ[i] and not self.static[i]:
                self._set_occ(i, False)
            if not self.static[i]:
                self.L[i] = 0.0

    #Updates the occupancy map according to 5 distance sensor readings
    def _map_update(self, raws):
        c, s = math.cos(self.th), math.sin(self.th)
        L, occ, static = self.L, self.occ, self.static
        step = RES * 0.5
        for name, raw in raws:
            sx, sy, a = SENSORS[name]
            wx = self.x + c * sx - s * sy
            wy = self.y + s * sx + c * sy
            ang = self.th + a
            ux, uy = math.cos(ang), math.sin(ang)
            hit = raw < RAW_MAX - 5.0
            d = raw / RAW_PER_M if hit else MAX_FREE_RANGE
            n = int(d / step)
            last = -1
            for k in range(n + 1):
                tt = k * step
                if hit and tt > d - RES * 0.6:
                    break
                ix, iy = int((wx + ux * tt) / RES), int((wy + uy * tt) / RES)
                if not (0 <= ix < NX and 0 <= iy < NY):
                    break
                i = iy * NX + ix
                if i == last or static[i]:
                    last = i
                    continue
                last = i
                v = L[i] - FREE_DEC
                L[i] = v if v > L_MIN else L_MIN
                if occ[i] and L[i] < OCC_OFF:
                    self._set_occ(i, False)
            if hit and d > 0.012:
                ix, iy = int((wx + ux * d) / RES), int((wy + uy * d) / RES)
                if 0 <= ix < NX and 0 <= iy < NY:
                    i = iy * NX + ix
                    if not static[i]:
                        v = L[i] + HIT_INC
                        L[i] = v if v < L_MAX else L_MAX
                        if not occ[i] and L[i] >= OCC_ON:
                            self._set_occ(i, True)

    # ------------------------------------------------------------- odometry
    #The function related to 'localise' state
    #Find the exact x,y global coordinates of the axle center
    def _step_localise(self):
        target = 0.0 if self._loc_phase == 0 else -math.pi / 2.0   # face +x(right wall), then -y(bottom wall)
        e = wrap(target - self.th)
        if abs(e) > 0.04:
            self._loc_samples = []
            return 0.0, math.copysign(max(0.6, min(2.0, 3.0 * abs(e))), e)
        self._loc_samples.append(self.d["f"])
        if len(self._loc_samples) < 12:
            return 0.0, 0.0
        t = sorted(self._loc_samples)[6]
        self._loc_samples = []
        hit = t < RAW_MAX / RAW_PER_M - 0.01
        if self._loc_phase == 0:
            ax = RIGHT_WALL_X - (F_AHEAD + t) * math.cos(self.th)
            ok = hit and FIELD_W - ZONE - 0.03 <= ax <= RIGHT_WALL_X
            self._loc_ax = ax if ok else self.ax          #fall back to the old estimate
            self._loc_phase = 1
            return 0.0, 0.0
        ay = BOTTOM_WALL_Y - (F_AHEAD + t) * math.sin(self.th)
        ok = hit and BOTTOM_WALL_Y <= ay <= ZONE + 0.03
        if ok:
            self.ay = ay
        self.ax = self._loc_ax
        self.x = self.ax - AXLE_X * math.cos(self.th)
        self.y = self.ay - AXLE_X * math.sin(self.th)
        self._prog_ref = (self.x, self.y, self.th)
        self._prog_t = self.t
        self.state = "PLAN"
        return 0.0, 0.0

    #Updates the x,y coordinates and heading of the robot
    def _odometry(self, phi_l, phi_r, yaw):
        if self._phi is None:
            self._phi = (phi_l, phi_r)
            self.th = yaw
            self.ax = self.x + AXLE_X * math.cos(yaw)
            self.ay = self.y + AXLE_X * math.sin(yaw)
            return
        dl, dr = phi_l - self._phi[0], phi_r - self._phi[1]
        self._phi = (phi_l, phi_r)
        ds = WHEEL_R * (dl + dr) / 2.0
        mid = self.th + wrap(yaw - self.th) / 2.0
        self.ax += ds * math.cos(mid)
        self.ay += ds * math.sin(mid)
        self.th = yaw
        self.x = self.ax - AXLE_X * math.cos(yaw)
        self.y = self.ay - AXLE_X * math.sin(yaw)

    #Nudge the position estimate when a sensor ray hits a boundary wall almost
    #head-on and the range agrees with the wall position to within 3 cm.
    def _wall_correct(self, raws):
        c, s = math.cos(self.th), math.sin(self.th)
        for name, raw in raws:
            if raw >= RAW_MAX - 5.0 or raw < 25.0:
                continue
            sx, sy, a = SENSORS[name]
            wx = self.x + c * sx - s * sy
            wy = self.y + s * sx + c * sy
            ang = self.th + a
            ux, uy = math.cos(ang), math.sin(ang)
            t = raw / RAW_PER_M
            hx, hy = wx + ux * t, wy + uy * t
            if abs(ux) > 0.94 and 0.03 < hy < FIELD_H - 0.03:
                X = WALL_IN if ux < 0 else FIELD_W - WALL_IN
                e = (X - t * ux) - wx
                if abs(e) < WALL_SNAP_TOL:
                    self.ax += WALL_SNAP_ALPHA * e
            if abs(uy) > 0.94:
                ok = 0.03 < hx < FIELD_W - 0.03
                if uy > 0:
                    ok = ok and (hx < GATE_X0 - 0.01 or hx > GATE_X1 + 0.01)
                if ok:
                    Y = WALL_IN if uy < 0 else FIELD_H - WALL_IN
                    e = (Y - t * uy) - wy
                    if abs(e) < WALL_SNAP_TOL:
                        self.ay += WALL_SNAP_ALPHA * e
        self.x = self.ax - AXLE_X * math.cos(self.th)
        self.y = self.ay - AXLE_X * math.sin(self.th)

    # -------------------------------------------------------------- planning
    #Identifies if a given grid cell is blocked according to the strictness
    def _blocked(self, i, strict, sx, sy):
        if strict:
            if self.hard[i]:
                ix, iy = i % NX, i // NX
                return bool(self.occ[i]) or abs(ix - sx) > 3 or abs(iy - sy) > 3
            return False
        return bool(self.occ[i])

    #A* path finding algorithm
    def _astar(self, strict):
        sx, sy = self._cell(self.x, self.y)
        sx, sy = clamp(sx, 0, NX - 1), clamp(sy, 0, NY - 1)
        sidx = sy * NX + sx
        gcx, gcy = self.goal_c
        hard, occ, soft = self.hard, self.occ, self.soft
        goal = self.goal_set
        INF = 1e18
        g = [INF] * N
        par = [-1] * N
        closed = bytearray(N)
        g[sidx] = 0.0
        heap = [(0.0, sidx)]
        found = -1
        while heap:
            _, c = heapq.heappop(heap)
            if closed[c]:
                continue
            closed[c] = 1
            if c in goal:
                found = c
                break
            cx, cy = c % NX, c // NX
            gc = g[c]
            for dx, dy, sc in DIRS:
                nx, ny = cx + dx, cy + dy
                if nx < 0 or ny < 0 or nx >= NX or ny >= NY:
                    continue
                n = ny * NX + nx
                if closed[n]:
                    continue
                if strict:
                    if hard[n] and (occ[n] or abs(nx - sx) > 3 or abs(ny - sy) > 3):
                        continue
                elif occ[n]:
                    continue
                if dx and dy and (occ[cy * NX + nx] or occ[ny * NX + cx]):
                    continue
                ng = gc + sc * (1.0 + SOFT_W * soft[n] * 0.01)
                if ng < g[n]:
                    g[n] = ng
                    par[n] = c
                    heapq.heappush(heap, (ng + RES * math.hypot(nx - gcx, ny - gcy), n))
        if found < 0:
            return None
        cells = []
        c = found
        while c != -1:
            cells.append(c)
            c = par[c]
        cells.reverse()
        return cells

    #Returns the grid cells in the straight line between the given two points
    @staticmethod
    def _line(a, b):
        x0, y0, x1, y1 = a % NX, a // NX, b % NX, b // NX
        dx, dy = abs(x1 - x0), abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy
        out = []
        while True:
            out.append(y0 * NX + x0)
            if x0 == x1 and y0 == y1:
                break
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x0 += sx
            if e2 < dx:
                err += dx
                y0 += sy
        return out

    #Modify the path found by A* to include as many long straight segments as possible
    def _smooth(self, cells, strict):
        sx, sy = self._cell(self.x, self.y)
        out = [cells[0]]
        i = 0
        n = len(cells)
        while i < n - 1:
            best = i + 1
            maxsoft = max(self.soft[cells[i]], self.soft[cells[i + 1]])
            j = i + 2
            while j < n:
                maxsoft = max(maxsoft, self.soft[cells[j - 1]], self.soft[cells[j]])
                line = self._line(cells[i], cells[j])
                ok = True
                lim = max(20, maxsoft)
                for c in line:
                    if self._blocked(c, strict, sx, sy) or self.soft[c] > lim:
                        ok = False
                        break
                if not ok:
                    break
                best = j
                j += 1
            out.append(cells[best])
            i = best
        return out

    #Calculates the smoothed path using A* and smooth functions and straight segments between waypoints
    def _replan(self):
        t0 = time.perf_counter()
        cells = None
        for strict in (True, False):
            cells = self._astar(strict)
            if cells:
                break
        self.last_plan_ms = (time.perf_counter() - t0) * 1000.0
        self._last_replan = self.t
        self.replans += 1
        self._replan_log = [x for x in self._replan_log if self.t - x < 5.0] + [self.t]
        if not cells:
            self.pts, self.seg_cells = [], []
            return False
        wp = self._smooth(cells, strict)
        pts = [(self.x, self.y)]
        for c in wp[1:]:
            pts.append(((c % NX + 0.5) * RES, (c // NX + 0.5) * RES))
        if len(pts) < 2:
            pts.append(pts[0])
        self.pts = pts
        self.seg = 0
        self.seg_cells = []
        for a, b in zip(wp, wp[1:]):
            self.seg_cells.append(self._line(a, b))
        return True

    #Identifies if there is a blocked cell in the current or upcoming path section
    def _path_blocked(self):
        sx, sy = self._cell(self.x, self.y)
        for k in range(max(0, self.seg - 1), len(self.seg_cells)):
            for c in self.seg_cells[k]:
                if self.occ[c]:
                    return True
                if self.hard[c] and (abs(c % NX - sx) > 3 or abs(c // NX - sy) > 3):
                    return True
        return False

    # ------------------------------------------------------------- following
    #Picks the lookahead target for the pure pursuit path tracking algorithm
    def _lookahead(self):
        pts = self.pts
        px, py = self.x, self.y
        while self.seg < len(pts) - 2:
            ax, ay = pts[self.seg]
            bx, by = pts[self.seg + 1]
            vx, vy = bx - ax, by - ay
            ll = vx * vx + vy * vy
            tproj = ((px - ax) * vx + (py - ay) * vy) / ll if ll > 1e-9 else 1.0
            if tproj >= 1.0 or math.hypot(bx - px, by - py) < LOOKAHEAD * 0.6:
                self.seg += 1
            else:
                break
        ax, ay = pts[self.seg]
        bx, by = pts[self.seg + 1]
        vx, vy = bx - ax, by - ay
        ll = vx * vx + vy * vy
        tproj = clamp(((px - ax) * vx + (py - ay) * vy) / ll, 0.0, 1.0) if ll > 1e-9 else 1.0
        x, y = ax + vx * tproj, ay + vy * tproj
        remaining = LOOKAHEAD
        i = self.seg
        while True:
            bx, by = pts[i + 1]
            d = math.hypot(bx - x, by - y)
            if d >= remaining:
                if d < 1e-9:
                    return bx, by
                f = remaining / d
                return x + (bx - x) * f, y + (by - y) * f
            remaining -= d
            x, y = bx, by
            i += 1
            if i + 1 >= len(pts):
                return pts[-1]

    #Convert the linear and angular velocities to relevant wheel angular velocities
    #and applies a proportional clamping whenever a velocity passes the maximum velocity
    def _drive(self, v, w):
        wl = (v - w * AXLE / 2.0) / WHEEL_R
        wr = (v + w * AXLE / 2.0) / WHEEL_R
        m = max(abs(wl), abs(wr))
        if m > MAX_WHEEL:
            wl, wr = wl * MAX_WHEEL / m, wr * MAX_WHEEL / m
        return wl, wr
    
    #Applies a reactive safety layer on top of the planner with proportional braking and emergency evasion 
    def _safety(self, v, w):
        d = self.d
        df, dlf, drf, dl, dr = d["f"], d["lf"], d["rf"], d["l"], d["r"]
        if v > 0.0:
            v = min(v, 0.03 + 2.5 * max(0.0, df - 0.04))
            clear = min(0.707 * dlf, 0.707 * drf, dl, dr)
            v = min(v, 0.03 + 1.2 * max(0.0, clear - 0.01))
        if df < 0.045 and v > 0.0:
            v = 0.0
            w = 1.5 if dlf > drf else -1.5
        else:
            if dlf < 0.08:
                w -= 8.0 * (0.08 - dlf)
            if drf < 0.08:
                w += 8.0 * (0.08 - drf)
            if dl < 0.055:
                w -= 6.0 * (0.055 - dl) + (20.0 * (0.04 - dl) if dl < 0.04 else 0.0)
            if dr < 0.055:
                w += 6.0 * (0.055 - dr) + (20.0 * (0.04 - dr) if dr < 0.04 else 0.0)
        return v, w

    #Identifies if the robot has reached the region just below transition gate
    def _in_goal_box(self):
        return abs(self.x - GATE_CX) < 0.06 and 0.99 < self.y < 1.12

    # ----------------------------------------------------------- state steps
    #The function related to 'follow' state
    #Make the robot follow the planned path (Implements the pure pursuit path tracking algorithm)
    def _step_follow(self):
        if self._in_goal_box():
            self.state, self._stable = "ALIGN", 0
            return 0.0, 0.0
        rc = self._cell(self.x, self.y)
        in_zone = (0 <= rc[0] < NX and 0 <= rc[1] < NY and self.hard[rc[1] * NX + rc[0]] > 0
                   and self.t - self._last_replan > 0.5)
        if not self.pts or in_zone or self._path_blocked():
            if len(self._replan_log) >= 12:                      # dithering
                self._start_scan(forget=False)
                return 0.0, 0.0
            if self.t - self._last_replan > 0.15 or not self.pts:
                if not self._replan():
                    self.plan_fail += 1
                    self._start_scan(forget=self.plan_fail >= 2)
                    return 0.0, 0.0
                self.plan_fail = 0
        # progress watchdog
        rx, ry, rth = self._prog_ref
        if math.hypot(self.x - rx, self.y - ry) > 0.05 or abs(wrap(self.th - rth)) > 0.5:
            self._prog_ref = (self.x, self.y, self.th)
            self._prog_t = self.t
        elif self.t - self._prog_t > 4.0:
            self._stuck_count += 1
            self._prog_t = self.t
            self._start_scan(forget=self._stuck_count % 2 == 0)
            return 0.0, 0.0
        tx, ty = self._lookahead()
        e = wrap(math.atan2(ty - self.y, tx - self.x) - self.th)
        if self._turning:
            if abs(e) < TURN_OUT:
                self._turning = False
        elif abs(e) > TURN_IN:
            self._turning = True
        if self._turning:
            v = 0.0
            w = math.copysign(max(0.8, min(W_MAX, K_W * abs(e))), e)
            d = self.d
            if min(d["l"], d["r"], 0.707 * d["lf"], 0.707 * d["rf"]) < 0.05 and d["f"] > 0.08:
                v = 0.025          # too tight to spin on the spot: creep while turning
        else:
            v = self.cruise * max(0.0, math.cos(e)) ** 2
            v = max(v, 0.02)
            w = clamp(K_W * e, -W_MAX, W_MAX)
        return self._safety(v, w)

    #Initializes a scan
    def _start_scan(self, forget):
        self.state = "SCAN"
        self._scan_acc = 0.0
        self._scan_prev = self.th
        self._scan_t0 = self.t
        self._after_scan_forget = forget
        if forget:
            self.forget()

    #The function related to 'scan' state
    #Make the robot rotate a full 360 degree circle in place (to update the occupancy map)
    def _step_scan(self):
        self._scan_acc += abs(wrap(self.th - self._scan_prev))
        self._scan_prev = self.th
        if self._scan_acc >= 2.0 * math.pi or self.t - self._scan_t0 > 7.0:
            self.state = "PLAN"
            self.pts = []
            self._prog_ref = (self.x, self.y, self.th)
            self._prog_t = self.t
            return 0.0, 0.0
        return 0.0, 1.6

    #The function related to 'align' state
    #Align the robot so that its heading points perfectly to the north of the maze
    def _step_align(self):
        e = wrap(NORTH_YAW - self.th)
        if abs(e) < 0.04:
            self._stable += 1
            if self._stable >= 3:
                self.state = "GATE"
            return 0.0, 0.0
        self._stable = 0
        return 0.0, math.copysign(max(0.6, min(2.0, 3.0 * abs(e))), e)

    #The function related to 'gate' state
    #Manages the traversal of the robot through the transition area (Maintaining north yaw while fixing lateral errors)
    def _step_gate(self):
        d = self.d
        lat = None                                   # +ve = displaced east (+x)
        raw_sum = (d["l"] + d["r"]) * RAW_PER_M
        if 300.0 < raw_sum < 420.0:                  # both gap/chamber walls visible
            lat = -(d["r"] - d["l"]) / 2.0
        if lat is None:
            lat = self.x - GATE_CX
        target = NORTH_YAW + clamp(4.0 * lat, -0.25, 0.25)
        w = clamp(4.0 * wrap(target - self.th), -1.5, 1.5)
        v = GATE_WHEEL * WHEEL_R
        if d["f"] < 0.045:
            v = 0.0
        return v, w

    # ----------------------------------------------------------------- API
    #Works as a condition to trigger the camera floor identification in main_controller(in maze_entrance_detected func.)
    def near_gate(self):
        return self.y > 1.0 and abs(self.x - GATE_CX) < 0.15

    #Works as a fallback condition to identify the maze entrance
    def gate_passed(self):
        return self.y > 1.34

    #The master heartbeat function
    def update(self, f, r, rf, l, lf, phi_l, phi_r, yaw):
        if any(math.isnan(v) for v in (phi_l, phi_r, yaw)):
            return 0.0, 0.0
        self.t += self.dt
        self._odometry(phi_l, phi_r, yaw)
        raws = (("f", f), ("r", r), ("rf", rf), ("l", l), ("lf", lf))
        if self.state != "LOCALISE":
            self._wall_correct(raws)
            self._map_update(raws)
        for k, raw in raws:
            self.d[k] = raw / RAW_PER_M
            
        if self.state == "LOCALISE":
            v, w = self._step_localise()
        elif self.state == "PLAN":
            if self._replan():
                self.state = "FOLLOW"
                self._prog_ref = (self.x, self.y, self.th)
                self._prog_t = self.t
            else:
                self.plan_fail += 1
                self._start_scan(forget=self.plan_fail >= 2)
            v, w = 0.0, 0.0
        elif self.state == "FOLLOW":
            v, w = self._step_follow()
        elif self.state == "SCAN":
            v, w = self._step_scan()
        elif self.state == "ALIGN":
            v, w = self._step_align()
        elif self.state == "GATE":
            v, w = self._step_gate()
        else:
            v, w = 0.0, 0.0

        wl, wr = self._drive(v, w)
        pl, pr = self._last_cmd
        wl = clamp(wl, pl - ACC_WHEEL, pl + ACC_WHEEL)
        wr = clamp(wr, pr - ACC_WHEEL, pr + ACC_WHEEL)
        self._last_cmd = (wl, wr)
        return wl, wr