"""
motion.py  --  place this file inside controllers/main_controller/

Blocking motion primitives for cell-by-cell maze driving.  Each primitive runs
its own robot.step() loop and returns when the move is finished, so the maze
logic can simply do:

    for a in actions:          # "L", "R", "B", "F" from MazeMap.plan_next()
        motion.execute(a)
        maze.apply(a)

If the simulation is closed while a primitive is running, SimulationEnded is
raised; catch it in the main controller and exit.

Sensing used
------------
* Distance sensors: front, left, right (centring and stopping), front-diagonals
  (squaring the robot against a wall in front of it).
* Heading: an InertialUnit if you pass one in, otherwise dead-reckoning from the
  wheel speeds.
* Distance: wheel encoders (PositionSensor) if you pass them in, otherwise the
  commanded wheel speeds are integrated.  In the simulator that is accurate
  unless the robot is blocked; on the physical robot use real encoders.

TODO before use: set WHEEL_RADIUS and AXLE_LENGTH from TwoWheelRobot.proto.
"""

import math


class SimulationEnded(Exception):
    pass


# ----------------------------------------------------------------------------
# Geometry -- READ WHEEL_RADIUS AND AXLE_LENGTH FROM TwoWheelRobot.proto
# ----------------------------------------------------------------------------
WHEEL_RADIUS = 0.02      # m   (placeholder)
AXLE_LENGTH = 0.064       # m   distance between the two wheel centres (placeholder)

CELL_SIZE = 0.25         # m   wall-centre to wall-centre
CLEAR_HALF = 0.119       # m   half of the 23.8 cm clear cell width
FRONT_SENSOR_X = 0.04    # m   front sensor is 4 cm ahead of the robot origin (Arena.wbt)
SIDE_SENSOR_Y = 0.03     # m   side sensors are 3 cm either side of the origin (Arena.wbt)
RAW_PER_M = 2000.0       # lookup table: 0.5 m -> 1000

# Raw-reading targets for a robot centred in a cell
SIDE_TARGET_RAW = (CLEAR_HALF - SIDE_SENSOR_Y) * RAW_PER_M      # ~178
FRONT_STOP_RAW = (CLEAR_HALF - FRONT_SENSOR_X) * RAW_PER_M      # ~158
WALL_RAW = 300.0         # below this a side sensor "sees a wall"
FRONT_USE_RAW = 400.0    # below this the front wall is trusted over odometry

# ----------------------------------------------------------------------------
# Speeds and gains (wheel speeds in rad/s; your MAX_SPEED is 6.0)
# ----------------------------------------------------------------------------
MAX_WHEEL_SPEED = 6.0
CRUISE_WHEEL_SPEED = 4.0
MIN_WHEEL_SPEED = 0.8
K_APPROACH = 8.0         # 1/s : speed = K * remaining distance
STOP_TOL = 0.002         # m   stop within 2 mm of the target

K_HEADING = 4.0          # (rad/s) per rad of heading error while driving
K_LATERAL = 10.0         # rad of heading offset per metre of lateral error
MAX_HEADING_OFFSET = 0.25

K_TURN = 4.0             # (rad/s) per rad while turning
MAX_TURN_RATE = 2.5      # rad/s body rate
MIN_TURN_WHEEL = 0.8     # rad/s wheel speed floor so the turn always finishes
TURN_TOL = 0.01          # rad (~0.6 deg)

K_SQUARE = 18.0          # (rad/s) per metre of rf-lf difference
SQUARE_TOL_RAW = 6.0
SQUARE_MAX_DIFF_RAW = 120.0
MAX_SQUARE_CHANGE = 0.14     # rad (~8 deg): larger corrections are rejected

# Entry: lateral PD only (heading is not known yet)
ENTRY_KP = 60.0
ENTRY_KD = 30.0


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def wrap(a):
    """Wrap an angle to (-pi, pi]."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class Motion:
    def __init__(self, robot, timestep, left_motor, right_motor,
                 front, right, left, right_front, left_front,
                 imu=None, left_encoder=None, right_encoder=None):
        self.robot = robot
        self.timestep = timestep
        self.dt = timestep / 1000.0
        self.left_motor = left_motor
        self.right_motor = right_motor
        self.s_f, self.s_r, self.s_l = front, right, left
        self.s_rf, self.s_lf = right_front, left_front
        self.imu = imu
        self.left_encoder = left_encoder
        self.right_encoder = right_encoder

        self._cmd_l = 0.0
        self._cmd_r = 0.0
        self.phi_l = 0.0 if left_encoder is None else left_encoder.getValue()
        self.phi_r = 0.0 if right_encoder is None else right_encoder.getValue()
        self.yaw = imu.getRollPitchYaw()[2] if imu is not None else 0.0

        # heading reference: target yaw for heading index h is ref_yaw - h*pi/2
        self.ref_yaw = self.yaw
        self.heading_idx = 0          # 0 = NORTH, 1 = EAST, 2 = SOUTH, 3 = WEST

        self.read()

    # ------------------------------------------------------------------ basics
    def read(self):
        """Latest raw sensor values (they refresh every robot.step)."""
        self.f = self.s_f.getValue()
        self.r = self.s_r.getValue()
        self.l = self.s_l.getValue()
        self.rf = self.s_rf.getValue()
        self.lf = self.s_lf.getValue()

    def distance(self):
        return WHEEL_RADIUS * (self.phi_l + self.phi_r) / 2.0

    def _set_wheels(self, left, right):
        left = clamp(left, -MAX_WHEEL_SPEED, MAX_WHEEL_SPEED)
        right = clamp(right, -MAX_WHEEL_SPEED, MAX_WHEEL_SPEED)
        self._cmd_l, self._cmd_r = left, right
        self.left_motor.setVelocity(left)
        self.right_motor.setVelocity(right)

    def _step(self):
        if self.robot.step(self.timestep) == -1:
            raise SimulationEnded()
        old_l, old_r = self.phi_l, self.phi_r
        if self.left_encoder is not None and self.right_encoder is not None:
            self.phi_l = self.left_encoder.getValue()
            self.phi_r = self.right_encoder.getValue()
        else:
            self.phi_l += self._cmd_l * self.dt
            self.phi_r += self._cmd_r * self.dt
        if self.imu is not None:
            self.yaw = self.imu.getRollPitchYaw()[2]
        else:
            self.yaw += WHEEL_RADIUS * ((self.phi_r - old_r) - (self.phi_l - old_l)) / AXLE_LENGTH
        self.read()

    def stop(self):
        self._set_wheels(0.0, 0.0)
        self._step()

    def _body_rate_to_diff(self, body_rate):
        """Wheel speed to add to the right wheel (and subtract from the left)
        to rotate the body at `body_rate` rad/s (positive = counter-clockwise)."""
        return body_rate * AXLE_LENGTH / (2.0 * WHEEL_RADIUS)

    def _target_yaw(self):
        return self.ref_yaw - self.heading_idx * (math.pi / 2.0)

    # --------------------------------------------------------------- lateral error
    def _lateral_error(self):
        """Metres the robot is displaced to the LEFT of the corridor centre
        (negative = displaced right), or None if no side wall is visible."""
        left_wall = self.l < WALL_RAW
        right_wall = self.r < WALL_RAW
        if left_wall and right_wall:
            return (self.r - self.l) / 2.0 / RAW_PER_M
        if left_wall:
            return (SIDE_TARGET_RAW - self.l) / RAW_PER_M
        if right_wall:
            return (self.r - SIDE_TARGET_RAW) / RAW_PER_M
        return None

    # ----------------------------------------------------------------- primitives
    def drive_cell(self, square=True):
        """Drive forward one cell, staying centred between the walls.

        The distance comes from odometry, except that once the wall at the far
        end of the target cell is in range the front sensor is used instead, so
        errors do not build up from cell to cell."""
        start = self.distance()
        target_yaw = self._target_yaw()
        max_travel = CELL_SIZE * 1.4

        while True:
            travelled = self.distance() - start
            remaining = CELL_SIZE - travelled
            if self.f < FRONT_USE_RAW:
                remaining = (self.f - FRONT_STOP_RAW) / RAW_PER_M
            if remaining <= STOP_TOL or travelled > max_travel:
                break

            wheel = clamp(K_APPROACH * remaining / WHEEL_RADIUS,
                          MIN_WHEEL_SPEED, CRUISE_WHEEL_SPEED)

            offset = 0.0
            lat = self._lateral_error()
            if lat is not None:
                offset = clamp(-K_LATERAL * lat, -MAX_HEADING_OFFSET, MAX_HEADING_OFFSET)
            body_rate = K_HEADING * wrap(target_yaw + offset - self.yaw)
            diff = self._body_rate_to_diff(body_rate)

            self._set_wheels(wheel - diff, wheel + diff)
            self._step()

        self.stop()
        if square:
            self.square_to_front_wall()

    def _rotate_to(self, target):
        """Rotate in place until the yaw equals `target` (absolute, radians)."""
        settled = 0
        for _ in range(int(8.0 / self.dt)):          # 8 s safety limit
            err = wrap(target - self.yaw)
            if abs(err) < TURN_TOL:
                settled += 1
                if settled >= 3:
                    break
            else:
                settled = 0
            body_rate = clamp(K_TURN * err, -MAX_TURN_RATE, MAX_TURN_RATE)
            diff = self._body_rate_to_diff(body_rate)
            if abs(diff) < MIN_TURN_WHEEL:
                diff = math.copysign(MIN_TURN_WHEEL, diff if diff != 0 else 1.0)
            self._set_wheels(-diff, diff)
            self._step()
        self.stop()

    def turn(self, action):
        """Turn 'L' (90 left), 'R' (90 right) or 'B' (180) to an absolute heading."""
        if action == "L":
            self.heading_idx = (self.heading_idx - 1) % 4
        elif action == "R":
            self.heading_idx = (self.heading_idx + 1) % 4
        elif action == "B":
            self.heading_idx = (self.heading_idx + 2) % 4
        else:
            raise ValueError(action)
        self._rotate_to(self._target_yaw())

    def square_to_front_wall(self):
        """If a flat wall is directly ahead, rotate until both front-diagonal
        sensors read the same.  That means the robot is square to the wall, so
        the current yaw becomes the new reference (this removes heading drift).

        The diagonal rays only clear the side walls by about 1 cm, so this is
        only trusted when the robot is laterally centred between two walls, and
        it is abandoned (heading restored) if it would change the reference by
        more than ~8 degrees.  Returns True if it squared up."""
        centred = (self.l < WALL_RAW and self.r < WALL_RAW
                   and abs(self.l - self.r) < 30.0)
        if not (centred and self.f < 250.0 and self.rf < 450.0 and self.lf < 450.0
                and abs(self.rf - self.lf) < SQUARE_MAX_DIFF_RAW):
            return False
        yaw_before = self.yaw
        settled = 0
        aborted = False
        for _ in range(int(3.0 / self.dt)):
            if abs(wrap(self.yaw - yaw_before)) > MAX_SQUARE_CHANGE:
                aborted = True
                break
            diff_raw = self.rf - self.lf
            if abs(diff_raw) < SQUARE_TOL_RAW:
                settled += 1
                if settled >= 3:
                    break
            else:
                settled = 0
            # rf < lf  ->  robot is rotated counter-clockwise  ->  rotate clockwise
            body_rate = clamp(K_SQUARE * diff_raw / RAW_PER_M, -1.0, 1.0)
            diff = self._body_rate_to_diff(body_rate)
            if abs(diff) < 0.3:
                diff = math.copysign(0.3, diff if diff != 0 else 1.0)
            self._set_wheels(-diff, diff)
            self._step()
        self.stop()
        new_ref = self.yaw + self.heading_idx * (math.pi / 2.0)
        if aborted or abs(wrap(new_ref - self.ref_yaw)) > MAX_SQUARE_CHANGE:
            self._rotate_to(self._target_yaw())      # put the heading back
            return False
        self.ref_yaw = new_ref
        return True

    def enter_maze(self, camera_forward_offset=0.05, heading_idx=0, north_yaw=None):
        """Call right after the camera first sees the dark maze floor.

        Drives forward (centring on the side walls) until the robot centre is
        in the middle of the first cell, then fixes the heading reference.

        north_yaw: the InertialUnit yaw (radians) at which the robot points
            along the maze's NORTH axis (the entrance corridor direction).  The
            arena is the same locked node in the evaluation, so you can read this
            once from the simulator.  If given (needs an InertialUnit) the robot
            first rotates to that heading, which makes the reference exact.
            If None, the reference is whatever heading the robot has after
            driving along the entrance walls (slightly less accurate).

        The distance assumes the maze floor starts at the cell boundary and the
        camera is `camera_forward_offset` ahead of the robot centre -- check this
        in the simulator and adjust."""
        self.heading_idx = heading_idx % 4
        advance = CELL_SIZE / 2.0 - camera_forward_offset
        start = self.distance()

        if north_yaw is not None:
            self.ref_yaw = north_yaw + self.heading_idx * (math.pi / 2.0)
            self._rotate_to(self._target_yaw())
            target_yaw = self._target_yaw()
            while self.distance() - start < advance:
                offset = 0.0
                lat = self._lateral_error()
                if lat is not None:
                    offset = clamp(-K_LATERAL * lat, -MAX_HEADING_OFFSET, MAX_HEADING_OFFSET)
                diff = self._body_rate_to_diff(K_HEADING * wrap(target_yaw + offset - self.yaw))
                self._set_wheels(2.5 - diff, 2.5 + diff)
                self._step()
            self.stop()
            return

        prev_lat = None
        while self.distance() - start < advance:
            lat = self._lateral_error()
            body_rate = 0.0
            if lat is not None:
                rate = 0.0 if prev_lat is None else (lat - prev_lat) / self.dt
                body_rate = clamp(-(ENTRY_KP * lat + ENTRY_KD * rate), -1.5, 1.5)
            prev_lat = lat
            diff = self._body_rate_to_diff(body_rate)
            self._set_wheels(2.5 - diff, 2.5 + diff)
            self._step()
        self.stop()
        self.ref_yaw = self.yaw + self.heading_idx * (math.pi / 2.0)
        self.square_to_front_wall()

    def execute(self, action):
        """Run one action from MazeMap: 'L', 'R', 'B' or 'F'."""
        if action == "F":
            self.drive_cell()
        else:
            self.turn(action)