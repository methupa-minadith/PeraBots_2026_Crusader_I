"""
Blocking motion primitives for cell-by-cell maze driving.
"""

import math

#Create an exception SimulationEnded to be raised if the simulation is closed while a primitive is running
class SimulationEnded(Exception):
    pass

# Measurement values
# ----------------------------------------------------------------------------
WHEEL_RADIUS = 0.02      # m
AXLE_LENGTH = 0.064      # m

CELL_SIZE = 0.25         # m   wall-centre to wall-centre
CLEAR_HALF = 0.119       # m   half of the 23.8 cm clear cell width
FRONT_SENSOR_X = 0.04    # m   front sensor offset from robot origin 
SIDE_SENSOR_Y = 0.03     # m   side sensor offset from robot origin
RAW_PER_M = 2000.0       # distance sensor reading value per meter

# Raw-reading targets for a robot centred in a cell
SIDE_TARGET_RAW = (CLEAR_HALF - SIDE_SENSOR_Y) * RAW_PER_M      # ~178
FRONT_STOP_RAW = (CLEAR_HALF - FRONT_SENSOR_X) * RAW_PER_M      # ~158
WALL_RAW = 300.0         # Threshold below which a wall is identified
FRONT_USE_RAW = 400.0    # Threshold below which the front wall is trusted over odometry


# Speeds and gains (wheel speeds in rad/s)
# ----------------------------------------------------------------------------
MAX_WHEEL_SPEED = 6.0
CRUISE_WHEEL_SPEED = 5
MIN_WHEEL_SPEED = 0.8
K_APPROACH = 8.0         # Proportional gain when approaching a target position (1/s)
STOP_TOL = 0.002         # m

K_HEADING = 4.0          # Proportional gain when correcting heading direction (rad/s)
K_LATERAL = 10.0         # Proportional gain for lateral error
MAX_HEADING_OFFSET = 0.25

K_TURN = 4.0             # Proportional gain when turning in place (rad/s)
MAX_TURN_RATE = 2.5      # Maximum body rate when turning (rad/s)
MIN_TURN_WHEEL = 0.8     # Minimum wheel turning rate when turning (rad/s)
TURN_TOL = 0.01          # rad (~0.6 deg)

K_SQUARE = 18.0          # Proportional gain when squaring against a front wall (rad/s)
SQUARE_TOL_RAW = 6.0
SQUARE_MAX_DIFF_RAW = 120.0 # Error value above which squaring is neglected (possible error case)
MAX_SQUARE_CHANGE = 0.14     # rad (~8 deg): Correction value above which the squaring is neglected

# Entry: lateral PD
ENTRY_KP = 60.0
ENTRY_KD = 30.0


def clamp(v, lo, hi):
    return max(lo, min(hi, v))

# Wrap an angle to (-pi, pi]
def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class Motion:
    def __init__(self, robot, timestep, left_motor, right_motor,
                 front, right, left, right_front, left_front,
                 imu, left_encoder, right_encoder):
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

        self.phi_l = left_encoder.getValue()
        self.phi_r = right_encoder.getValue()
        self.yaw = imu.getRollPitchYaw()[2]

        self.ref_yaw = self.yaw
        self.heading_idx = 0          # 0 = NORTH, 1 = EAST, 2 = SOUTH, 3 = WEST

        self.read()

    # ------------------------------------------------------------------
    # Reading latest raw sensor values
    def read(self):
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
        self.left_motor.setVelocity(left)
        self.right_motor.setVelocity(right)

    # Update wheel encoder values, yaw value and sensor readings and check if the simulation has been ended
    def _step(self):
        if self.robot.step(self.timestep) == -1:
            raise SimulationEnded()
        self.phi_l = self.left_encoder.getValue()
        self.phi_r = self.right_encoder.getValue()
        self.yaw = self.imu.getRollPitchYaw()[2]
        self.read()

    def stop(self):
        self._set_wheels(0.0, 0.0)
        self._step()

    #Returns the wheel speed that should be used to rotate the body at the given body rate
    # Body rate -> counter-clockwise = positive 
    # Wheel speed should be added to the right wheel (and subtract from the left)
    def _body_rate_to_diff(self, body_rate):
        return body_rate * AXLE_LENGTH / (2.0 * WHEEL_RADIUS)

    #Returns the target yaw from the target heading index(related to compass directions)
    def _target_yaw(self):
        return self.ref_yaw - self.heading_idx * (math.pi / 2.0)

    # ---------------------------------------------------------------
    # Calculates the lateral error (sideway displacement of the robot from centerline)
    # left displacement -> positive
    def _lateral_error(self):
        left_wall = self.l < WALL_RAW
        right_wall = self.r < WALL_RAW
        if left_wall and right_wall:
            return (self.r - self.l) / 2.0 / RAW_PER_M
        if left_wall:
            return (SIDE_TARGET_RAW - self.l) / RAW_PER_M
        if right_wall:
            return (self.r - SIDE_TARGET_RAW) / RAW_PER_M
        return None

    # -----------------------------------------------------------------
    #Motion primitive for driving forward one cell
    def drive_cell(self, square=True):
        start = self.distance()
        target_yaw = self._target_yaw()
        max_travel = CELL_SIZE * 1.4

        while True:
            travelled = self.distance() - start
            remaining = CELL_SIZE - travelled
            # If there is a front wall in the arriving cell, 
            # front sensor value is used instead of odometry to calculate the position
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
            # Speed difference which should be applied to wheels for the given body rate
            diff = self._body_rate_to_diff(body_rate)

            self._set_wheels(wheel - diff, wheel + diff)
            self._step()

        self.stop()

        #After arriving to the new cell, square the robot to the front wall to correct its heading(If there are any errors)
        if square:
            self.square_to_front_wall()

    #Rotate the robot to a given target yaw
    def _rotate_to(self, target):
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

    #Converts the given action to an absolute heading and turns the robot to that heading
    def turn(self, action):
        if action == "L":
            self.heading_idx = (self.heading_idx - 1) % 4
        elif action == "R":
            self.heading_idx = (self.heading_idx + 1) % 4
        elif action == "B":
            self.heading_idx = (self.heading_idx + 2) % 4
        else:
            raise ValueError(action)
        self._rotate_to(self._target_yaw())

    # Make the robot square with the front wall and updates the reference yaw(to remove heading drift)
    def square_to_front_wall(self):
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

    #Handles the movement of the robot when first entering the maze
    def enter_maze(self, camera_forward_offset=0.05, heading_idx=0, north_yaw=None):
        self.heading_idx = heading_idx % 4
        #Set the target position to first cell's middle position
        advance = CELL_SIZE / 2.0 + camera_forward_offset
        start = self.distance()

        #Getting the reference yaw directly if north yaw value is given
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

        #Getting the reference yaw value after correcting the robot with PD controls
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

    # Run one action from MazeMap ('L', 'R', 'B' or 'F')
    def execute(self, action):
        if action == "F":
            self.drive_cell()
        else:
            self.turn(action)