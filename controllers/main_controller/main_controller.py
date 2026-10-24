"""
main_controller.py


"""

from controller import Robot
from maze_map import MazeMap, walls_from_sensors
from motion import Motion, SimulationEnded



robot = Robot()
timestep = int(robot.getBasicTimeStep())

# --- Define FSM States ---
STATE_OBSTACLE_AVOIDANCE = 0
STATE_MAZE_EXPLORE = 1
STATE_END_CELL = 2

# Set initial state
current_state = STATE_OBSTACLE_AVOIDANCE

left_motor = robot.getDevice('left_wheel_motor')
right_motor = robot.getDevice('right_wheel_motor')

left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))

left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)

f_dist_sensor = robot.getDevice("distance_sensor_1")
r_dist_sensor = robot.getDevice("distance_sensor_2")
rf_dist_sensor = robot.getDevice("distance_sensor_3")
l_dist_sensor = robot.getDevice("distance_sensor_4")
lf_dist_sensor = robot.getDevice("distance_sensor_5")

f_dist_sensor.enable(timestep)
r_dist_sensor.enable(timestep)
rf_dist_sensor.enable(timestep)
l_dist_sensor.enable(timestep)
lf_dist_sensor.enable(timestep)

camera = robot.getDevice("camera")
camera.enable(timestep)
cam_width = camera.getWidth()
cam_height= camera.getHeight()
CAMERA_FORWARD = 0.00   # m: how far ahead of the robot centre the camera is (its x translation)

# --- Wheel encoders: already part of TwoWheelRobot.proto ---
left_encoder = robot.getDevice("left_wheel_sensor")
right_encoder = robot.getDevice("right_wheel_sensor")
left_encoder.enable(timestep)
right_encoder.enable(timestep)

# --- InertialUnit (strongly recommended: add one named "imu" in the extension slot) ---
imu = robot.getDevice("imu")
if imu is not None:
    imu.enable(timestep)

# Yaw (rad) the IMU reads when the robot points along the maze's NORTH axis
# (the entrance corridor direction).  Leave None to take whatever heading the
# robot has after entering.  To find it: pause the simulator with the robot
# aligned in the entrance corridor and print imu.getRollPitchYaw()[2].
NORTH_YAW = None

# --- LED test: turn both on and leave them on the whole time ---
led_blue = robot.getDevice('led_blue')
led_green = robot.getDevice('led_green')
led_blue.set(0)
led_green.set(0)


# Controller parameters
MAX_SPEED = 6.0
BASE_SPEED = 3.0
KP = 0.007           # proportional gain: wheel speed change per unit of imbalance
NOISE_FLOOR = 5.0     # ignore readings below this (~15 cm with the extended table)
FRONT_MAX = 200.0     # front reading at which forward speed is mostly cut
BIAS = 20.0           # forces a turn when the obstacle is dead ahead (error ~ 0)
KD = 0.01             # Derivative gain: Dampens the oscillation
ALPHA = 0.16         
last_error = 0.0      # Stores the previous loop's error
smoothed_error = 0.0  # Stores the filtered error history

# --- Floor classes ---
FLOOR_UNKNOWN = "UNKNOWN"
FLOOR_WHITE = "WHITE"
FLOOR_DARK = "DARK"
FLOOR_RED = "RED"
FLOOR_BLUE = "BLUE"
FLOOR_GREEN = "GREEN"

# --- Entrance detection parameters ---
ENTRANCE_CONFIRM_STEPS = 5     # consecutive DARK frames needed (debounce)   # set True to also require walls on both sides
MAZE_WALL_GAP = 190        # raw value (~9.5 cm); a centred robot in a cell reads ~180
dark_count = 0
last_floor = None

maze = None
motion = None

def clamp(v, lo, hi):
    return max(lo, min(hi, v))

def read_floor_rgb():
    """Average RGB (0-255) over the central part of the camera image."""
    img = camera.getImage()
    if img is None:
        return None
    x0, x1 = cam_width // 4, (3 * cam_width) // 4
    y0, y1 = cam_height // 4, (3 * cam_height) // 4
    r = g = b = n = 0
    for y in range(y0, y1, 2):
        for x in range(x0, x1, 2):
            r += camera.imageGetRed(img, cam_width, x, y)
            g += camera.imageGetGreen(img, cam_width, x, y)
            b += camera.imageGetBlue(img, cam_width, x, y)
            n += 1
    if n == 0:
        return None
    return (r / n, g / n, b / n)

def classify_floor(rgb):
    """Thresholds are first guesses: print the RGB values and tune them."""
    if rgb is None:
        return FLOOR_UNKNOWN
    r, g, b = rgb
    if min(r, g, b) > 150:
        return FLOOR_WHITE
    if r > 60 and r > 2 * max(g, b):
        return FLOOR_RED
    if b > 40 and b > 2 * max(r, g):
        return FLOOR_BLUE
    if g > 40 and g > 2 * max(r, b):
        return FLOOR_GREEN
    if max(r, g, b) < 90:
        return FLOOR_DARK
    return FLOOR_UNKNOWN

def maze_entrance_detected(floor, reading_r, reading_l):
    """True once the floor has been DARK for several consecutive timesteps."""
    global dark_count
    if floor == FLOOR_DARK:
        dark_count += 1
    else:
        dark_count = 0
    if dark_count < ENTRANCE_CONFIRM_STEPS or (reading_r > MAZE_WALL_GAP or reading_l > MAZE_WALL_GAP):
        return False
    return True

def stop_motors():
    left_motor.setVelocity(0.0)
    right_motor.setVelocity(0.0)

def show_majority():
    colour = maze.majority()
    blue, green = maze.counts()
    print(f"End cell reached. blue={blue} green={green} majority={colour}")
    led_blue.set(1 if colour == "BLUE" else 0)
    led_green.set(1 if colour == "GREEN" else 0)
    # A tie leaves both LEDs off.

def end_cell_detected():
    return False

def get_distance_cm(sensor_value):
    """Converts the raw lookupTable value to centimeters."""
    return sensor_value / 20.0

# Example usage inside your while loop:
# raw_val = f_dist_sensor.getValue()
# dist_cm = get_distance_cm(raw_val)

try:
    while robot.step(timestep) != -1:
        reading_f = f_dist_sensor.getValue()
        reading_rf = rf_dist_sensor.getValue()
        reading_lf = lf_dist_sensor.getValue()
        reading_r = r_dist_sensor.getValue()
        reading_l = l_dist_sensor.getValue()

        rgb = read_floor_rgb()
        floor = classify_floor(rgb)

        # Print only when the floor class changes (avoids flooding the console)
        if floor != last_floor:
            print(f"floor -> {floor}  rgb={rgb}")
            last_floor = floor

        if current_state == STATE_OBSTACLE_AVOIDANCE:
            # Example condition: If the 90-degree sensors detect continuous, 
            # parallel walls at an exact distance, trigger the transition.
            if maze_entrance_detected(floor,reading_r,reading_l): 
                print("Transitioning to Section 2: Maze Exploration")
                stop_motors()
                maze = MazeMap()
                motion = Motion(robot, timestep, left_motor, right_motor,
                                    f_dist_sensor, r_dist_sensor, l_dist_sensor,
                                    rf_dist_sensor, lf_dist_sensor, imu=imu,
                                    left_encoder=left_encoder, right_encoder=right_encoder)
                motion.enter_maze(camera_forward_offset=CAMERA_FORWARD, north_yaw=NORTH_YAW)
                current_state = STATE_MAZE_EXPLORE
                continue

            raw_error = reading_rf - reading_lf

            smoothed_error = (ALPHA * raw_error) + ((1.0 - ALPHA) * smoothed_error)

            # 1. Calculate the Derivative (rate of change)
            derivative = smoothed_error - last_error
            last_error = smoothed_error

            correction = KP*smoothed_error + KD*derivative

            l_speed = BASE_SPEED + correction
            r_speed = BASE_SPEED - correction

            if reading_f < 200:
                if reading_lf<reading_rf:
                    l_speed = MAX_SPEED
                    r_speed = -MAX_SPEED
                else:
                    l_speed = -MAX_SPEED
                    r_speed = MAX_SPEED

            l_speed = clamp(l_speed,-MAX_SPEED,MAX_SPEED)
            r_speed = clamp(r_speed,-MAX_SPEED,MAX_SPEED)

            left_motor.setVelocity(l_speed)
            right_motor.setVelocity(r_speed)
            
            
        elif current_state == STATE_MAZE_EXPLORE:
            # `floor` already tells you BLUE / GREEN / RED tiles under the camera.
            # The robot is at rest in the centre of a cell here.
            front_wall, left_wall, right_wall = walls_from_sensors(reading_f, reading_l, reading_r)
            maze.observe(front_wall, left_wall, right_wall, floor)
            status, actions = maze.plan_next()
            print(f"cell {maze.pos} floor={floor} -> {status} {actions}")

            if status == "ARRIVED":
                current_state = STATE_END_CELL
                stop_motors()
                show_majority()
            elif status == "NO_END":
                print("Whole maze explored but no red end cell was seen.")
                current_state = STATE_END_CELL
                stop_motors()
                show_majority()
            else:
                for a in actions:
                    motion.execute(a)
                    maze.apply(a)

        elif current_state == STATE_END_CELL:
            stop_motors()
except SimulationEnded:
    pass