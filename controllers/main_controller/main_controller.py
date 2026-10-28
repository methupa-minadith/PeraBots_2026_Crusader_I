"""
main_controller.py

"""

from controller import Robot
#Importing helper modules
from maze_map import MazeMap, walls_from_sensors
from motion import Motion, SimulationEnded
from nav_s1 import ObstacleNavigator, NORTH_YAW

robot = Robot()
timestep = int(robot.getBasicTimeStep())

# --- FSM States ---
STATE_OBSTACLE_AVOIDANCE = 0
STATE_MAZE_EXPLORE = 1
STATE_END_CELL = 2

# Set initial state
current_state = STATE_OBSTACLE_AVOIDANCE

#Initialize motors, distance sensors and camera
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

# --- Initialize wheel encoders ---
left_encoder = robot.getDevice("left_wheel_sensor")
right_encoder = robot.getDevice("right_wheel_sensor")
left_encoder.enable(timestep)
right_encoder.enable(timestep)

# --- Initialize the inertialUnit ---
imu = robot.getDevice("imu")
imu.enable(timestep)

# --- Initialize LEDs ---
led_blue = robot.getDevice('led_blue')
led_green = robot.getDevice('led_green')
led_blue.set(0)
led_green.set(0)


# --- Section 1 navigator ---
nav = ObstacleNavigator(dt=timestep / 1000.0)
MAX_SPEED = 6.0

# --- Floor classes ---
FLOOR_UNKNOWN = "UNKNOWN"
FLOOR_WHITE = "WHITE"
FLOOR_DARK = "DARK"
FLOOR_RED = "RED"
FLOOR_BLUE = "BLUE"
FLOOR_GREEN = "GREEN"

# --- Entrance detection parameters ---
ENTRANCE_CONFIRM_STEPS = 5     # consecutive DARK frames needed (debounce)
MAZE_WALL_GAP = 300            # raw; both side walls must be closer than ~15 cm
dark_count = 0
last_floor = None

maze = None
motion = None

def clamp(v, lo, hi):
    return max(lo, min(hi, v))

#Returns the average RGB (0-255) over the central part of the camera image
def read_floor_rgb():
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

#Classify the floor accoeding to average rgb values
def classify_floor(rgb):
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

#Detect the maze entrance to switch the state of the robot to maze explore
def maze_entrance_detected(floor, reading_r, reading_l):
    """True once the floor has been DARK for several consecutive timesteps, the
    walls are close on both sides and the navigator says we are at the gate."""
    global dark_count
    if floor == FLOOR_DARK:
        dark_count += 1
    else:
        dark_count = 0
    #Fallback if the camera never says DARK
    if nav.gate_passed():
        return True
    if dark_count < ENTRANCE_CONFIRM_STEPS or not nav.near_gate():
        return False
    return reading_r < MAZE_WALL_GAP and reading_l < MAZE_WALL_GAP

def stop_motors():
    left_motor.setVelocity(0.0)
    right_motor.setVelocity(0.0)

#Lights the led relevant to majority colour
def show_majority():
    colour = maze.majority()
    blue, green = maze.counts()
    print(f"End cell reached. blue={blue} green={green} majority={colour}")
    led_blue.set(1 if colour == "BLUE" else 0)
    led_green.set(1 if colour == "GREEN" else 0)
    #A tie leaves both LEDs off.

def end_cell_detected():
    return False

#Converts the raw lookupTable value to centimeters
def get_distance_cm(sensor_value):
    return sensor_value / 20.0

robot.step(timestep)
print(f"start yaw = {imu.getRollPitchYaw()[2]:.3f} rad (expected about +-3.14 when facing -x)")

try:
    while robot.step(timestep) != -1:
        reading_f = f_dist_sensor.getValue()
        reading_rf = rf_dist_sensor.getValue()
        reading_lf = lf_dist_sensor.getValue()
        reading_r = r_dist_sensor.getValue()
        reading_l = l_dist_sensor.getValue()

        rgb = read_floor_rgb()
        floor = classify_floor(rgb)

        #Print the floor class only when it changes
        if floor != last_floor:
            print(f"floor -> {floor}  rgb={rgb}")
            last_floor = floor

        if current_state == STATE_OBSTACLE_AVOIDANCE:
            if maze_entrance_detected(floor,reading_r,reading_l): 
                print("Transitioning to Section 2: Maze Exploration")
                stop_motors()
                maze = MazeMap()
                motion = Motion(robot, timestep, left_motor, right_motor,
                                    f_dist_sensor, r_dist_sensor, l_dist_sensor,
                                    rf_dist_sensor, lf_dist_sensor, imu,
                                    left_encoder, right_encoder)
                motion.enter_maze(camera_forward_offset=CAMERA_FORWARD, north_yaw=NORTH_YAW)
                current_state = STATE_MAZE_EXPLORE
                continue

            l_speed, r_speed = nav.update(reading_f, reading_r, reading_rf, reading_l, reading_lf,
                                          left_encoder.getValue(), right_encoder.getValue(),
                                          imu.getRollPitchYaw()[2])
            left_motor.setVelocity(clamp(l_speed, -MAX_SPEED, MAX_SPEED))
            right_motor.setVelocity(clamp(r_speed, -MAX_SPEED, MAX_SPEED))

        elif current_state == STATE_MAZE_EXPLORE:
            front_wall, left_wall, right_wall = walls_from_sensors(reading_f, reading_l, reading_r)
            maze.observe(front_wall, left_wall, right_wall, floor)
            status, actions = maze.plan_next()
            print(f"cell {maze.pos} floor={floor} -> {status} {actions}")

            if status == "ARRIVED":
                current_state = STATE_END_CELL
            #Fallback if red end cell was not found
            elif status == "NO_END":
                print("Whole maze explored but no red end cell was seen.")
                current_state = STATE_END_CELL
            else:
                for a in actions:
                    motion.execute(a)
                    maze.apply(a)

        elif current_state == STATE_END_CELL:
            stop_motors()
            show_majority()
except SimulationEnded:
    pass