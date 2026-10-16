"""
main_controller.py


"""

from controller import Robot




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
CAM_W = camera.getWidth()
CAM_H = camera.getHeight()


# --- LED test: turn both on and leave them on the whole time ---
led_blue = robot.getDevice('led_blue')
led_green = robot.getDevice('led_green')
led_blue.set(1)
led_green.set(1)


left_speed = 3.0
right_speed = 3.0

# Controller parameters
MAX_SPEED = 6.0
BASE_SPEED = 3.0
KP = 0.007           # proportional gain: wheel speed change per unit of imbalance
NOISE_FLOOR = 5.0     # ignore readings below this (~15 cm with the extended table)
FRONT_MAX = 200.0     # front reading at which forward speed is mostly cut
BIAS = 20.0           # forces a turn when the obstacle is dead ahead (error ~ 0)
KD = 0.01
ALPHA = 0.16         # Derivative gain: Dampens the oscillation
last_error = 0.0      # Stores the previous loop's error
smoothed_error = 0.0  # Stores the filtered error history

# --- Floor classes ---
FLOOR_UNKNOWN = 0
FLOOR_WHITE = 1
FLOOR_DARK = 2
FLOOR_RED = 3
FLOOR_BLUE = 4
FLOOR_GREEN = 5
FLOOR_NAMES = {0: "UNKNOWN", 1: "WHITE", 2: "DARK", 3: "RED", 4: "BLUE", 5: "GREEN"}

# --- Entrance detection parameters ---
ENTRANCE_CONFIRM_STEPS = 5     # consecutive DARK frames needed (debounce)
REQUIRE_SIDE_WALLS = False     # set True to also require walls on both sides
WALL_NEAR_RAW = 300.0          # raw value (~15 cm); a centred robot in a cell reads ~180
dark_count = 0
last_floor = None

def clamp(v, lo, hi):
    return max(lo, min(hi, v))

def read_floor_rgb():
    """Average RGB (0-255) over the central part of the camera image."""
    img = camera.getImage()
    if img is None:
        return None
    x0, x1 = CAM_W // 4, (3 * CAM_W) // 4
    y0, y1 = CAM_H // 4, (3 * CAM_H) // 4
    r = g = b = n = 0
    for y in range(y0, y1, 2):
        for x in range(x0, x1, 2):
            r += camera.imageGetRed(img, CAM_W, x, y)
            g += camera.imageGetGreen(img, CAM_W, x, y)
            b += camera.imageGetBlue(img, CAM_W, x, y)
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
    if dark_count < ENTRANCE_CONFIRM_STEPS:
        return False
    if REQUIRE_SIDE_WALLS and not (reading_r < WALL_NEAR_RAW and reading_l < WALL_NEAR_RAW):
        return False
    return True

def end_cell_detected():
    return False

def get_distance_cm(sensor_value):
    """Converts the raw lookupTable value to centimeters."""
    return sensor_value / 20.0

# Example usage inside your while loop:
# raw_val = f_dist_sensor.getValue()
# dist_cm = get_distance_cm(raw_val)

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
        print(f"floor -> {FLOOR_NAMES[floor]}  rgb={rgb}")
        last_floor = floor

    if current_state == STATE_OBSTACLE_AVOIDANCE:
        # Example condition: If the 90-degree sensors detect continuous, 
        # parallel walls at an exact distance, trigger the transition.
        if maze_entrance_detected(floor,reading_r,reading_l): 
            current_state = STATE_MAZE_EXPLORE
            print("Transitioning to Section 2: Maze Exploration")
            left_motor.setVelocity(0.0)
            right_motor.setVelocity(0.0)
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
         # --- MAZE LOGIC GOES HERE ---
        # `floor` already tells you BLUE / GREEN / RED tiles under the camera.
        if end_cell_detected():
            current_state = STATE_END_CELL
            print("Maze complete. Evaluating majority color.")

    elif current_state == STATE_END_CELL:
        # --- FINAL ACTION LOGIC ---
        # Stop motors, compare blue/green tile counts, 
        # and turn on the correct LED within 3 seconds.
        left_motor.setVelocity(0.0)
        right_motor.setVelocity(0.0)
        # led_blue.set(1) or led_green.set(1)