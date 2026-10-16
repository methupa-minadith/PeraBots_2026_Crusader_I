"""
main_controller.py


"""

from controller import Robot




robot = Robot()
timestep = int(robot.getBasicTimeStep())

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

def clamp(v, lo, hi):
    return max(lo, min(hi, v))




while robot.step(timestep) != -1:
    reading_f = f_dist_sensor.getValue()
    reading_rf = rf_dist_sensor.getValue()
    reading_lf = lf_dist_sensor.getValue()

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

    print(f"front : {reading_f} right : {reading_rf} left : {reading_lf}")
