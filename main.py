import time

#current time
current_time = 0.0
#difference in time from last time main loop was run
delta_time = 0.0

# angle of the magnet on the end of the axel
magnet_angle = 0.0
# angle of the rod. Left is 180 degrees and right is 0 degrees.
rod_angle = 0.0

# the block's relative location on the track
block_position = 0.0

# the left and right bounds that the block can move on the track
left_bound = 0.0
right_bound = 0.0

#how long has the rod angle been between 180 and 360 degrees
time_facing_down = 0.0

# A flag for if the move_block_center function will be called this loop
is_moving_center = False
# A flag for if the get_rod_upwards function will be called this loop
is_rod_upwards = False

# get the angle of the magnet using the magnetic field sensor
def get_magnet_angle():
    return magnet_angle

# calculating the rod angle from the magnet angle
def get_rod_angle():
    return rod_angle

# calculating the block position based on current block position and rotation of the motors
def get_block_position():
    global block_position
    return block_position

# is the block in the acceptable region
def in_bounds():
    return left_bound < block_position < right_bound

#driving the motor based off of the inputted angle
def drive_motor(angle):
    get_block_position();
    return

# tries to get rod in the upwards position by moving it back and forth
def get_rod_upwards():
    global is_rod_upwards
    # if rod reaches peak, then this function is no longer needed
    if 88 < rod_angle < 92:
        is_rod_upwards = False
    else:
        is_rod_upwards = True
    return 0

# moves the block center if the block is out of bounds
def move_block_center():
    global is_moving_center
    center = (left_bound + right_bound)/2
    if center - 2 < block_position < center + 2:
        is_moving_center = False
    else:
        is_moving_center = True
    return 0

# function for general balancing of the rod
def balance_rod():
    return 0


# TODO: set variables in the function
def main():
    global delta_time, current_time, time_facing_down
    current_time = time.time()
    threshold = 1
    motor_movement = 0
    while True:
        delta_time = time.time() - current_time
        current_time = time.time()
        print("Current time: " + str(current_time))
        print("Delta time: " + str(delta_time))
        if (not in_bounds()) or is_moving_center:
            motor_movement = move_block_center()

        get_magnet_angle()
        get_rod_angle()

        if 180 < rod_angle < 270:
            time_facing_down += delta_time
        else:
            time_facing_down = 0

        if time_facing_down > threshold or is_rod_upwards:
            motor_movement = get_rod_upwards()

        if 0 < rod_angle < 180 and not is_rod_upwards and not is_moving_center:
            motor_movement = balance_rod()

        drive_motor(motor_movement)
        time.sleep(0.01)



if __name__ == "__main__":
    main()
