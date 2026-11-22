import time
from smbus2 import SMBus

# AS5600 I2C Specifications
AS5600_ADDR = 0x36
REG_STATUS = 0x0B
REG_RAW_ANGLE = 0x0C  # High byte: 0x0C, Low byte: 0x0D
REG_AGC = 0x1A

def read_12bit_register(bus, reg_high_byte):
    """Reads a 2-byte register and extracts the 12-bit value."""
    high = bus.read_byte_data(AS5600_ADDR, reg_high_byte)
    low = bus.read_byte_data(AS5600_ADDR, reg_high_byte + 1)
    return ((high & 0x0F) << 8) | low

def check_magnet_status(bus):
    """
    Reads STATUS register 0x0B:
    Bit 5 (0x20): MD (Magnet Detected)
    Bit 4 (0x10): ML (Magnet Too Weak)
    Bit 3 (0x08): MH (Magnet Too Strong)
    """
    status = bus.read_byte_data(AS5600_ADDR, REG_STATUS)
    md = bool(status & 0x20)
    ml = bool(status & 0x10)
    mh = bool(status & 0x08)
    return md, ml, mh

#current time
current_time = 0.0
#difference in time from last time main loop was run
delta_time = 0.0

# angle of the magnet on the end of the axel
magnet_angle = 0.0
# angle of the rod. Left is 180 degrees and right is 0 degrees.
rod_angle = 0.0
# difference between the angle of the rod and the angle of the magnet
angle_offset = 0.0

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
    degrees = -999
    try:
        with SMBus(1) as bus:
            md, ml, mh = check_magnet_status(bus)


            if not md:
                print("[STATUS] No magnet detected. Place a diametrically magnetized magnet over the IC.")
            elif ml:
                print("[STATUS] Magnet detected, but signal is TOO WEAK (move magnet closer).")
            elif mh:
                print("[STATUS] Magnet detected, but signal is TOO STRONG (move magnet further away).")
            else:
                # Reading raw 12-bit value (0 - 4095)
                raw_angle = read_12bit_register(bus, REG_RAW_ANGLE)
                degrees = (raw_angle / 4096.0) * 360.0
                            
                # Automatic Gain Control (0-255)
                agc = bus.read_byte_data(AS5600_ADDR, REG_AGC)
                
                print(f"Angle: {degrees:6.2f} | Raw (12-bit): {raw_angle:4d}/4095 | AGC Gain: {agc:3d} | Status: OK")
    except KeyboardInterrupt:
        print("\nTest terminated by user.")
    except FileNotFoundError:
        print("\nError: I2C bus not found. Ensure I2C is enabled in raspi-config.")
    except OSError as e:
        print(f"\nI2C Communication Error: {e}. Check wiring and I2C address (0x36).")
    return degrees

# calculating the rod angle from the magnet angle
# using rolling average for magnet angle then subtracting the offset
def get_rod_angle():
    sum = 0
    rolling_average = 5
    for i in range(0, rolling_average):
        sum += get_magnet_angle()
    angle = sum / rolling_average
    rod_angle = angle - angle_offset
    print(f"Rod angle: {rod_angle:3.2f}")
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
    get_block_position()
    return

# tries to get rod in the upwards position by moving it back and forth
def get_rod_upwards():
    global is_rod_upwards
    # if rod reaches peak, then this function is no longer needed
    if 88 < rod_angle < 92:
        is_rod_upwards = False
        return 0
    else:
        is_rod_upwards = True
    angle1 = get_rod_angle()
    angle2 = get_rod_angle()

    if angle1 > angle2:
        return 0
        #rod is moving left, so drive block left
    else:
        return 0
        #rod is moving right, so drive block right

# moves the block center if the block is out of bounds
def move_block_center():
    global is_moving_center
    center = (left_bound + right_bound)/2
    if center - 2 < block_position < center + 2:
        is_moving_center = False
        return 0
    else:
        is_moving_center = True

    if block_position < center:
        return 0
        #drive block right
    if block_position > center:
        return 0
        #drive block left

# function for general balancing of the rod
def balance_rod():
    if 35 < rod_angle < 90:
        return 0
        #drive block left
    if 90 < rod_angle < 145:
        return 0
        #drive block right
    return 0


# TODO: set variables in the function
try:
    current_time = time.time()
    threshold = 1
    motor_movement = 0
    angle_offset = get_rod_angle()
    if angle_offset < 0:
        angle_offset = 0
    while True:
        delta_time = time.time() - current_time
        current_time = time.time()
        print("Current time: " + str(current_time))
        print("Delta time: " + str(delta_time))

        if is_moving_center:
            is_rod_upwards = False
        if (not in_bounds()) or is_moving_center:
            motor_movement = move_block_center()

        get_magnet_angle()
        get_rod_angle()

        # if 90 < rod_angle < 270:
        #     time_facing_down += delta_time
        # else:
        #     time_facing_down = 0

        # if time_facing_down > threshold or is_rod_upwards:
        #     motor_movement = get_rod_upwards()

        if 0 < rod_angle < 180 and not is_rod_upwards and not is_moving_center:
            motor_movement = balance_rod()

        drive_motor(motor_movement)
        time.sleep(1)
except KeyboardInterrupt:
    print("\nProgram stopped by user.")
