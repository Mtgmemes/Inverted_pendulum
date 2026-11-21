# test script
import time
from gpiozero import OutputDevice

# Define GPIO pins (BCM numbering)
DIR_PIN = OutputDevice(24)
STEP_PIN = OutputDevice(23)
DIR_PIN2 = OutputDevice(21)
STEP_PIN2 = OutputDevice(20)

def step_motor(steps: int, clockwise: bool = True, delay: float = 0.001):
    """
    Steps the motor for a given number of steps.
    :param steps: Total step pulses to send
    :param clockwise: Direction of rotation
    :param delay: Delay in seconds between pulse toggles (controls speed)
    """
    DIR_PIN.value = clockwise
    DIR_PIN2.value = clockwise
    
    for _ in range(steps):
        STEP_PIN.on()
        STEP_PIN2.on()
        time.sleep(delay)
        STEP_PIN.off()
        STEP_PIN2.off()
        time.sleep(delay)

try:
    print("Moving 200 steps clockwise...")
    step_motor(steps=200, clockwise=True, delay=0.001)
    time.sleep(1)

    print("Moving 200 steps counter-clockwise (faster)...")
    step_motor(steps=200, clockwise=False, delay=0.001)
    time.sleep(1)

except KeyboardInterrupt:
    print("\nProgram stopped by user.")
