import math
import time


import glob
import os
import time
import lgpio

from smbus2 import SMBus

# --- Control & Hardware Constants ---
DT = 0.5  # Target loop period: 4 ms (250 Hz)
STEPS_PER_METER = 8000.0  # Update to match your pulley circumference & microstepping
MAX_VEL_MPS = 1  # Maximum safe cart velocity (m/s)
FALL_LIMIT_RAD = 0.6  # ~35 degrees safety cutoff

# Feedback gains (tune k1 & k2 first, then gradually add k3 & k4)
k1 = 25.0  # Pendulum angle gain (theta)
k2 = 3.6  # Pendulum angular velocity gain (theta_dot)
k3 = 0.0  # Cart position gain (x)
k4 = 0.0  # Cart velocity gain (x_dot)

# Calibration offset recorded when rod is balanced upright (0 to 4095)
ZERO_OFFSET = 2048


# --- Hardware Interface Functions (Adapt to your board: Raspberry Pi / Pico / ESP32) ---
def read_as5600_radians(bus, zero_offset=ZERO_OFFSET):
    """Reads 12-bit angle from AS5600 (0x36) and returns signed radians around upright."""
    # Read RAW_ANGLE registers 0x0C (high byte) and 0x0D (low byte)
    data = bus.read_i2c_block_data(0x36, 0x0C, 2)
    raw_angle = ((data[0] & 0x0F) << 8) | data[1]

    # Wrap difference into [-2048, +2047] so 0/4095 rollover never causes a jump
    counts = raw_angle - zero_offset
    if counts > 2047:
        counts -= 4096
    elif counts < -2048:
        counts += 4096

    return counts * (2.0 * math.pi / 4096.0)


# --- Pin & Drivetrain Configuration ---
# Hardware PWM0 is on GPIO 18, Hardware PWM1 is on GPIO 19
DIR_1 = 23

STEPS_PER_METER = 6791.0  # Adjust to your pulley circumference & microstepping
MAX_STEP_FREQ = 5000

# Open GPIO chip and claim DIR pins
chip = lgpio.gpiochip_open(0)
lgpio.gpio_claim_output(chip, DIR_1)


class HardwarePWM:
    """Controls Linux kernel sysfs hardware PWM with zero CPU jitter."""

    def __init__(self, channel):
        # Automatically locate pwmchip0 (Pi 3/4/Zero) or pwmchip2 (Pi 5)
        chips = sorted(glob.glob("/sys/class/pwm/pwmchip*"))
        if not chips:
            raise RuntimeError(
                "No pwmchip found. Check dtoverlay=pwm-2chan in /boot/firmware/config.txt"
            )
        self.chip_path = chips[0]
        self.pwm_path = f"{self.chip_path}/pwm{channel}"

        if not os.path.exists(self.pwm_path):
            with open(f"{self.chip_path}/export", "w") as f:
                f.write(str(channel))
            time.sleep(0.05)  # Wait briefly for udev permissions

        self.enabled = False

    def set_frequency(self, freq_hz):
        if freq_hz <= 0:
            if self.enabled:
                with open(f"{self.pwm_path}/enable", "w") as f:
                    f.write("0")
                self.enabled = False
            return

        period_ns = int(1_000_000_000 // freq_hz)
        duty_ns = period_ns // 2

        # Reset duty_cycle to 0 before updating period to prevent EINVAL errors
        with open(f"{self.pwm_path}/duty_cycle", "w") as f:
            f.write("0")
        with open(f"{self.pwm_path}/period", "w") as f:
            f.write(str(period_ns))
        with open(f"{self.pwm_path}/duty_cycle", "w") as f:
            f.write(str(duty_ns))

        if not self.enabled:
            with open(f"{self.pwm_path}/enable", "w") as f:
                f.write("1")
            self.enabled = True


# Channel 0 = GPIO 18 (STEP_1), Channel 1 = GPIO 19 (STEP_2)
step_1 = HardwarePWM(0)


def set_stepper_velocity(vel_mps):
    if vel_mps > 0.02:
        vel_mps = 0.02
    if vel_mps < -0.02:
        vel_mps = 0.02
        
    """Sets DIR pins and updates hardware PWM step frequency without blocking."""
    step_freq = abs(vel_mps) * STEPS_PER_METER

    if step_freq < 5.0:
        step_1.set_frequency(0)
        return

    freq_hz = min(int(step_freq), MAX_STEP_FREQ)
    direction = 1 if vel_mps >= 0 else 0

    # Set opposite spin directions so opposing motors pull the belt together
    lgpio.gpio_write(chip, DIR_1, direction)

    step_1.set_frequency(freq_hz)
    


# --- Main Non-Blocking Control Loop ---
def main():
  try:
    with SMBus(1) as i2c_bus:
      prev_theta = read_as5600_radians(i2c_bus)
      x = 0.0  # Estimated cart position (m)
      target_vel = 0.0  # Current cart velocity (m/s)
      last_time = time.perf_counter()
      print("starting")
  
  
      while True:
          now = time.perf_counter()
          dt_actual = now - last_time
  
          # Run physics update on a strict fixed interval
          if dt_actual >= DT:
              last_time = now
  
              # 1. Read current system states
              theta = read_as5600_radians(i2c_bus)
              theta = theta + math.pi - 98.26 * math.pi / 180

              theta_dot = (theta - prev_theta) / dt_actual
              prev_theta = theta
#              print(theta * 180 / math.pi)
  
              x += target_vel * dt_actual
              x_dot = target_vel
  
              # 2. Safety cutoff if pendulum tips past recovery angle
              if abs(theta) > FALL_LIMIT_RAD:
                  target_vel = 0.0
                  set_stepper_velocity(0.0)
                  continue
  
              # 3. Compute target cart acceleration from all 4 states
              target_accel = (
                  (k1 * theta) + (k2 * theta_dot) + (k3 * x) + (k4 * x_dot)
              )
  
              # 4. Integrate acceleration into continuous velocity and clamp
              target_vel += target_accel * dt_actual
              target_vel = max(-MAX_VEL_MPS, min(MAX_VEL_MPS, target_vel))
              print(target_vel)
              target_vel = target_vel / 100
  
              # 5. Immediately update step pulse frequency
              
              set_stepper_velocity(target_vel)
              if(abs(x) > 0.2):
                  set_stepper_velocity(0)
  
  except KeyboardInterrupt:
      set_stepper_velocity(0.0)   
    
if __name__ == "__main__":
    main()
