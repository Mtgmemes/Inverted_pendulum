import glob
import math
import os
import time
import lgpio
from smbus2 import SMBus

# --- Full-Step Constants (A4988 MS1/MS2/MS3 floating = 200 steps/rev) ---
DT = 0.008  # 8 ms control loop (125 Hz)
STEPS_PER_METER = 849.0  # 200 steps/rev / (pi * 0.075 m)

MAX_VEL_MPS = 0.6  # Allow speed above resonance band (~380 Hz)
ACCEL_LOW_SPEED = 3.20  # High launch punch to cross 100-200 Hz resonance quickly
ACCEL_HIGH_SPEED = 0.80  # Taper acceleration at higher speeds to prevent stall
MIN_STEP_FREQ = 35.0  # Pause pulses below 35 Hz (~0.04 m/s) for clean reversals
MAX_STEP_FREQ = 1000  # Full-step ceiling (~1.17 m/s)
FALL_LIMIT_RAD = 0.60  # ~35 degrees safety cutoff
MAX_TRACK_X = 0.22  # Soft travel limit from center (+/- 22 cm)

INVERT_MOTOR_DIR = False

# Slightly softer derivative gain (k2) to avoid full-step reversal chatter
k1 = 43.0  # Pendulum angle gain (theta)
k2 = 8.0  # Pendulum angular velocity gain (theta_dot)
k3 = 5.5  # Cart position gain (x)
k4 = 6.8  # Cart velocity gain (x_dot)

ZERO_OFFSET = 2048
ANGLE_OFFSET_RAD = math.pi - (83.96 * math.pi / 180.0)
THETA_DOT_ALPHA = 0.20  # Stronger smoothing to prevent sensor-noise chatter

# --- GPIO & Hardware PWM Setup ---
DIR_1 = 23
#step on pin 12
chip = lgpio.gpiochip_open(0)
lgpio.gpio_claim_output(chip, DIR_1)


class HardwarePWM:
    """Glitch-free Linux sysfs hardware PWM controller."""

    def __init__(self, channel):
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
            time.sleep(0.05)

        self.fd_period = os.open(f"{self.pwm_path}/period", os.O_WRONLY)
        self.fd_duty = os.open(f"{self.pwm_path}/duty_cycle", os.O_WRONLY)
        self.fd_enable = os.open(f"{self.pwm_path}/enable", os.O_WRONLY)

        os.pwrite(self.fd_enable, b"0", 0)
        os.pwrite(self.fd_duty, b"0", 0)
        self.enabled = False
        self.current_period_ns = 0

    def set_frequency(self, freq_hz):
        if freq_hz <= 0:
            if self.enabled:
                os.pwrite(self.fd_enable, b"0", 0)
                os.pwrite(self.fd_duty, b"0", 0)
                self.enabled = False
                self.current_period_ns = 0
            return

        period_ns = int(1_000_000_000 // freq_hz)
        if self.current_period_ns > 0 and abs(period_ns - self.current_period_ns) < (
            self.current_period_ns // 100
        ):
            return

        duty_ns = period_ns // 2

        if self.current_period_ns == 0:
            # Initial start: duty_cycle is currently 0, so period MUST be written first
            os.pwrite(self.fd_period, str(period_ns).encode(), 0)
            os.pwrite(self.fd_duty, str(duty_ns).encode(), 0)
        elif period_ns < self.current_period_ns:
            # Speeding up: shrink duty_cycle first so it stays <= the shorter new period
            os.pwrite(self.fd_duty, str(duty_ns).encode(), 0)
            os.pwrite(self.fd_period, str(period_ns).encode(), 0)
        else:
            # Slowing down: expand period first so existing duty_cycle stays <= new period
            os.pwrite(self.fd_period, str(period_ns).encode(), 0)
            os.pwrite(self.fd_duty, str(duty_ns).encode(), 0)

        self.current_period_ns = period_ns

        if not self.enabled:
            os.pwrite(self.fd_enable, b"1", 0)
            self.enabled = True

    def close(self):
        self.set_frequency(0)
        os.close(self.fd_period)
        os.close(self.fd_duty)
        os.close(self.fd_enable)


step_1 = HardwarePWM(0)
current_vel = 0.0


last_valid_theta = 0.0
i2c_error_count = 0
MAX_I2C_ERRORS = 5  # 40 ms at 125 Hz before safety stop


def read_as5600_radians(bus, zero_offset=ZERO_OFFSET):
    """Reads AS5600 angle with glitch tolerance so transient motor EMI doesn't crash the loop."""
    global last_valid_theta, i2c_error_count
    try:
        data = bus.read_i2c_block_data(0x36, 0x0C, 2)
        raw_angle = ((data[0] & 0x0F) << 8) | data[1]

        counts = raw_angle - zero_offset
        if counts > 2047:
            counts -= 4096
        elif counts < -2048:
            counts += 4096

        theta = counts * (2.0 * math.pi / 4096.0) + ANGLE_OFFSET_RAD
        theta = math.atan2(math.sin(theta), math.cos(theta))

        last_valid_theta = theta
        i2c_error_count = 0
        return theta

    except OSError:
        i2c_error_count += 1
        if i2c_error_count >= MAX_I2C_ERRORS:
            raise RuntimeError("AS5600 disconnected for 5 consecutive cycles - check I2C wiring.")
        return last_valid_theta

def set_stepper_velocity(target_vel_mps, dt):
    """Applies torque-curved acceleration and clean zero-crossing stops for full-step mode."""
    global current_vel

    target_vel_mps = max(-MAX_VEL_MPS, min(MAX_VEL_MPS, target_vel_mps))
    vel_diff = target_vel_mps - current_vel

    speed_ratio = min(1.0, abs(current_vel) / MAX_VEL_MPS)
    dynamic_accel = ACCEL_LOW_SPEED - (ACCEL_LOW_SPEED - ACCEL_HIGH_SPEED) * speed_ratio

    is_braking = (current_vel > 0 and vel_diff < 0) or (
        current_vel < 0 and vel_diff > 0
    )
    accel_limit = ACCEL_LOW_SPEED if is_braking else dynamic_accel

    max_delta_v = accel_limit * dt
    if abs(vel_diff) <= max_delta_v:
        current_vel = target_vel_mps
    else:
        current_vel += max_delta_v if vel_diff > 0 else -max_delta_v

    step_freq = abs(current_vel) * STEPS_PER_METER
    if step_freq < MIN_STEP_FREQ:
        step_1.set_frequency(0)
        return

    freq_hz = min(int(step_freq), MAX_STEP_FREQ)
    direction = 1 if current_vel >= 0 else 0
    if INVERT_MOTOR_DIR:
        direction = 1 - direction

    # Write DIR while PWM is either off or settled, well ahead of next step edge
    lgpio.gpio_write(chip, DIR_1, direction)
    step_1.set_frequency(freq_hz)


def main():
    global current_vel
    try:
        with SMBus(1) as i2c_bus:
            prev_theta = read_as5600_radians(i2c_bus)
            filtered_theta_dot = 0.0
            x = 0.0
            target_vel = 0.0
            last_time = time.perf_counter()
            print("Starting 125 Hz full-step balance loop...")

            while True:
                now = time.perf_counter()
                dt_actual = now - last_time

                if dt_actual >= DT:
                    last_time = now

                    theta = read_as5600_radians(i2c_bus) - 10 * math.pi / 180
                    
                    raw_theta_dot = (theta - prev_theta) / dt_actual
                    prev_theta = theta
                    filtered_theta_dot = (
                        THETA_DOT_ALPHA * raw_theta_dot
                        + (1.0 - THETA_DOT_ALPHA) * filtered_theta_dot
                    )

                    x += current_vel * dt_actual
                    x_dot = current_vel

                    if abs(theta) > FALL_LIMIT_RAD:
                        target_vel = 0.0
                        current_vel = 0.0
                        step_1.set_frequency(0)
                        continue

                    target_accel = (
                        (k1 * theta)
                        + (k2 * filtered_theta_dot)
                        + (k3 * x)
                        + (k4 * x_dot)
                    )

                    target_vel += target_accel * dt_actual
                    target_vel = max(
                        current_vel - 0.15, min(current_vel + 0.15, target_vel)
                    )
                    target_vel = max(-MAX_VEL_MPS, min(MAX_VEL_MPS, target_vel))

                    if (x > MAX_TRACK_X and target_vel > 0) or (
                        x < -MAX_TRACK_X and target_vel < 0
                    ):
                        target_vel = 0.0
                        print("too far")

                    set_stepper_velocity(target_vel, dt_actual)
                    
                    print("angle: ",theta * 180 / math.pi, " target velocity: ", target_vel)

    except KeyboardInterrupt:
        print("\nStopping motors...")
    finally:
        step_1.close()
        lgpio.gpiochip_close(chip)


if __name__ == "__main__":
    main()