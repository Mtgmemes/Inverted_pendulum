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

def main():
    try:
        with SMBus(1) as bus:
            print("AS5600 Diagnostics Running... Press Ctrl+C to stop.\n")
            
            while True:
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
                    
                    print(f"Angle: {degrees:6.2f}° | Raw (12-bit): {raw_angle:4d}/4095 | AGC Gain: {agc:3d} | Status: OK")
                
                time.sleep(0.15)

    except KeyboardInterrupt:
        print("\nTest terminated by user.")
    except FileNotFoundError:
        print("\nError: I2C bus not found. Ensure I2C is enabled in raspi-config.")
    except OSError as e:
        print(f"\nI2C Communication Error: {e}. Check wiring and I2C address (0x36).")

if __name__ == "__main__":
    main()
