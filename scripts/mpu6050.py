"""MPU-6050 test: finds the sensor, checks WHO_AM_I, then prints acceleration, gyro, tilt and temperature live.

python3 scripts/mpu6050.py            # bus 7 (header pins 3 SDA / 5 SCL), address 0x68
python3 scripts/mpu6050.py --bus 1    # header pins 27 SDA / 28 SCL
python3 scripts/mpu6050.py --addr 0x69  # AD0 pin tied high

Wiring: VCC -> 3.3 V (pin 1) or 5 V (pin 2; most GY-521 boards have a regulator), GND -> pin 6,
SDA -> pin 3, SCL -> pin 5. Not used by the robot code; this only checks it works.
Lying flat and still it should read about az = +1.00 g, ax ay = 0, gyro near 0, roll and pitch near 0.
Tilt it and roll / pitch follow; turn it and the gyro jumps. Ctrl-C stops.
"""
import argparse, math, time

from smbus2 import SMBus

PWR_MGMT_1, WHO_AM_I, ACCEL_XOUT_H, ACCEL_CONFIG, GYRO_CONFIG = 0x6B, 0x75, 0x3B, 0x1C, 0x1B
ACC_LSB, GYRO_LSB = 16384.0, 131.0  # LSB per g at +-2 g, per deg/s at +-250 deg/s

ap = argparse.ArgumentParser()
ap.add_argument("--bus", type=int, default=7)
ap.add_argument("--addr", type=lambda s: int(s, 0), default=0x68)
ap.add_argument("--hz", type=float, default=10, help="print rate")
a = ap.parse_args()


def s16(hi, lo):
    v = hi << 8 | lo
    return v - 65536 if v > 32767 else v


try:
    bus = SMBus(a.bus)
except (FileNotFoundError, PermissionError) as e:
    raise SystemExit(f"can't open /dev/i2c-{a.bus}: {e} (user must be in group i2c, or use sudo)")

try:
    for _ in range(5):  # the bus may drop the odd transfer
        try:
            who = bus.read_byte_data(a.addr, WHO_AM_I)
            break
        except OSError as e:
            err = e
            time.sleep(0.01)
    else:
        raise err
except OSError:
    found = []
    for addr in (0x68, 0x69):
        try:
            bus.read_byte(addr)
            found.append(hex(addr))
        except OSError:
            pass
    raise SystemExit(f"no reply at {hex(a.addr)} on bus {a.bus} (seen: {found or 'nothing at 0x68/0x69'}).\n"
                     f"Check VCC/GND, SDA on pin 3 and SCL on pin 5 (bus 7), or try --bus 1. "
                     f"Scan with: i2cdetect -y -r {a.bus}")
print(f"bus {a.bus}, address {hex(a.addr)}: WHO_AM_I = {hex(who)}",
      "(MPU-6050)" if who == 0x68 else "(0x70/0x71/0x73: likely an MPU-6500/9250 clone; registers match, test continues)")

errors = 0


def retry(fn, *args):
    """Run one I2C transfer, retrying a failure (NACK, Errno 121) up to 5 times; counts failures."""
    global errors
    for attempt in range(5):
        try:
            return fn(*args)
        except OSError:
            errors += 1
            if attempt == 4:
                raise
            time.sleep(0.002)


retry(bus.write_byte_data, a.addr, PWR_MGMT_1, 0x00)  # wake up (it starts asleep)
time.sleep(0.1)
retry(bus.write_byte_data, a.addr, ACCEL_CONFIG, 0x00)  # +-2 g
retry(bus.write_byte_data, a.addr, GYRO_CONFIG, 0x00)   # +-250 deg/s


def read():
    d = retry(bus.read_i2c_block_data, a.addr, ACCEL_XOUT_H, 14)
    v = [s16(d[i], d[i + 1]) for i in range(0, 14, 2)]
    acc = [x / ACC_LSB for x in v[0:3]]
    temp = v[3] / 340.0 + 36.53 if who == 0x68 else v[3] / 333.87 + 21.0  # MPU-6500 family uses another formula
    gyro = [x / GYRO_LSB for x in v[4:7]]
    return acc, gyro, temp


# gyro bias: average 100 samples while still
print("keep it still: measuring gyro offset ...")
bias = [0.0, 0.0, 0.0]
for _ in range(100):
    g = read()[1]
    bias = [b + x / 100 for b, x in zip(bias, g)]
    time.sleep(0.005)
print(f"gyro offset {bias[0]:+.2f} {bias[1]:+.2f} {bias[2]:+.2f} deg/s (subtracted below)\n")

print("   ax     ay     az  |g|   |   gx      gy      gz  deg/s |  roll  pitch | temp")
try:
    while True:
        (ax, ay, az), g, t = read()
        gx, gy, gz = (x - b for x, b in zip(g, bias))
        roll = math.degrees(math.atan2(ay, az))
        pitch = math.degrees(math.atan2(-ax, math.hypot(ay, az)))
        print(f"{ax:+.2f}  {ay:+.2f}  {az:+.2f}  {math.sqrt(ax*ax + ay*ay + az*az):.2f} | "
              f"{gx:+7.1f} {gy:+7.1f} {gz:+7.1f}       | {roll:+5.0f}  {pitch:+5.0f}  | {t:.1f} C"
              + (f"  ({errors} retried reads)" if errors else ""))
        time.sleep(1 / a.hz)
except KeyboardInterrupt:
    print()
    if errors:
        print(f"{errors} reads failed and were retried: a few is OK, many means a loose SDA/SCL/GND wire,"
              " long wires, or noise from the motor/servo supply on the shared rails")
except OSError as e:
    print(f"\nI2C read failed: {e} (loose wire?)")
finally:
    bus.close()
