from machine import Pin, I2C
import time
import ssd1306

# --- HW ---
i2c = I2C(0, scl=Pin(1), sda=Pin(0), freq=400000)
MPU = 0x68
i2c.writeto_mem(MPU, 0x6B, b'\x00')
try: i2c.writeto_mem(MPU, 0x1A, b'\x03')
except: pass
oled = ssd1306.SSD1306_I2C(128, 64, i2c)

# --- constantes ---
ACCEL_SENS, GYRO_SENS = 16384.0, 131.0
REFRESH_MS = 100
ALPHA = 0.35

# --- helpers ---
def twos(b):
    v = (b[0] << 8) | b[1]
    return v - 0x10000 if v & 0x8000 else v

def read_raw():
    d = i2c.readfrom_mem(MPU, 0x3B, 14)
    return (twos(d[0:2]), twos(d[2:4]), twos(d[4:6]),
            twos(d[8:10]), twos(d[10:12]), twos(d[12:14]))

def to_g(r): return r / ACCEL_SENS
def to_dps(r): return r / GYRO_SENS

# --- estado EMA ---
ema = [0.0]*6
init = False

# --- loop ---
while True:
    t0 = time.ticks_ms()
    axr, ayr, azr, gxr, gyr, gzr = read_raw()
    vals = [to_g(axr), to_g(ayr), to_g(azr), to_dps(gxr), to_dps(gyr), to_dps(gzr)]

    if not init:
        ema = vals[:]; init = True

    for i in range(6):
        ema[i] = ALPHA*vals[i] + (1-ALPHA)*ema[i]

    oled.fill(0)
    oled.text("MPU6050", 0, 0)
    left_x, right_x = 0, 72
    y0, dy = 10, 10
    oled.text("AX:" + ("%+6.2fg" % ema[0]), left_x, y0)
    oled.text("AY:" + ("%+6.2fg" % ema[1]), left_x, y0+dy)
    oled.text("AZ:" + ("%+6.2fg" % ema[2]), left_x, y0+2*dy)
    oled.text("GX:" + ("%+6.1f"  % ema[3]), right_x, y0)
    oled.text("GY:" + ("%+6.1f"  % ema[4]), right_x, y0+dy)
    oled.text("GZ:" + ("%+6.1f"  % ema[5]), right_x, y0+2*dy)
    oled.show()

    dt = time.ticks_diff(time.ticks_ms(), t0)
    if dt < REFRESH_MS: time.sleep_ms(REFRESH_MS - dt)