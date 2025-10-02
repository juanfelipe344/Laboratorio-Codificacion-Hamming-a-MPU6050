# MicroPython - Pico
from machine import Pin, I2C, UART
import time, ssd1306

# ---------------- HW / inicialización ----------------
i2c = I2C(0, scl=Pin(1), sda=Pin(0), freq=400000)
MPU = 0x68
# Wake up MPU6050
i2c.writeto_mem(MPU, 0x6B, b'\x00')
i2c.writeto_mem(MPU, 0x1A, b'\x00')
i2c.writeto_mem(MPU, 0x1B, b'\x00')
i2c.writeto_mem(MPU, 0x1C, b'\x00')

oled = ssd1306.SSD1306_I2C(128, 64, i2c)

# UART para PC / terminal
uart = UART(1, baudrate=115200, tx=Pin(4))

# Pin que emite la trama raw (sin start/stop bits) -> para osciloscopio
TX_RAW = Pin(3, Pin.OUT)

# Pin de pulso inicio (sincr.) opcional
START_PIN = Pin(2, Pin.OUT)

# constantes y buffer
ACCEL_SENS = 16384.0
ALPHA = 0.35
buf = bytearray(14)

# ---------------- Helpers MPU ----------------
def twos(h, l):
    v = (h << 8) | l
    return v - 0x10000 if v & 0x8000 else v

def read_raw():
    i2c.readfrom_mem_into(MPU, 0x3B, buf)
    # retorna (ax, ay, az, gx, gy, gz)
    return (twos(buf[0], buf[1]), twos(buf[2], buf[3]), twos(buf[4], buf[5]),
            twos(buf[8], buf[9]), twos(buf[10], buf[11]), twos(buf[12], buf[13]))

def to_g(r): return r / ACCEL_SENS

# ---------------- Hamming (7,4) ----------------
def hamming74_encode(bits4):
    # bits4: [d3,d2,d1,d0] MSB->LSB
    d3,d2,d1,d0 = bits4
    P1 = d3 ^ d2 ^ d0
    P2 = d3 ^ d1 ^ d0
    P4 = d2 ^ d1 ^ d0
    return [P1, P2, d3, P4, d2, d1, d0]  # 7 bits

def nibble_to_bits4(n):
    return [(n >> 3) & 1, (n >> 2) & 1, (n >> 1) & 1, n & 1]

def format_bits(bits):
    return ''.join(str(b) for b in bits)

# empaqueta un code7 (lista 7 bits) en un byte: code7[0]->bit6 ... code7[6]->bit0
def pack_code7_to_byte(code7):
    b = 0
    for i in range(7):
        b |= (code7[i] & 1) << (6 - i)
    return b

# ---------------- Raw TX (bit-bang) ----------------
def send_raw_bitstream(bits, bit_time_us=100):
    """
    Envía bits (lista de 0/1) por TX_RAW sin start/stop, MSB-first (bits[0] primero).
    bit_time_us: microsegundos por bit (ajusta para oscilloscopio).
    """
    # Asegurar pin bajo antes
    TX_RAW.value(0)
    time.sleep_us(10)
    for b in bits:
        TX_RAW.value(1 if b else 0)
        time.sleep_us(bit_time_us)
    # Dejar en 0 al final
    TX_RAW.value(0)

# ---------------- Programa principal ----------------
ema_x = 0.0
init = False
last_oled = time.ticks_ms()

# Parámetros de observación:
BIT_TIME_US = 80   # microsegundos por bit en raw stream -> ~12.5 kHz (ajusta según preferencia)

while True:
    axr,_,_,_,_,_ = read_raw()     # solo eje X crudo (signed 16-bit)
    ax_g = to_g(axr)

    # EMA solo para mostrar
    if not init:
        ema_x = ax_g
        init = True
    ema_x = ALPHA*ax_g + (1-ALPHA)*ema_x

    # --- dividir en 4 nibbles ---
    # Orden utilizado: A (LSB) , B, C, D (MSB)
    raw16 = axr & 0xFFFF
    A = raw16 & 0xF
    B = (raw16 >> 4) & 0xF
    C = (raw16 >> 8) & 0xF
    D = (raw16 >> 12) & 0xF
    nibbles = [A, B, C, D]

    # --- codificar cada nibble con Hamming(7,4) ---
    codes7 = []
    for n in nibbles:
        bits4 = nibble_to_bits4(n)
        code7 = hamming74_encode(bits4)    # [P1,P2,d3,P4,d2,d1,d0]
        codes7.append(code7)

    # --- concatenar para obtener 28 bits ---
    # Orden de concatenación: A' (7 bits) seguido de B', C', D' -> total 28 bits
    bits28 = []
    for code in codes7:
        bits28.extend(code)

    # Mostrar en OLED la concatenación (corta en 7+7+7+7)
    if time.ticks_diff(time.ticks_ms(), last_oled) > 100:
        last_oled = time.ticks_ms()
        oled.fill(0)
        oled.text("MPU6050 AX (16b)", 0, 0)
        oled.text("AX raw:%+6d" % axr, 0, 10)
        oled.text("AX g:%+5.2f" % ema_x, 0, 20)
        # Mostrar cada code7 y la cadena completa (si cabe)
        y = 32
        for i, c in enumerate(codes7):
            oled.text("N{}:{}".format(i, format_bits(c)), 0, y + i*8)
        # si cabe, mostrar los 28 bits (o por partes)
        oled.show()

    # --- Transmisión UART (para PC) ---
    # Enviamos: [0xAA][len_bits=28][b0][b1][b2][b3]
    # cada b = pack_code7_to_byte(code7) (7 bits en b6..b0)
    bytes_to_send = bytearray()
    for c in codes7:
        bytes_to_send.append(pack_code7_to_byte(c))

    frame = bytearray([0xAA, 28])
    frame.extend(bytes_to_send)
    START_PIN.value(1)
    uart.write(frame)
    START_PIN.value(0)

    # --- Transmisión RAW por GPIO (para osciloscopio) ---
    # Envía los 28 bits concatenados, MSB-first: bits28[0] -> primer pulso
    # bit_time_us configurable; si quieres ver bits lentos poner >= 100
    # Pulsamos START_PIN también para marcar inicio
    START_PIN.value(1)
    send_raw_bitstream(bits28, bit_time_us=BIT_TIME_US)
    START_PIN.value(0)

    # espera corta para no saturar
    time.sleep_ms(10)
