# Synaptics TM-P3623 (I2C-HID, 06CB:CE27) -> USB mouse, CircuitPython on a Raspberry Pi Pico.
#
# Wiring (breakout pin -> Pico):  5 GND -> GND,  8 VCC -> 3V3,
#   7 SDA -> GP7,  6 SCL -> GP6,  4 INT -> GP5   (pins 1-3 unused)
#
# The touchpad has no I2C pull-up resistors, so this uses software I2C with the
# Pico's internal pull-ups. The pad starts in "mouse mode" and sends report 2:
# [buttons, dx, dy], which is passed straight on as a USB mouse.
import time
import board
import digitalio
import usb_hid
from adafruit_hid.mouse import Mouse

ADDR = 0x2C
REG_CMD = 0x0022
REG_INPUT = 0x0024

UP = digitalio.Pull.UP
SDA = digitalio.DigitalInOut(board.GP7)
SCL = digitalio.DigitalInOut(board.GP6)
INT = digitalio.DigitalInOut(board.GP5)
INT.switch_to_input(pull=UP)
LED = digitalio.DigitalInOut(board.LED)
LED.switch_to_output(False)


def rel(p):
    p.switch_to_input(pull=UP)


def low(p):
    p.switch_to_output(value=False)


def scl_high():
    rel(SCL)
    for _ in range(200):  # wait if the touchpad stretches the clock
        if SCL.value:
            return


def start():
    rel(SDA)
    scl_high()
    low(SDA)
    low(SCL)


def stop():
    low(SDA)
    scl_high()
    rel(SDA)


def wbyte(b):
    for i in range(7, -1, -1):
        if (b >> i) & 1:
            rel(SDA)
        else:
            low(SDA)
        scl_high()
        low(SCL)
    rel(SDA)
    scl_high()
    ack = not SDA.value
    low(SCL)
    return ack


def rbyte(last):
    rel(SDA)
    v = 0
    for _ in range(8):
        scl_high()
        v = (v << 1) | SDA.value
        low(SCL)
    if last:
        rel(SDA)
    else:
        low(SDA)
    scl_high()
    low(SCL)
    rel(SDA)
    return v


def write(data):
    start()
    ok = wbyte(ADDR << 1)
    if ok:
        for b in data:
            wbyte(b)
    stop()
    return ok


def read_input():
    """Read one input report: returns (report_id, payload) or None."""
    start()
    if not wbyte((ADDR << 1) | 1):
        stop()
        return None
    length = rbyte(False) | (rbyte(False) << 8)
    if length <= 2 or length > 64:
        rbyte(True)
        stop()
        return None
    body = bytearray(length - 2)
    for i in range(length - 2):
        body[i] = rbyte(i == length - 3)
    stop()
    return body[0], body[1:]


def init_pad():
    rel(SDA)
    rel(SCL)
    time.sleep(0.05)
    write(bytes([REG_CMD & 0xFF, REG_CMD >> 8, 0x00, 0x08]))  # SET_POWER ON
    write(bytes([REG_CMD & 0xFF, REG_CMD >> 8, 0x00, 0x01]))  # RESET
    for _ in range(50):  # the reset answer arrives as a zero-length report
        if not INT.value:
            read_input()
            break
        time.sleep(0.01)


def s8(v):
    return v - 256 if v > 127 else v


mouse = None
while mouse is None:
    try:
        mouse = Mouse(usb_hid.devices)
    except Exception:
        time.sleep(0.5)

init_pad()
print("touchpad ready")
buttons = 0
last_report = time.monotonic()

while True:
    if not INT.value:
        r = read_input()
        if r:
            rid, p = r
            if rid == 2 and len(p) >= 3:
                b = p[0] & 0x03
                dx, dy = s8(p[1]), s8(p[2])
                if b != buttons:
                    for bit, name in ((1, Mouse.LEFT_BUTTON), (2, Mouse.RIGHT_BUTTON)):
                        if (b ^ buttons) & bit:
                            (mouse.press if b & bit else mouse.release)(name)
                    buttons = b
                if dx or dy:
                    mouse.move(dx, dy)
                LED.value = not LED.value
            last_report = time.monotonic()
    elif time.monotonic() - last_report > 30:
        # No reports for a while: make sure the pad is still powered on.
        write(bytes([REG_CMD & 0xFF, REG_CMD >> 8, 0x00, 0x08]))
        last_report = time.monotonic()
