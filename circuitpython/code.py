# Synaptics TM-P3623 (I2C-HID precision touchpad, 06CB:CE27) -> USB mouse
# CircuitPython on a Raspberry Pi Pico.
#
# Wiring (breakout pin -> Pico):  5 GND -> GND,  8 VCC -> 3V3,
#   7 SDA -> GP7,  6 SCL -> GP6,  4 INT -> GP5   (pins 1-3 unused)
#
# The pad is switched into its multi-finger "precision touchpad" mode and the
# Pico turns the raw finger positions into pointer movement, clicks and scrolling:
#   1 finger move ........ pointer          tap 1 finger ...... left click
#   2 fingers move ....... scroll (both ways) tap 2 fingers ..... right click
#   press the pad ........ left click         tap 3 fingers ..... middle click
#   press with 2 fingers, or in the bottom-right corner ...... right click
#   2-finger pinch ....... zoom                3-finger swipe left/right .. switch desktop
#   3-finger swipe up .... overview            3-finger swipe down ........ show desktop
import time
import board
import digitalio
import usb_hid
from adafruit_hid.keyboard import Keyboard
from adafruit_hid.keycode import Keycode as K
from pio_i2c import PioI2C

# ---------------------------------------------------------------- settings
POINTER_SPEED = 0.55      # base speed
POINTER_ACCEL = 0.045     # extra speed for fast swipes
NATURAL_SCROLL = True     # content follows your fingers (like phones, Windows/macOS default)
SCROLL_STEP = 28          # pad units of finger travel per scroll step (smaller = faster)
TAP_TIME = 0.18           # seconds: longer touches are not taps
TAP_MOVE = 45             # pad units a tap may wander (about 4 mm)
TAP_TO_CLICK = True
SWIPE_DIST = 180          # pad units a 3-finger swipe must travel (about 15 mm)
ZOOM_STEP = 45            # pad units of pinch per zoom step (smaller = faster)

# Which computer the gestures are for: "kde", "windows", "mac" or "gnome"
SYSTEM = "kde"
SHORTCUTS = {
    #           desktop to the right,       to the left,                 swipe up (overview),  swipe down
    "kde":     ((K.CONTROL, K.GUI, K.RIGHT_ARROW), (K.CONTROL, K.GUI, K.LEFT_ARROW), (K.GUI, K.W), (K.GUI, K.D)),
    "windows": ((K.CONTROL, K.GUI, K.RIGHT_ARROW), (K.CONTROL, K.GUI, K.LEFT_ARROW), (K.GUI, K.TAB), (K.GUI, K.D)),
    "mac":     ((K.CONTROL, K.RIGHT_ARROW), (K.CONTROL, K.LEFT_ARROW), (K.CONTROL, K.UP_ARROW), (K.CONTROL, K.DOWN_ARROW)),
    "gnome":   ((K.GUI, K.PAGE_DOWN), (K.GUI, K.PAGE_UP), (K.GUI, K.A), (K.GUI, K.H)),
}

ADDR = 0x2C
X_MAX, Y_MAX = 0x545, 0x3A1   # from the pad's report descriptor

# ---------------------------------------------------------------- hardware
INT = digitalio.DigitalInOut(board.GP5)
INT.switch_to_input(pull=digitalio.Pull.UP)
LED = digitalio.DigitalInOut(board.LED)
LED.switch_to_output(False)

i2c = PioI2C(board.GP7, board.GP6, 7, 6)
mouse = None
for dev in usb_hid.devices:
    if dev.usage_page == 0x01 and dev.usage == 0x02:
        mouse = dev
report = bytearray(5)  # buttons, x, y, wheel, pan
keyboard = None
try:
    keyboard = Keyboard(usb_hid.devices)
except Exception:
    pass


def keys(combo):
    if keyboard:
        try:
            keyboard.send(*combo)
        except OSError:
            pass


def zoom(steps):
    """Pinch: Ctrl + scroll wheel (Cmd +/- on a Mac) zooms browsers, viewers, editors."""
    if not keyboard or not steps:
        return
    try:
        if SYSTEM == "mac":
            for _ in range(abs(steps)):
                keyboard.send(K.GUI, K.EQUALS if steps > 0 else K.MINUS)
        else:
            keyboard.press(K.CONTROL)
            send(held, 0, 0, clamp127(steps))
            keyboard.release_all()
    except OSError:
        pass


def send(buttons, dx=0, dy=0, wheel=0, pan=0):
    report[0] = buttons
    report[1] = dx & 0xFF
    report[2] = dy & 0xFF
    report[3] = wheel & 0xFF
    report[4] = pan & 0xFF
    try:
        mouse.send_report(report, 2)
    except OSError:
        pass  # host not ready (asleep, unplugged)


def clamp127(v):
    return -127 if v < -127 else 127 if v > 127 else v


def init_pad():
    i2c.write(ADDR, [0x22, 0x00, 0x00, 0x08])        # SET_POWER ON
    i2c.write(ADDR, [0x22, 0x00, 0x00, 0x01])        # RESET
    for _ in range(100):                             # reset answer
        if not INT.value:
            i2c.read_report(ADDR)
            break
        time.sleep(0.005)
    # SET_REPORT feature 4 (Input Mode) = 3: multi-finger touchpad reports
    i2c.write(ADDR, [0x22, 0x00, 0x34, 0x03, 0x23, 0x00, 0x04, 0x00, 0x04, 0x03])
    # SET_REPORT feature 6 = 3: surface and button reporting on
    i2c.write(ADDR, [0x22, 0x00, 0x36, 0x03, 0x23, 0x00, 0x04, 0x00, 0x06, 0x03])


def parse(p):
    """Report 3 -> ({contact_id: (x, y)}, physical_button)."""
    fingers = {}
    for i in range(5):
        o = 1 + 5 * i
        flags = p[o]
        if flags & 0x02 and flags & 0x01:            # tip switch + confidence (not a palm)
            fingers[(flags >> 2) & 0x07] = (p[o + 1] | p[o + 2] << 8, p[o + 3] | p[o + 4] << 8)
    return fingers, p[29] & 1 if len(p) > 29 else 0


# ---------------------------------------------------------------- gesture state
last = {}            # finger positions from the previous report
touch_start = 0.0
touch_max = 0
touch_travel = 0
button_used = False
held = 0             # USB button bits currently held because the pad is pressed
frac_x = frac_y = frac_w = frac_p = frac_z = 0.0
two_mode = None      # None (deciding), "scroll" or "pinch" for the current 2-finger touch
two_pinch = two_slide = 0.0
three_x = three_y = 0.0
three_done = False


def spread(f, ids):
    (x1, y1), (x2, y2) = f[ids[0]], f[ids[1]]
    return ((x1 - x2) ** 2 + (y1 - y2) ** 2) ** 0.5


def pointer_move(dx, dy):
    global frac_x, frac_y
    speed = (dx * dx + dy * dy) ** 0.5
    gain = POINTER_SPEED * (1 + POINTER_ACCEL * speed)
    if gain > 3.0:
        gain = 3.0
    fx = dx * gain + frac_x
    fy = dy * gain + frac_y
    ix, iy = int(fx), int(fy)
    frac_x, frac_y = fx - ix, fy - iy
    return clamp127(ix), clamp127(iy)


def handle(p):
    global last, touch_start, touch_max, touch_travel, button_used, held
    global frac_x, frac_y, frac_w, frac_p, frac_z
    global two_mode, two_pinch, two_slide, three_x, three_y, three_done
    fingers, pressed = parse(p)
    n = len(fingers)
    now = time.monotonic()

    # --- touch bookkeeping for taps
    if n and not last:
        touch_start, touch_max, touch_travel, button_used = now, 0, 0, False
    touch_max = max(touch_max, n)

    # --- physical click (clickpad)
    if pressed and not held:
        right = n >= 2
        if n == 1:
            (x, y), = fingers.values()
            right = x > X_MAX * 0.6 and y > Y_MAX * 0.8   # bottom-right corner
        held = 2 if right else 1
        button_used = True
        send(held)
    elif not pressed and held:
        held = 0
        send(0)

    # --- movement: compare the same fingers as last time
    common = [c for c in fingers if c in last]
    dx = dy = 0
    if common:
        if n == 1 or held:
            # pointer: the finger that moved most (a resting thumb on the click is ignored)
            best = 0
            for c in common:
                mx = fingers[c][0] - last[c][0]
                my = fingers[c][1] - last[c][1]
                if abs(mx) + abs(my) >= best:
                    best, dx, dy = abs(mx) + abs(my), mx, my
            touch_travel += abs(dx) + abs(dy)
            mx, my = pointer_move(dx, dy)
            if mx or my:
                send(held, mx, my)
        elif n == 2 and len(common) == 2:
            sx = sum(fingers[c][0] - last[c][0] for c in common) / 2
            sy = sum(fingers[c][1] - last[c][1] for c in common) / 2
            dd = spread(fingers, common) - spread(last, common)
            touch_travel += abs(sx) + abs(sy) + abs(dd)
            if two_mode is None:            # decide: fingers sliding together, or apart/together?
                two_pinch += dd
                two_slide += abs(sx) + abs(sy)
                if abs(two_pinch) > 40 and abs(two_pinch) > two_slide * 0.7:
                    two_mode = "pinch"
                elif two_slide > 25:
                    two_mode = "scroll"
            if two_mode == "pinch":
                frac_z += dd / ZOOM_STEP
                z = int(frac_z)
                frac_z -= z
                zoom(z)
            sign = 1 if NATURAL_SCROLL else -1
            if two_mode != "scroll":
                sx = sy = 0
            frac_w += sign * sy / SCROLL_STEP
            frac_p -= sign * sx / SCROLL_STEP
            w, pn = int(frac_w), int(frac_p)
            frac_w -= w
            frac_p -= pn
            if w or pn:
                send(held, 0, 0, clamp127(w), clamp127(pn))
        else:
            mx = sum(fingers[c][0] - last[c][0] for c in common) / len(common)
            my = sum(fingers[c][1] - last[c][1] for c in common) / len(common)
            touch_travel += abs(mx) + abs(my)
            if n == 3 and len(common) == 3 and not three_done:
                three_x += mx
                three_y += my
                right, left, up, down = SHORTCUTS.get(SYSTEM, SHORTCUTS["kde"])
                if abs(three_x) > SWIPE_DIST and abs(three_x) > abs(three_y):
                    # content follows the fingers: swipe left -> desktop on the right
                    keys(right if three_x < 0 else left)
                    three_done = True
                elif abs(three_y) > SWIPE_DIST:
                    keys(up if three_y < 0 else down)
                    three_done = True
    if n != len(last):
        frac_x = frac_y = frac_z = 0.0
        two_mode, two_pinch, two_slide = None, 0.0, 0.0
        if n < 3:
            three_x = three_y = 0.0
            three_done = False

    # --- all fingers lifted: was it a tap?
    if not n and last:
        frac_w = frac_p = 0.0
        if (TAP_TO_CLICK and not button_used and now - touch_start < TAP_TIME
                and touch_travel < TAP_MOVE * touch_max):
            b = {1: 1, 2: 2, 3: 4}.get(touch_max, 0)
            if b:
                send(b)
                send(0)
    last = fingers


# ---------------------------------------------------------------- main loop
while mouse is None:
    print("no USB mouse device: boot.py did not run, unplug and replug the Pico")
    time.sleep(2)

init_pad()
print("touchpad ready (precision mode)")
idle_since = time.monotonic()
while True:
    if not INT.value:
        p = i2c.read_report(ADDR)
        if p and p[0] == 3 and len(p) >= 30:
            handle(p)
            LED.value = bool(last) or bool(held)
        idle_since = time.monotonic()
    elif time.monotonic() - idle_since > 20:
        # Long silence: make sure the pad is awake and still in touchpad mode
        # (it falls back to mouse mode if it ever resets itself).
        init_pad()
        idle_since = time.monotonic()
