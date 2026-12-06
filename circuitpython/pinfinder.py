# Touchpad pin finder for CircuitPython on the Raspberry Pi Pico.
# Breakout pin 5 = GND, pin 8 = 3V3. The other six pins go to GP2..GP7.
# Prints which pins look like I2C (SDA/SCL), an interrupt line, or PS/2.
import time
import board
import digitalio

PADS = {1: board.GP2, 2: board.GP3, 3: board.GP4, 4: board.GP5, 6: board.GP6, 7: board.GP7}
io = {n: digitalio.DigitalInOut(p) for n, p in PADS.items()}


def release(n):
    io[n].switch_to_input(pull=digitalio.Pull.UP)


def low(n):
    io[n].switch_to_output(value=False)


def all_released():
    for n in io:
        release(n)


def idle_levels():
    out = {}
    for n, d in io.items():
        d.switch_to_input(pull=digitalio.Pull.UP)
        time.sleep(0.002)
        up = d.value
        d.switch_to_input(pull=digitalio.Pull.DOWN)
        time.sleep(0.002)
        down = d.value
        out[n] = "driven HIGH" if up and down else "driven LOW" if not up and not down else "floating"
    all_released()
    return out


# --- slow bit-banged I2C using the Pico's internal pull-ups -----------------
def i2c_probe(sda, scl, addr):
    def bit(v):
        (release if v else low)(sda)
        release(scl)
        time.sleep(0.00005)
        low(scl)

    release(sda); release(scl); time.sleep(0.0002)
    if not (io[sda].value and io[scl].value):
        return False
    low(sda); time.sleep(0.00005); low(scl)          # START
    b = (addr << 1)                                    # write
    for i in range(7, -1, -1):
        bit((b >> i) & 1)
    release(sda); release(scl); time.sleep(0.00005)    # ACK clock
    ack = not io[sda].value
    low(scl); low(sda); time.sleep(0.00005)
    release(scl); time.sleep(0.00005); release(sda)    # STOP
    return ack


def i2c_scan(sda, scl):
    found = []
    for a in range(0x08, 0x78):
        if i2c_probe(sda, scl, a):
            found.append(a)
    all_released()
    # Lines stuck low or a bus where every address "answers" is not I2C
    return found if 0 < len(found) < 20 else []


# --- PS/2: ask the pad to talk (host request-to-send) and look for clocking ---
def ps2_activity(clk, data):
    all_released(); time.sleep(0.005)
    low(clk); time.sleep(0.0002)
    low(data); release(clk)                           # request to send
    edges = {n: 0 for n in io}
    last = {n: io[n].value for n in io}
    t_end = time.monotonic() + 0.05
    while time.monotonic() < t_end:
        for n in io:
            if n == data:
                continue
            v = io[n].value
            if v != last[n]:
                edges[n] += 1
                last[n] = v
    all_released()
    return edges[clk]


while True:
    print("\n=== touchpad pin finder ===")
    for n, s in idle_levels().items():
        print("breakout pin", n, ":", s)

    print("-- I2C scan (every pin pair) --")
    any_i2c = False
    for sda in io:
        for scl in io:
            if sda != scl:
                f = i2c_scan(sda, scl)
                if f:
                    any_i2c = True
                    print("I2C FOUND: SDA=pin", sda, "SCL=pin", scl, "addresses", [hex(a) for a in f])
    if not any_i2c:
        print("no I2C device answered")

    print("-- PS/2 test (every pin pair) --")
    any_ps2 = False
    for clk in io:
        for data in io:
            if clk != data:
                e = ps2_activity(clk, data)
                if e >= 10:
                    any_ps2 = True
                    print("PS/2 FOUND: CLOCK=pin", clk, "DATA=pin", data, "(", e, "clock edges )")
    if not any_ps2:
        print("no PS/2 clocking seen")
    print("=== done, repeating in 15 s ===")
    time.sleep(15)
