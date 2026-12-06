# Fast I2C master on the RP2040's PIO, using the pins' internal pull-ups
# (the touchpad has no pull-up resistors, and its SDA/SCL are on GP7/GP6,
# which the hardware I2C blocks can't use in that order).
import array
import rp2pio
import memorymap
import microcontroller
import adafruit_pioasm

# Shift one 9-bit I2C "slot" (8 data bits + ACK) per FIFO word.
# Each OSR bit is a "drive SDA low" flag; the sampled SDA bits go back via ISR.
_BYTE = adafruit_pioasm.Program("""
.side_set 1 opt pindirs
    pull block                     ; no side-set here: while this waits,
    set x, 8                       ; injected START/STOP control SCL
bit:
    out pindirs, 1          side 1 [2]
    nop                     side 0 [2]
    wait 1 gpio {scl}
    in pins, 1                     [1]
    jmp x-- bit             side 1
    push block
""".replace("{scl}", "6"))


def _asm(src):
    return adafruit_pioasm.assemble(".side_set 1 opt pindirs\n" + src)


# SDA high + SCL high, then SDA low (START); then SCL low
_START = _asm("set pindirs, 0 side 0 [7]\nset pindirs, 1 [7]\nnop side 1 [7]")
# SDA low while SCL low, SCL high, then SDA high (STOP)
_STOP = _asm("set pindirs, 1 side 1 [7]\nnop side 0 [7]\nset pindirs, 0 [7]")


class PioI2C:
    def __init__(self, sda, scl, sda_num, scl_num, frequency=1_400_000):
        self.sm = rp2pio.StateMachine(
            _BYTE.assembled,
            frequency=frequency,          # ~14 cycles per bit -> ~100 kHz I2C (weak internal pull-ups)
            first_out_pin=sda, out_pin_count=1,
            first_in_pin=sda, in_pin_count=1,
            first_set_pin=sda, set_pin_count=1,
            first_sideset_pin=scl,
            initial_out_pin_state=0, initial_out_pin_direction=0,
            initial_set_pin_state=0, initial_set_pin_direction=0,
            initial_sideset_pin_state=0, initial_sideset_pin_direction=0,
            out_shift_right=False, in_shift_right=False,
            pull_in_pin_up=1,
            **_BYTE.pio_kwargs,
        )
        # Internal pull-ups on both lines (PADS_BANK0: PUE bit 3, PDE bit 2).
        pads = memorymap.AddressRange(start=0x4001C000, length=0x80)
        for gp in (sda_num, scl_num):
            o = 4 + 4 * gp
            v = int.from_bytes(pads[o:o + 4], "little")
            pads[o:o + 4] = ((v | 0x08 | 0x40) & ~0x04).to_bytes(4, "little")
        self._out = array.array("L", [0] * 70)
        self._in = array.array("L", [0] * 70)
        self.sm.run(_STOP)

    def _slots(self, n):
        out = memoryview(self._out)[:n]
        inp = memoryview(self._in)[:n]
        self.sm.write_readinto(out, inp)
        return inp

    def write(self, addr, data):
        """START, address+write, data bytes, STOP. Returns True if ACKed."""
        bs = bytes([addr << 1]) + bytes(data)
        for i, b in enumerate(bs):
            self._out[i] = ((~b & 0xFF) << 1) << 23   # ack slot: release
        self.sm.run(_START)
        r = self._slots(len(bs))
        self.sm.run(_STOP)
        return not (r[0] & 1)

    def read_report(self, addr):
        """I2C-HID input report: returns bytes after the 2-byte length, or None."""
        self._out[0] = ((~((addr << 1) | 1) & 0xFF) << 1) << 23
        self._out[1] = 1 << 23          # data released, ACK
        self._out[2] = 1 << 23
        self.sm.run(_START)
        r = self._slots(3)
        if r[0] & 1:
            self.sm.run(_STOP)
            return None
        length = (r[1] >> 1) | ((r[2] >> 1) << 8)
        n = length - 2
        if n <= 0 or n > 62:
            self._out[0] = 0            # read one more byte with NACK to end cleanly
            self._slots(1)
            self.sm.run(_STOP)
            return None
        for i in range(n):
            self._out[i] = (1 << 23) if i < n - 1 else 0
        r = self._slots(n)
        self.sm.run(_STOP)
        return bytes((r[i] >> 1) & 0xFF for i in range(n))
