# Pico USB Precision Touchpad

Turn a salvaged laptop touchpad into a plug-and-play **USB touchpad** with a Raspberry Pi Pico.

Built for a **Synaptics TM-P3623** (I²C-HID, VID:PID `06CB:CE27`, as found in 2020s Acer laptops), but any I²C-HID precision touchpad should work with small changes.

The Pico presents itself as a real **Windows Precision Touchpad**, so the computer handles it like a laptop's built-in pad:

| Plugged into | What you get |
|---|---|
| **Linux** (KDE, GNOME), **Android**, ChromeOS | Native touchpad: all the OS's gestures (multi-finger swipes, pinch, smooth scrolling) and its touchpad settings. Tested on KDE Plasma 6.8 (Wayland). |
| **Windows 10/11** | Native Precision Touchpad (uses Microsoft's default certification blob, which Windows 10/11 accept). *Not yet tested.* |
| **macOS, iPadOS, BIOS, anything else** | Automatic fallback to a USB mouse with gestures done on the Pico: pointer with acceleration, physical click (bottom-right corner or two fingers = right click), tap-to-click (1/2/3 fingers = left/right/middle), two-finger scrolling in both directions, pinch → Cmd +/−. |

There's nothing to configure. The host decides: Windows and Linux switch the device into touchpad mode (HID feature report "Input Mode" = 3), and the Pico then passes the pad's finger reports straight through. A host that never does this gets the mouse.

## Hardware

- Raspberry Pi Pico (RP2040). For the enclosure, use a 51.2 x 21.3 mm USB-C Pico clone (see [Enclosure](#enclosure))
- Synaptics TM-P3623 touchpad with its 8-pin 0.5 mm FFC ribbon
- An 8-pin 0.5 mm FPC breakout board ("FPC-8P 0.5MM") and jumper wires

**No resistors needed.** The pad has no I²C pull-ups of its own, so the firmware uses the Pico's internal pull-ups.

### Wiring

Breakout pin numbers match the touchpad connector (pin 1 → pin 1).

| Breakout pin | Signal | Pico pin |
|---|---|---|
| 5 | GND | GND (physical pin 3) |
| 8 | VCC 3.3 V | **3V3 OUT** (physical pin 36). Not VBUS/VSYS, which are 5 V |
| 7 | I²C SDA | GP7 (physical pin 10) |
| 6 | I²C SCL | GP6 (physical pin 9) |
| 4 | INT (data ready, active low) | GP5 (physical pin 7) |
| 1, 2, 3 | not used | — |

> ⚠️ On a breadboard, make sure the breakout's 2×4 header doesn't put two pins in the same 5-hole strip.

## Firmware (Arduino, recommended)

`firmware/ptp-touchpad/` is a C++ sketch for the [arduino-pico](https://github.com/earlephilhower/arduino-pico) core with the Adafruit TinyUSB stack.

### Quick install

1. Hold **BOOTSEL** while plugging in the Pico. A drive called `RPI-RP2` appears.
2. Copy `ptp-touchpad.uf2` from the [latest release](../../releases/latest) onto it.

### Build it yourself

```bash
arduino-cli config add board_manager.additional_urls https://github.com/earlephilhower/arduino-pico/releases/download/global/package_rp2040_index.json
arduino-cli core update-index
arduino-cli core install rp2040:rp2040
arduino-cli compile --fqbn rp2040:rp2040:rpipico:usbstack=tinyusb firmware/ptp-touchpad
```

**One core patch is required.** Windows reads a 257-byte certification feature report, but the core's TinyUSB config limits HID control transfers to 64 bytes. In
`~/.arduino15/packages/rp2040/hardware/rp2040/<version>/libraries/Adafruit_TinyUSB_Arduino/src/arduino/ports/rp2040/tusb_config_rp2040.h`
change

```c
#define CFG_TUD_HID_EP_BUFSIZE 64
```

to `320`. The sketch refuses to compile (`#error`) until this is done.

The USB serial port prints a status line every 5 seconds, for example: `status: host mode 3 (native touchpad), reads …`.

### How it works

- **I²C:** software I²C at about 100 kHz on GP6/GP7, open-drain with internal pull-ups. The RP2040's hardware I²C can't use SDA=GP7/SCL=GP6 in that order. Clock stretching is supported.
- **Pad setup:** power on, reset, then switch the pad itself to multi-finger mode (`SET_REPORT` feature 4 = 3) and enable surface + button reporting (feature 6 = 3). The pad always runs in touchpad mode; the Pico decides what the host sees.
- **USB report descriptor:** our own mouse (report 2) and keyboard (report 9), followed by the pad's **own** touchpad and configuration collections, copied unchanged from its I²C-HID descriptor. Finger reports (report 3: 5 contacts, scan time, contact count, button) therefore pass through byte-for-byte. `tools/gen_descriptors.py` rebuilds `descriptors.h` from `docs/`.
- **Feature reports** answered by the Pico: contact count max / pad type (8), certification blob (7), input mode (4), selective reporting (6), latency mode (0x0D).

## CircuitPython version (simpler, Linux/macOS mouse only)

`circuitpython/` holds the earlier CircuitPython 10 implementation:
- `code.py` + `boot.py`: precision-touchpad mode decoded on the Pico into mouse movement, clicks, taps, two-finger scroll and pinch zoom (Ctrl+wheel). It also has keyboard-shortcut 3-finger swipes with per-OS shortcut profiles.
- `pio_i2c.py`: a fast I²C master on the RP2040 PIO using internal pull-ups (needs `adafruit_pioasm.py`, included, MIT, © Adafruit).
- `code-mousemode.py`: the simplest version, which uses the pad's built-in mouse mode.
- `pinfinder.py`: the script that identified this pad's pinout. It tries I²C and PS/2 on every pin pair. Useful for other unknown touchpads.

CircuitPython can't answer HID GET_FEATURE requests from Python, which is why the native precision-touchpad firmware is in C++.

## Enclosure

> [!IMPORTANT]
> The enclosure is made for a **USB-C Pico clone** (the common RP2040 boards with a USB-C port in place of micro-USB), not an official micro-USB Raspberry Pi Pico. The bay is sized for a 51.2 x 21.3 mm board with a 9.1 mm wide USB-C receptacle sticking 1.5 mm past the board edge. An official Pico's micro-USB won't line up with the slot. If your clone's size or connector differ, measure them and adjust `--usb-overhang` and the `PICO_*` values.

`enclosure/make_enclosure.py` generates a slim 3D-printable case with [manifold3d](https://github.com/elalish/manifold) (`pip install manifold3d numpy`):

- `enclosure-base.stl`: a wedge-shaped tray, 136 x 122 mm, 11.5 mm tall at the front and 18.9 mm at the back (with the bezel).
- `enclosure-bezel.stl`: the top frame, with 45° chamfers on its outer and window edges. It clamps the pad's edges and is held by six M3 x 6 mm ultra-thin flat-head screws (6 mm x 1 mm head) from underneath. Its pegs are 6 mm long and 7.2 mm thick. A ray-cast test checks the walls: 1.2 mm or more everywhere, except the 0.8 mm ring round each insert's mouth counterbore. Print it face-down.

The bezel pegs have holes for JLC3DP's M3 x 5.8 threaded inserts (their "M3\*5.8\*0.56" option): 3.8 mm wide and 7 mm deep, with a 5.6 x 0.8 mm counterbore at the mouth, so JLC3DP can fit the inserts. For other inserts, use `--insert-hole`, `--insert-depth`, `--insert-mouth` and `--insert-mouth-depth`.

The pad sits on a grid of support ribs, so it can't flex. The rear 40 % of the ribs touch the pad. The front ribs sit 0.4 mm lower, which leaves room for the click but stops the pad bending further. The click switch (SW1) is a membrane switch, so it rests on a solid printed pillar with a flat top parallel to the pad (no metal touching it). `--click-gap` raises or lowers it; a layer of tape on the pillar top also works. There are cut-outs under the controller chip and the FFC connector, plus a channel for the ribbon cable into the rear bay. The Pico clips into the rear bay with no screws. It rests on three support rails. To fit it, slide its USB end under two fixed lips, then press the far end down until three snap clips click over the board: one at the far end and one on each long side, over pins 15 and 26, which this project doesn't use. The hooks have a 45° top so it snaps in and a 30° underside so a firm pull takes it out again. Its USB-C connector pokes into a plug-shaped slot in the right wall. A 13 x 7.2 x 0.7 mm recess round the outside of the slot leaves room for a cable's moulded grip, so plugs seat fully. Trim the Pico's header pins to 2 mm or less (or remove them) and solder the wires straight to the breakout board.

`enclosure/pcbway-drawing.pdf` (made by `make_drawing.py`) is a 3-sheet drawing for ordering from any print service: insert positions and specs for the bezel, a table of holes, Pico clips and the USB port for the base, and an exploded assembly view with parts list. Our print is a Black Resin bezel on a Grey Resin base.

The defaults are caliper measurements of a TM-P3623 (115 x 80.22 x 1.66 mm board; 4 mm click switch 0.42 mm proud, centred 57.6 mm from the left and 5.34 mm from the front; ribbon connector 52 mm from the left and 34.22 mm from the back) and a USB-C Pico clone (connector 1.5 mm past the board edge). Adjust them for your parts:

```bash
python3 enclosure/make_enclosure.py --pad-w 115 --pad-d 80.22 --pad-t 1.66 --sw-x 57.6 --sw-y 5.34 --conn-x 52 --conn-y 34.22 --usb-overhang 1.5
```

## Reference data

- `docs/report-descriptor.bin`: the TM-P3623's 665-byte I²C-HID report descriptor (HID descriptor at register 0x0020; report descriptor at 0x0021, input 0x0024, command 0x0022, data 0x0023).
- `docs/ptphqa-default-blob.bin`: Microsoft's default certification blob, from [Windows Precision Touchpad Required HID Top-Level Collections](https://learn.microsoft.com/windows-hardware/design/component-guidelines/touchpad-windows-precision-touchpad-collection).

## Licence

MIT, see [LICENSE](LICENSE). `circuitpython/adafruit_pioasm.py` is © Adafruit Industries, MIT.
