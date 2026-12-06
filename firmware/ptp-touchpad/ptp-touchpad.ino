// Synaptics TM-P3623 (I2C-HID precision touchpad, 06CB:CE27) -> USB, on a Raspberry Pi Pico.
//
// The Pico presents itself as a real Windows Precision Touchpad (plus a mouse):
//  * Windows and Linux switch it into touchpad mode (feature report 4 = 3) and get the
//    pad's raw finger reports, so ALL gestures are native: swipes, pinch, OS settings.
//  * Anything that never switches it (macOS, iPadOS, BIOS...) gets a plain mouse, with
//    pointer, clicks, tap-to-click, two-finger scroll and pinch done here on the Pico.
//
// Wiring (breakout pin -> Pico):  5 GND -> GND,  8 VCC -> 3V3,
//   7 SDA -> GP7,  6 SCL -> GP6,  4 INT -> GP5   (pins 1-3 unused)
//
// Build: arduino-cli compile --fqbn rp2040:rp2040:rpipico:usbstack=tinyusb
// (needs CFG_TUD_HID_EP_BUFSIZE >= 258 in the TinyUSB config for the 257-byte blob report)

#include <Adafruit_TinyUSB.h>
#include "descriptors.h"
#include "types.h"

#if CFG_TUD_HID_EP_BUFSIZE < 258
#error "Raise CFG_TUD_HID_EP_BUFSIZE to 320 in Adafruit_TinyUSB_Arduino/src/arduino/ports/rp2040/tusb_config_rp2040.h"
#endif

// ---------------------------------------------------------------- settings (mouse fallback)
static const float POINTER_SPEED = 0.55f;   // base speed
static const float POINTER_ACCEL = 0.045f;  // extra speed for fast swipes
// Fallback mode is mostly macOS/iPadOS, which flip the wheel themselves when their
// "natural scrolling" is on (the default), so send classic wheel directions here.
static const bool NATURAL_SCROLL = false;
static const float SCROLL_STEP = 28;        // pad units per scroll step
static const float ZOOM_STEP = 45;          // pad units of pinch per zoom step
static const uint32_t TAP_MS = 180;
static const int TAP_MOVE = 45;

// ---------------------------------------------------------------- pins / pad
static const uint PIN_SDA = 7, PIN_SCL = 6, PIN_INT = 5;
static const uint8_t ADDR = 0x2C;
static const int X_MAX = 0x545, Y_MAX = 0x3A1;

enum : uint8_t { RID_MOUSE = 2, RID_TOUCH = 3, RID_MODE = 4, RID_SELECT = 6, RID_BLOB = 7,
                 RID_CAPS = 8, RID_KEYBOARD = 9, RID_LATENCY = 0x0D };

Adafruit_USBD_HID usb_hid;

static volatile uint8_t hostInputMode = 0;     // 0 = mouse, 3 = touchpad (set by the host)
static volatile uint8_t hostSelective = 3;     // bit0 surface on, bit1 button on
static volatile uint8_t hostLatency = 0;
static uint8_t padCaps = 0x05;                  // contact count max 5, pad type 0 (clickpad)

// ================================================================ software I2C (~100 kHz)
// The pad has no pull-up resistors, so the lines use the Pico's internal pull-ups and are
// driven open-drain: "release" = input (pulled high), "low" = output driving 0.
static inline void sdaLow() { gpio_set_dir(PIN_SDA, GPIO_OUT); }
static inline void sdaRel() { gpio_set_dir(PIN_SDA, GPIO_IN); }
static inline void sclLow() { gpio_set_dir(PIN_SCL, GPIO_OUT); }
static inline void dly() { busy_wait_us_32(4); }
static void sclRel() {
  gpio_set_dir(PIN_SCL, GPIO_IN);
  uint32_t t = time_us_32();
  while (!gpio_get(PIN_SCL) && time_us_32() - t < 2000) {}  // clock stretching
  dly();
}
static void i2cInit() {
  for (uint p : {PIN_SDA, PIN_SCL}) {
    gpio_init(p);
    gpio_put(p, 0);
    gpio_set_dir(p, GPIO_IN);
    gpio_pull_up(p);
  }
}
static void i2cStart() { sdaRel(); sclRel(); sdaLow(); dly(); sclLow(); dly(); }
static void i2cStop() { sdaLow(); dly(); sclRel(); sdaRel(); dly(); }
static bool i2cWrite8(uint8_t b) {
  for (int i = 7; i >= 0; i--) {
    if (b & (1 << i)) sdaRel(); else sdaLow();
    dly();
    sclRel();
    sclLow();
  }
  sdaRel(); dly();
  sclRel();
  bool ack = !gpio_get(PIN_SDA);
  sclLow();
  return ack;
}
static uint8_t i2cRead8(bool last) {
  uint8_t v = 0;
  sdaRel();
  for (int i = 0; i < 8; i++) {
    dly();
    sclRel();
    v = (v << 1) | gpio_get(PIN_SDA);
    sclLow();
  }
  if (last) sdaRel(); else sdaLow();
  dly();
  sclRel();
  sclLow();
  sdaRel();
  return v;
}
static bool padWrite(const uint8_t* d, size_t n) {
  i2cStart();
  bool ok = i2cWrite8(ADDR << 1);
  for (size_t i = 0; ok && i < n; i++) ok = i2cWrite8(d[i]);
  i2cStop();
  return ok;
}
// Read one I2C-HID input report (without the 2-byte length). Returns its length, 0 if none.
static int padRead(uint8_t* buf, int max) {
  i2cStart();
  if (!i2cWrite8((ADDR << 1) | 1)) { i2cStop(); return 0; }
  int len = i2cRead8(false) | (i2cRead8(false) << 8);
  int n = len - 2;
  if (n <= 0 || n > max) { i2cRead8(true); i2cStop(); return 0; }
  for (int i = 0; i < n; i++) buf[i] = i2cRead8(i == n - 1);
  i2cStop();
  return n;
}

// Returns true if the pad acknowledged every command (false = not powered up / not answering yet).
static bool padInit(bool reset) {
  const uint8_t powerOn[] = {0x22, 0x00, 0x00, 0x08};
  const uint8_t doReset[] = {0x22, 0x00, 0x00, 0x01};
  const uint8_t modeTouch[] = {0x22, 0x00, 0x34, 0x03, 0x23, 0x00, 0x04, 0x00, RID_MODE, 0x03};
  const uint8_t selectAll[] = {0x22, 0x00, 0x36, 0x03, 0x23, 0x00, 0x04, 0x00, RID_SELECT, 0x03};
  if (!padWrite(powerOn, sizeof powerOn)) return false;
  if (reset) {
    padWrite(doReset, sizeof doReset);
    uint8_t tmp[64];
    for (int i = 0; i < 100; i++) {
      if (!gpio_get(PIN_INT)) { padRead(tmp, sizeof tmp); break; }
      delay(5);
    }
  }
  // The pad always runs in touchpad mode; the Pico decides what the host gets.
  bool ok = padWrite(modeTouch, sizeof modeTouch);
  ok = padWrite(selectAll, sizeof selectAll) && ok;
  return ok;
}

// ================================================================ USB feature reports
static uint16_t getReport(uint8_t id, hid_report_type_t type, uint8_t* buf, uint16_t reqlen) {
  if (type != HID_REPORT_TYPE_FEATURE || reqlen == 0) return 0;
  switch (id) {
    case RID_CAPS: buf[0] = padCaps; return 1;
    case RID_LATENCY: buf[0] = hostLatency; return 1;
    case RID_MODE: buf[0] = hostInputMode; return 1;
    case RID_SELECT: buf[0] = hostSelective; return 1;
    case RID_BLOB: {
      uint16_t n = reqlen < sizeof PTP_BLOB ? reqlen : sizeof PTP_BLOB;
      memcpy(buf, PTP_BLOB, n);
      return n;
    }
  }
  return 0;
}

static void setReport(uint8_t id, hid_report_type_t type, const uint8_t* buf, uint16_t len) {
  if (type != HID_REPORT_TYPE_FEATURE || len == 0) return;
  // TinyUSB normally strips the report ID; be safe if it didn't.
  if (len >= 2 && buf[0] == id) { buf++; len--; }
  switch (id) {
    case RID_MODE: hostInputMode = buf[0]; break;
    case RID_SELECT: hostSelective = buf[0]; break;
    case RID_LATENCY: hostLatency = buf[0]; break;
  }
}

static void send(uint8_t id, const void* data, uint8_t len) {
  uint32_t t = millis();
  while (!usb_hid.ready() && millis() - t < 20) delay(0);
  if (usb_hid.ready()) usb_hid.sendReport(id, data, len);
}

// ================================================================ mouse fallback gestures

static Finger cur[8], prev[8];
static int prevCount = 0;
static uint32_t touchStart = 0;
static int touchMax = 0;
static float touchTravel = 0;
static bool buttonUsed = false;
static uint8_t held = 0;
static float fracX = 0, fracY = 0, fracW = 0, fracP = 0, fracZ = 0;
enum TwoMode { TWO_UNDECIDED, TWO_SCROLL, TWO_PINCH };
static TwoMode twoMode = TWO_UNDECIDED;
static float twoPinch = 0, twoSlide = 0;

static int8_t clamp127(int v) { return v < -127 ? -127 : v > 127 ? 127 : v; }

static void mouseSend(uint8_t buttons, int dx = 0, int dy = 0, int wheel = 0, int pan = 0) {
  int8_t r[5] = {(int8_t)buttons, clamp127(dx), clamp127(dy), clamp127(wheel), clamp127(pan)};
  send(RID_MOUSE, r, sizeof r);
}

static void keySend(uint8_t mods, uint8_t key) {
  uint8_t r[8] = {mods, 0, key, 0, 0, 0, 0, 0};
  send(RID_KEYBOARD, r, sizeof r);
  memset(r, 0, sizeof r);
  send(RID_KEYBOARD, r, sizeof r);
}

static void zoom(int steps) {  // Cmd+= / Cmd+- (macOS, iPadOS browsers and apps)
  for (int i = 0; i < abs(steps); i++) keySend(0x08 /*GUI*/, steps > 0 ? 0x2E /*=*/ : 0x2D /*-*/);
}

static float spread(const Finger* f, int a, int b) {
  float dx = f[a].x - f[b].x, dy = f[a].y - f[b].y;
  return sqrtf(dx * dx + dy * dy);
}

static void mouseGestures(const uint8_t* p) {
  memset(cur, 0, sizeof cur);
  int n = 0;
  for (int i = 0; i < 5; i++) {
    const uint8_t* f = p + 1 + 5 * i;
    if ((f[0] & 0x03) == 0x03) {             // tip switch + confidence (not a palm)
      int id = (f[0] >> 2) & 7;
      cur[id] = {true, f[1] | f[2] << 8, f[3] | f[4] << 8};
      n++;
    }
  }
  bool pressed = p[29] & 1;
  uint32_t now = millis();

  if (n && !prevCount) { touchStart = now; touchMax = 0; touchTravel = 0; buttonUsed = false; }
  if (n > touchMax) touchMax = n;

  // physical click
  if (pressed && !held) {
    bool right = n >= 2;
    if (n == 1)
      for (auto& f : cur) if (f.on) right = f.x > X_MAX * 0.6f && f.y > Y_MAX * 0.8f;
    held = right ? 2 : 1;
    buttonUsed = true;
    mouseSend(held);
  } else if (!pressed && held) {
    held = 0;
    mouseSend(0);
  }

  int common[8], nc = 0;
  for (int i = 0; i < 8; i++) if (cur[i].on && prev[i].on) common[nc++] = i;

  if (nc) {
    if (n == 1 || held) {
      int best = -1, dx = 0, dy = 0;
      for (int k = 0; k < nc; k++) {
        int c = common[k], mx = cur[c].x - prev[c].x, my = cur[c].y - prev[c].y;
        if (abs(mx) + abs(my) >= best) { best = abs(mx) + abs(my); dx = mx; dy = my; }
      }
      touchTravel += abs(dx) + abs(dy);
      float speed = sqrtf(float(dx * dx + dy * dy));
      float gain = POINTER_SPEED * (1 + POINTER_ACCEL * speed);
      if (gain > 3) gain = 3;
      float fx = dx * gain + fracX, fy = dy * gain + fracY;
      int ix = (int)fx, iy = (int)fy;
      fracX = fx - ix; fracY = fy - iy;
      if (ix || iy) mouseSend(held, ix, iy);
    } else if (n == 2 && nc == 2) {
      int a = common[0], b = common[1];
      float sx = ((cur[a].x - prev[a].x) + (cur[b].x - prev[b].x)) / 2.0f;
      float sy = ((cur[a].y - prev[a].y) + (cur[b].y - prev[b].y)) / 2.0f;
      float dd = spread(cur, a, b) - spread(prev, a, b);
      touchTravel += fabsf(sx) + fabsf(sy) + fabsf(dd);
      if (twoMode == TWO_UNDECIDED) {
        twoPinch += dd;
        twoSlide += fabsf(sx) + fabsf(sy);
        if (fabsf(twoPinch) > 40 && fabsf(twoPinch) > twoSlide * 0.7f) twoMode = TWO_PINCH;
        else if (twoSlide > 25) twoMode = TWO_SCROLL;
      }
      if (twoMode == TWO_PINCH) {
        fracZ += dd / ZOOM_STEP;
        int z = (int)fracZ;
        fracZ -= z;
        if (z) zoom(z);
      } else if (twoMode == TWO_SCROLL) {
        float sign = NATURAL_SCROLL ? 1 : -1;
        fracW += sign * sy / SCROLL_STEP;
        fracP -= sign * sx / SCROLL_STEP;
        int w = (int)fracW, pn = (int)fracP;
        fracW -= w; fracP -= pn;
        if (w || pn) mouseSend(held, 0, 0, w, pn);
      }
    } else {
      for (int k = 0; k < nc; k++) {
        int c = common[k];
        touchTravel += (abs(cur[c].x - prev[c].x) + abs(cur[c].y - prev[c].y)) / float(nc);
      }
    }
  }
  if (n != prevCount) {
    fracX = fracY = fracZ = 0;
    twoMode = TWO_UNDECIDED; twoPinch = twoSlide = 0;
  }

  // all fingers lifted: tap?
  if (!n && prevCount) {
    fracW = fracP = 0;
    if (!buttonUsed && now - touchStart < TAP_MS && touchTravel < TAP_MOVE * touchMax) {
      uint8_t b = touchMax == 1 ? 1 : touchMax == 2 ? 2 : touchMax == 3 ? 4 : 0;
      if (b) { mouseSend(b); mouseSend(0); }
    }
  }
  memcpy(prev, cur, sizeof cur);
  prevCount = n;
}

// ================================================================ setup / loop
static uint8_t lastMode = 0xFF;

void setup() {
  if (!TinyUSBDevice.isInitialized()) TinyUSBDevice.begin(0);
  TinyUSBDevice.setManufacturerDescriptor("DIY");
  TinyUSBDevice.setProductDescriptor("USB Precision Touchpad");
  Serial.begin(115200);

  usb_hid.setPollInterval(1);
  usb_hid.setReportDescriptor(HID_DESCRIPTOR, sizeof HID_DESCRIPTOR);
  usb_hid.setReportCallback(getReport, setReport);
  usb_hid.setStringDescriptor("USB Precision Touchpad");
  usb_hid.begin();
  if (TinyUSBDevice.mounted()) { TinyUSBDevice.detach(); delay(10); TinyUSBDevice.attach(); }

  pinMode(LED_BUILTIN, OUTPUT);
  gpio_init(PIN_INT);
  gpio_set_dir(PIN_INT, GPIO_IN);
  gpio_pull_up(PIN_INT);
  i2cInit();
  // The pad is set up from loop(): it may still be powering up when the Pico starts,
  // so keep retrying until it answers instead of trying once.
}

void loop() {
  static uint32_t idleSince = millis();
  static uint8_t p[64];
  static bool wasMounted = false;

  bool mounted = TinyUSBDevice.mounted();
  if (mounted && !wasMounted) hostInputMode = 0;   // fresh enumeration: mouse until told otherwise
  wasMounted = mounted;

  if (hostInputMode != lastMode) {
    lastMode = hostInputMode;
    Serial.printf("host input mode %u (%s)\n", lastMode, lastMode == 3 ? "touchpad" : "mouse");
  }

  // Bring the pad up as soon as it answers (retry every 20 ms). Until its first touch report,
  // re-send the mode commands every second in case it was still booting and dropped them.
  static bool padReady = false;
  static uint32_t padTries = 0, padReadyAt = 0, firstTouchAt = 0, lastTry = 0, reinits = 0, padLost = 0;
  if (!padReady && millis() - lastTry >= 20) {
    lastTry = millis();
    padTries++;
    if (padInit(true)) { padReady = true; padReadyAt = millis(); idleSince = millis(); }
  }

  static uint32_t lastStatus = 0, reads = 0, touches = 0, sent = 0;
  if (millis() - lastStatus > 5000) {
    lastStatus = millis();
    // Status for the USB serial console (harmless if nobody is listening)
    Serial.printf("status: host mode %u (%s), reads %lu, touch reports %lu, passed through %lu; "
                  "pad ready at %lu ms (%lu tries), first touch at %lu ms, idle re-inits %lu, pad lost %lu\n",
                  hostInputMode, hostInputMode == 3 ? "native touchpad" : "mouse fallback", reads, touches, sent,
                  padReadyAt, padTries, firstTouchAt, reinits, padLost);
  }

  if (!gpio_get(PIN_INT)) {
    int n = padRead(p, sizeof p);
    reads++;
    if (n >= 30 && p[0] == RID_TOUCH && !touches++) firstTouchAt = millis();
    if (hostInputMode == 3 && n >= 30 && p[0] == RID_TOUCH) sent++;
    if (n >= 30 && p[0] == RID_TOUCH) {
      if (hostInputMode == 3) {
        // Native touchpad: pass the pad's report straight through
        // (with the finger data blanked if the host turned the surface off).
        if (!(hostSelective & 1)) memset(p + 1, 0, 25), p[28] = 0;
        if (!(hostSelective & 2)) p[29] &= ~1;
        send(RID_TOUCH, p + 1, 29);
      } else {
        mouseGestures(p);
      }
      digitalWrite(LED_BUILTIN, (p[28] > 0) || (p[29] & 1));
    }
    idleSince = millis();
  } else if (padReady && millis() - idleSince > (touches ? 2000u : 1000u)) {
    // Keep the pad awake and in touchpad mode. If its power blipped (loose wire, board moved)
    // it resets to its default mode and goes silent, so this brings it back within ~2 s.
    // If it doesn't answer at all, go back to the start-up retry loop (with a full reset).
    reinits++;
    if (!padInit(false)) { padReady = false; padLost++; }
    idleSince = millis();
  }
}
