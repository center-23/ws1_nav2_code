#include <Arduino.h>
#include <Bluepad32.h>
#include <FastLED.h>

const int PIN_LED = 27;
const int PIN_RX  = 19;
const int PIN_TX  = 22;
const int TRIGGER_MAX  = 1020;  // L2・R2を押し切ったときの値
const int TRIGGER_DEAD = 50;    // 軽く触れただけでは回らない
const uint32_t DATA_TIMEOUT_MS = 200;
const uint8_t  HEADER = 0x7F;

CRGB led[1];
ControllerPtr pad = nullptr;
uint32_t lastDataMs = 0;

// ===== Prototypes =====
void onConnected(ControllerPtr ctl);
void onDisconnected(ControllerPtr ctl);
void setLed(CRGB c);

void setup() {
  Serial1.begin(115200, SERIAL_8N1, PIN_RX, PIN_TX);
  FastLED.addLeds<SK6812, PIN_LED, GRB>(led, 1);
  FastLED.setBrightness(30);
  BP32.setup(&onConnected, &onDisconnected);
}

void loop() {
  BP32.update();
  if (pad && pad->hasData()) lastDataMs = millis();
  bool ok = pad && pad->isConnected() && millis() - lastDataMs < DATA_TIMEOUT_MS;

  int8_t v = 0, w = 0;
  uint8_t flags = 0;
  if (ok) {
    v = ((pad->y() ? 1 : 0) - (pad->a() ? 1 : 0)) * 100;  // △で前進、×で後進
    int turn = pad->brake() - pad->throttle();            // L2で左回り、R2で右回り
    if (abs(turn) > TRIGGER_DEAD) w = constrain(turn * 100 / TRIGGER_MAX, -100, 100);
    flags = 1 | (pad->b() ? 2 : 0) | (pad->x() ? 4 : 0);  // ○で運転、□で停止
  }

  uint8_t buf[5] = {HEADER, (uint8_t)v, (uint8_t)w, flags, 0};
  buf[4] = buf[0] + buf[1] + buf[2] + buf[3];
  Serial1.write(buf, 5);

  setLed(ok ? CRGB::Green : CRGB::Blue);  // 接続=緑、未接続=青
  delay(20);
}

void onConnected(ControllerPtr ctl) {
  if (pad == nullptr) pad = ctl;
}

void onDisconnected(ControllerPtr ctl) {
  if (pad == ctl) pad = nullptr;
}

void setLed(CRGB c) {
  if (led[0] == c) return;
  led[0] = c;
  FastLED.show();
}