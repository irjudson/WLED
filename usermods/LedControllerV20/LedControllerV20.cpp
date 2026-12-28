// LED Controller v2.0 usermod for WLED: board safety, readings and the J4 matrix sign.
//
// A thin layer over the board library ledv20 (INA237 driver, U6 expander, channel safety rules F1-F12).
// The library lives with the board design and is built from there, not copied: see readme.md.
// This file holds only WLED glue: I2C on WLED's Wire, the analog senses, a 10 ms safety task, the sign
// over SPI, and the JSON, Info and /sign interfaces. Pins and constants come from the board's generated
// pins.h and board_config.h; none is typed here.
//
// It switches no LED channel on. From a cold start every channel stays off (SHDN low, OE_245 high), as in
// the bring-up console. After a warm reset that finds a channel already lit, ledv20 keeps it on, and OE_245
// as read, until its current is under 1 A (F6) or a set time has passed (warmOffS, default 10 s), when it goes
// off anyway by the normal off path; meanwhile every WLED frame is black, so the lit strip is blanked by its own
// WLED bus and gets nothing else (F15). Before every frame the data and clock pins of
// every other channel are detached from their bus and held low (F12): strip_gate.h.
#include "wled.h"

#include <SPI.h>
#include <Wire.h>
#include <esp_adc_cal.h>
#include <esp_task_wdt.h>
#include <driver/gpio.h>
#include <esp_rom_gpio.h>
#include <soc/gpio_sig_map.h>

#include "analog.h"
#include "board_config.h"
#include "channel_ctrl.h"
#include "j4_frame.h"
#include "pins.h"
#include "sign_engine.h"
#include "sign_htm.h"
#include "strip_gate.h"

#ifndef ARDUINO_ARCH_ESP32
#error "LedControllerV20 is for the ESP32 on LED Controller v2.0"
#endif
#ifdef ESP32_DATA_IDLE_HIGH
#error "F12: never build for LED Controller v2.0 with ESP32_DATA_IDLE_HIGH (it parks every data line high)"
#endif
#ifdef WLED_DISABLE_BROWNOUT_DET
#error "F15: never build for LED Controller v2.0 with WLED_DISABLE_BROWNOUT_DET"
#endif
#if WLED_WATCHDOG_TIMEOUT != 3
#error "F15: build for LED Controller v2.0 with -D WLED_WATCHDOG_TIMEOUT=3"
#endif

#ifndef USERMOD_ID_LEDCONTROLLERV20
#define USERMOD_ID_LEDCONTROLLERV20 60
#endif

#define LEDV20_STR2(x) #x
#define LEDV20_STR(x) LEDV20_STR2(x)

using namespace ledv20;
using namespace ledv20sign;

namespace {

// F14: no default button on GPIO0.
constexpr int8_t kDefaultButtonPins[] = {BTNPIN};
constexpr bool no_gpio0(const int8_t* p, size_t n) { return n == 0 || (p[0] != 0 && no_gpio0(p + 1, n - 1)); }
static_assert(no_gpio0(kDefaultButtonPins, sizeof(kDefaultButtonPins)), "F14: build with -D BTNPIN=-1");

const PinOwner kOwner = static_cast<PinOwner>(USERMOD_ID_LEDCONTROLLERV20);
const uint8_t kDataPins[8] = {PIN_LED_DAT1, PIN_LED_CLK1, PIN_LED_DAT2, PIN_LED_CLK2,
                              PIN_LED_DAT3, PIN_LED_CLK3, PIN_LED_DAT4, PIN_LED_CLK4};
const char* const kInaName[NINA] = {"CH1", "CH2", "CH3", "CH4", "J4"};
const char* const kStateName[4] = {"off", "enabling", "on", "FAULTED"};
const uint32_t kTickMs = 10;        // the library's tick (channel_ctrl.h)
const uint32_t kSignTickMs = 50;    // sign animation step (v1.0 MAT_INTERVAL)
const uint32_t kSignOffMs = 1000;   // while off: a shutdown frame once a second

class WireBus : public I2cBus {
 public:
  bool write(uint8_t addr, const uint8_t* d, size_t n) override {
    Wire.beginTransmission(addr);
    Wire.write(d, n);
    return Wire.endTransmission(true) == 0;
  }
  bool write_read(uint8_t addr, const uint8_t* w, size_t wn, uint8_t* r, size_t rn) override {
    Wire.beginTransmission(addr);
    Wire.write(w, wn);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(static_cast<uint16_t>(addr), rn, true) != rn) return false;
    for (size_t i = 0; i < rn; ++i) {
      const int c = Wire.read();
      if (c < 0) return false;
      r[i] = static_cast<uint8_t>(c);
    }
    return true;
  }
};

// Mean of the last 10 samples: 100 ms at the 10 ms tick (F3).
struct Avg {
  float buf[10];
  int n = 0, i = 0;
  void add(float v) {
    buf[i] = v;
    i = (i + 1) % 10;
    if (n < 10) ++n;
  }
  float mean() const {
    float s = 0;
    for (int k = 0; k < n; ++k) s += buf[k];
    return n ? s / n : 0.0f;
  }
};

struct EspJ4Port {
  void cs(bool high) { digitalWrite(PIN_MATRIX_CS, high ? HIGH : LOW); }
  void transfer(const uint8_t* d, size_t n) { SPI.writeBytes(d, n); }
};

// What the safety task last saw, for JSON and Info.
struct Snapshot {
  bool ready = false, i2c_fault = false, adc_cal = false, vsys_gate = false, j4_open = false;
  double vsys_v = 0, vled_v = 0, th1_c = 0;
  bool th1_valid = false;
  Measure m[NINA] = {};
  bool ina_ok[NINA] = {};
  ChState st[NCH] = {};
  Channel ch[NCH] = {};
  uint32_t warm_off_ms = 0;
  char event[72] = "";
  uint32_t frames = 0, refused = 0;
  J4Result j4 = J4Result::Ok;
};

TaskHandle_t g_task = nullptr;

// strip_gate.h state, written by the safety task after each tick, read before every frame (one byte).
volatile uint8_t g_gate = ledv20gate::kUnknown;

struct EspGatePort {
  // F12: detach from RMT/I2S/SPI/LEDC and hold low. The same detach NeoPixelBus does when it drops a pin
  // (NeoEsp32RmtMethod.h, ~NeoEsp32RmtMethodBase); the IO_MUX select also covers buses on native SPI pins.
  void hold_low(uint8_t p) {
    const gpio_num_t g = static_cast<gpio_num_t>(p);
    gpio_set_level(g, 0);
    esp_rom_gpio_pad_select_gpio(p);
    esp_rom_gpio_connect_out_signal(p, SIG_GPIO_OUT_IDX, false, false);
    gpio_set_direction(g, GPIO_MODE_OUTPUT);
  }
  void black_frame() { strip.fill(0); }
};

// WLED's show callback (FX_fcn.cpp: WS2812FX::show() calls it after blending, before the buses are painted).
// WLED's own overlays run first, so nothing is drawn after the gate.
void on_show() {
  handleOverlayDraw();
  EspGatePort port;
  ledv20gate::on_frame(g_gate, port);
}

void IRAM_ATTR on_int_or() {
  BaseType_t woken = pdFALSE;
  if (g_task) vTaskNotifyGiveFromISR(g_task, &woken);
  if (woken) portYIELD_FROM_ISR();
}

}  // namespace

class LedControllerV20 : public Usermod {
 private:
  // Loop-task state.
  bool started_ = false;
  bool route_ = false;
  bool sign_ok_ = false;
  const char* why_ = nullptr;        // why the controller or the sign did not start
  bool btn0_refused_ = false;
  uint32_t last_btn_check_ = 0;

  // Shared with the safety task under mu_.
  SemaphoreHandle_t mu_ = nullptr;
  Settings want_ = defaults();
  bool want_dirty_ = true;
  uint16_t warm_off_s_ = ledv20gate::kWarmOffDefaultS;  // warm-reset force-off, seconds
  bool warm_dirty_ = true;
  Snapshot snap_;

  // Safety-task state. The controller is the only user of U6 and the INA237s once setup() has run.
  WireBus bus_;
  Controller ctrl_{bus_};
  Engine eng_;
  Avg vsys_, vled_, ntc_;
  bool adc_cal_ = false;
  J4Result j4_last_ = J4Result::Ok;
  uint32_t frames_ = 0, refused_ = 0;
  char event_[72] = "";

  static const char _name[];

  void ensure_mutex() {
    if (!mu_) mu_ = xSemaphoreCreateMutex();
  }

  Analog sample() {
    vsys_.add(analogReadMilliVolts(PIN_VSYS_SENSE) / 1000.0f);
    vled_.add(analogReadMilliVolts(PIN_VLED_SENSE) / 1000.0f);
    ntc_.add(analogReadMilliVolts(PIN_NTC_SENSE) / 1000.0f);
    Analog a;
    a.adc_calibrated = adc_cal_;
    a.vsys_v = analog::vsys_from_pin(vsys_.mean());
    a.vled_v = analog::vled_from_pin(vled_.mean());
    a.th1_c = 0;
    a.th1_valid = analog::ntc_celsius(ntc_.mean(), a.th1_c);  // TH1 B from board_config.h
    return a;
  }

  void take_events() {
    Event e;
    while (ctrl_.pop_event(e)) {
      const char* who = e.ch < 0 ? "all" : kInaName[e.ch];
      snprintf(event_, sizeof(event_), "%lus %s: %s", static_cast<unsigned long>(e.t_ms / 1000), who, why_text(e.why));
      DEBUG_PRINTF_P(PSTR("LedControllerV20 %s (%.3f)\n"), event_, e.value);
    }
  }

  void publish(const Analog& a) {
    if (xSemaphoreTake(mu_, 0) != pdTRUE) return;  // never wait on the web task here
    if (want_dirty_) {
      eng_.apply(want_);
      want_dirty_ = false;
    }
    if (warm_dirty_) {
      ctrl_.set_warm_off_ms(warm_off_s_ * 1000u);
      warm_dirty_ = false;
    }
    snap_.ready = ctrl_.ready();
    snap_.i2c_fault = ctrl_.i2c_fault();
    snap_.adc_cal = adc_cal_;
    snap_.vsys_gate = ctrl_.vsys_gate_open();
    snap_.j4_open = ctrl_.j4_is_open();
    snap_.vsys_v = a.vsys_v;
    snap_.vled_v = a.vled_v;
    snap_.th1_valid = a.th1_valid;
    snap_.th1_c = a.th1_c;
    for (int i = 0; i < NINA; ++i) {
      snap_.m[i] = ctrl_.measure(i);
      snap_.ina_ok[i] = ctrl_.ina_ready(i);
    }
    for (int c = 0; c < NCH; ++c) {
      snap_.st[c] = ctrl_.channel(c).state;
      snap_.ch[c] = ctrl_.channel(c);
    }
    snap_.warm_off_ms = ctrl_.warm_off_ms();
    memcpy(snap_.event, event_, sizeof(event_));
    snap_.frames = frames_;
    snap_.refused = refused_;
    snap_.j4 = j4_last_;
    xSemaphoreGive(mu_);
  }

  void sign_tick(uint32_t now, uint32_t& last, uint32_t& last_off) {
    if (!sign_ok_ || now - last < kSignTickMs) return;
    last = now;
    eng_.step();
    if (!eng_.settings().on) {
      if (now - last_off < kSignOffMs) return;
      last_off = now;
    }
    Frame f;
    eng_.build(f);
    ControllerGate gate(ctrl_);
    EspJ4Port port;
    SPI.beginTransaction(SPISettings(J4_SPI_HZ, MSBFIRST, SPI_MODE0));
    j4_last_ = send_frame(gate, port, f, now);
    SPI.endTransaction();
    if (j4_last_ == J4Result::Ok) ++frames_;
    else ++refused_;
  }

  void run() {
    esp_task_wdt_add(nullptr);  // F15: WLED initialised the 3 s task watchdog
    uint32_t last_sign = 0, last_off = 0;
    for (;;) {
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(kTickMs));  // INT_OR edge (F11) or the 10 ms tick
      esp_task_wdt_reset();
      const uint32_t now = millis();
      const Analog a = sample();
      ctrl_.tick(now, a);
      g_gate = ledv20gate::state_of(ctrl_);
      sign_tick(now, last_sign, last_off);
      take_events();
      publish(a);
    }
  }

  static void task_entry(void* self) { static_cast<LedControllerV20*>(self)->run(); }

  // F14: a WLED button on GPIO0 is refused (Q2 can hold IO0 low from a host tool).
  void refuse_gpio0_button() {
    for (auto& b : buttons) {
      if (b.pin != 0) continue;
      PinManager::deallocatePin(0, PinOwner::Button);
      pinMode(0, INPUT);
      b.pin = -1;
      b.type = BTN_TYPE_NONE;
      btn0_refused_ = true;
    }
  }

  bool allocate(int8_t pin, bool output) { return PinManager::allocatePin(pin, output, kOwner); }

  // J4: MOSI and SCK through WLED's hardware SPI setting (owner HW_SPI), CS owned here.
  const char* start_sign() {
    if (spi_mosi < 0 && spi_sclk < 0) {
      PinManagerPinType spi[2] = {{PIN_SPI_MOSI, true}, {PIN_SPI_SCK, true}};
      if (!PinManager::allocateMultiplePins(spi, 2, PinOwner::HW_SPI)) return "sign off: SPI pins GPIO" LEDV20_STR(PIN_SPI_MOSI) "/" LEDV20_STR(PIN_SPI_SCK) " are in use";
      spi_mosi = PIN_SPI_MOSI;
      spi_sclk = PIN_SPI_SCK;
      SPI.begin(spi_sclk, -1, spi_mosi);
    } else if (spi_mosi != PIN_SPI_MOSI || spi_sclk != PIN_SPI_SCK) {
      return "sign off: WLED SPI pins are not MOSI " LEDV20_STR(PIN_SPI_MOSI) " / SCK " LEDV20_STR(PIN_SPI_SCK);
    }
    if (!allocate(PIN_MATRIX_CS, true)) return "sign off: GPIO" LEDV20_STR(PIN_MATRIX_CS) " (sign CS) is in use";
    pinMode(PIN_MATRIX_CS, OUTPUT);
    digitalWrite(PIN_MATRIX_CS, LOW);  // U8 is off (OE_125 high): J4's CS is held low by R91 anyway
    return nullptr;
  }

  void start() {
    // F12 / D-002: data lines no other owner holds are driven low (R26-R33 hold them low until here). Pins a
    // WLED bus owns are held low before each of its frames by on_show(), unless a lit channel is being blanked.
    for (uint8_t p : kDataPins) {
      if (PinManager::isPinAllocated(p)) continue;
      pinMode(p, OUTPUT);
      digitalWrite(p, LOW);
    }
    refuse_gpio0_button();

    // I2C through WLED's own setting (owner HW_I2C); a fresh install has none, so it is set from pins.h.
    if (i2c_sda < 0 && i2c_scl < 0) {
      PinManagerPinType i2c[2] = {{PIN_I2C_SDA, true}, {PIN_I2C_SCL, true}};
      if (PinManager::allocateMultiplePins(i2c, 2, PinOwner::HW_I2C)) {
        i2c_sda = PIN_I2C_SDA;
        i2c_scl = PIN_I2C_SCL;
        Wire.begin(i2c_sda, i2c_scl);
      }
    }
    if (i2c_sda != PIN_I2C_SDA || i2c_scl != PIN_I2C_SCL) {
      why_ = "stopped: WLED I2C pins must be SDA " LEDV20_STR(PIN_I2C_SDA) " / SCL " LEDV20_STR(PIN_I2C_SCL);
      return;
    }
    Wire.setClock(static_cast<uint32_t>(F8_I2C_HZ));  // F8
    Wire.setTimeOut(20);

    const bool senses = allocate(PIN_VSYS_SENSE, false) && allocate(PIN_VLED_SENSE, false) &&
                        allocate(PIN_NTC_SENSE, false) && allocate(PIN_INT_OR, false);
    // F3: thresholds assume ESP-IDF's eFuse ADC calibration; without it the library enables nothing.
    adc_cal_ = esp_adc_cal_check_efuse(ESP_ADC_CAL_VAL_EFUSE_TP) == ESP_OK ||
               esp_adc_cal_check_efuse(ESP_ADC_CAL_VAL_EFUSE_VREF) == ESP_OK;
    analogSetPinAttenuation(PIN_VSYS_SENSE, ADC_11db);
    analogSetPinAttenuation(PIN_VLED_SENSE, ADC_11db);
    analogSetPinAttenuation(PIN_NTC_SENSE, ADC_11db);
    pinMode(PIN_INT_OR, INPUT);  // R16 pull-up

    // F6: U6 first, here in setup(). The force-off time is set before begin() starts its clock; readFromConfig()
    // ran before setup() (wled.cpp:484, :501).
    if (xSemaphoreTake(mu_, portMAX_DELAY) == pdTRUE) {
      ctrl_.set_warm_off_ms(warm_off_s_ * 1000u);
      warm_dirty_ = false;
      xSemaphoreGive(mu_);
    }
    const uint32_t now = millis();
    ctrl_.begin(now);
    g_gate = ledv20gate::state_of(ctrl_);
    if (!senses) {
      // Without its own senses the controller cannot watch a channel: every channel off, nothing else.
      ctrl_.all_off(Why::UserOff, now);
      g_gate = ledv20gate::state_of(ctrl_);
      why_ = "stopped: a sense pin (GPIO" LEDV20_STR(PIN_VSYS_SENSE) "/" LEDV20_STR(PIN_VLED_SENSE) "/" LEDV20_STR(PIN_NTC_SENSE) "/" LEDV20_STR(PIN_INT_OR) ") is in use; all channels off";
      return;
    }

    const char* sign = start_sign();
    sign_ok_ = sign == nullptr;
    if (sign) why_ = sign;

    xTaskCreatePinnedToCore(task_entry, "ledv20", 6144, this, 5, &g_task, 1);
    attachInterrupt(digitalPinToInterrupt(PIN_INT_OR), on_int_or, FALLING);
    started_ = true;
  }

  void add_reading(JsonObject& user, const char* label, double v, const char* unit, int dp) {
    JsonArray a = user.createNestedArray(label);
    const double k = dp == 3 ? 1000.0 : dp == 2 ? 100.0 : 10.0;
    a.add(roundf(v * k) / k);
    a.add(unit);
  }

 public:
  void setup() override {
    ensure_mutex();
    strip.setShowCallback(on_show);  // before U6 is read: frames black, no pin touched (strip_gate.h)
    start();
  }

  void loop() override {
    if (!route_) {
      server.on("/sign", HTTP_GET, [](AsyncWebServerRequest* r) { r->send_P(200, "text/html", LEDV20_SIGN_HTM); });
      route_ = true;
    }
    if (ledv20gate::blanking(g_gate)) strip.trigger();  // keep black frames going even with WLED off (F6)
    if (millis() - last_btn_check_ > 1000) {  // a saved hardware page can bring button 0 back
      last_btn_check_ = millis();
      refuse_gpio0_button();
    }
  }

  void addToJsonState(JsonObject& root) override {
    if (!mu_ || xSemaphoreTake(mu_, portMAX_DELAY) != pdTRUE) return;
    JsonObject top = root.createNestedObject(FPSTR(_name));
    top["signOn"] = want_.on;
    top["matrixMsg"] = static_cast<const char*>(want_.msg);
    top["matrixMode"] = want_.mode;
    top["matrixSpeed"] = want_.speed;
    top["matrixIntensity"] = want_.intensity;
    top["matrixChips"] = want_.chips;
    xSemaphoreGive(mu_);
  }

  // WLED's JSON API, also reached by MQTT <topic>/api (plan D1: no topics of its own).
  void readFromJsonState(JsonObject& root) override {
    JsonObject top = root[FPSTR(_name)];
    if (top.isNull() || !mu_ || xSemaphoreTake(mu_, portMAX_DELAY) != pdTRUE) return;
    if (!top["signOn"].isNull()) want_.on = top["signOn"].as<bool>();
    if (!top["matrixMsg"].isNull()) set_text(want_.msg, top["matrixMsg"].as<const char*>());
    if (!top["matrixMode"].isNull()) want_.mode = top["matrixMode"].as<uint8_t>();
    if (!top["matrixSpeed"].isNull()) want_.speed = top["matrixSpeed"].as<uint8_t>();
    if (!top["matrixIntensity"].isNull()) want_.intensity = top["matrixIntensity"].as<uint8_t>();
    clamp(want_);
    want_dirty_ = true;
    xSemaphoreGive(mu_);
  }

  void addToJsonInfo(JsonObject& root) override {
    JsonObject user = root["u"];
    if (user.isNull()) user = root.createNestedObject("u");
    Snapshot s;
    if (mu_ && xSemaphoreTake(mu_, portMAX_DELAY) == pdTRUE) {
      s = snap_;
      xSemaphoreGive(mu_);
    }
    JsonArray st = user.createNestedArray(F("v2.0 board"));
    if (!started_) st.add(why_ ? why_ : "not started");
    else if (s.i2c_fault) st.add(F("I2C fault: channels off; reboot to re-init"));
    else if (!s.ready) st.add(F("starting"));
    else st.add(F("running; channels are not switched by WLED"));
    if (started_ && why_) user.createNestedArray(F("v2.0 note")).add(why_);
    if (btn0_refused_) user.createNestedArray(F("Button on GPIO0")).add(F("refused (F14)"));
    if (!started_) return;
    if (!s.adc_cal) user.createNestedArray(F("ADC calibration")).add(F("none: channels stay off (F3)"));
    char warm[160];
    if (ledv20gate::warm_note(g_gate, s.ch, s.warm_off_ms, warm, sizeof(warm))[0])
      user.createNestedArray(F("Warm reset")).add(String(warm));
    for (int i = 0; i < NINA; ++i) {
      JsonArray a = user.createNestedArray(kInaName[i]);
      if (!s.ina_ok[i] || !s.m[i].ok) {
        a.add(F("no reading"));
        continue;
      }
      a.add(roundf(s.m[i].current_a * 1000.0f) / 1000.0f);
      a.add(i < NCH ? String(" A, ") + String(s.m[i].vbus_v, 2) + " V, " + kStateName[static_cast<int>(s.st[i])]
                    : String(" A, ") + String(s.m[i].vbus_v, 2) + " V");
    }
    add_reading(user, "VSYS", s.vsys_v, " V", 2);
    add_reading(user, "V_LED", s.vled_v, " V", 2);
    if (s.th1_valid) add_reading(user, "Board temp (TH1)", s.th1_c, " \xc2\xb0""C", 1);
    else user.createNestedArray(F("Board temp (TH1)")).add(F("no reading"));
    if (s.event[0]) user.createNestedArray(F("Last event")).add(String(s.event));
    if (sign_ok_) {
      JsonArray sg = user.createNestedArray(F("Sign"));
      sg.add(String(s.frames) + " frames, " + String(s.refused) + " refused");
      sg.add(F(" <a href='/sign' target='_blank'>control</a>"));
    }
  }

  void addToConfig(JsonObject& root) override {
    JsonObject top = root.createNestedObject(FPSTR(_name));
    if (!mu_ || xSemaphoreTake(mu_, portMAX_DELAY) != pdTRUE) return;
    top["signOn"] = want_.on;
    top["matrixChips"] = want_.chips;
    top["matrixIntensity"] = want_.intensity;
    top["matrixMode"] = want_.mode;
    top["matrixSpeed"] = want_.speed;
    top["matrixMsg"] = static_cast<const char*>(want_.msg);
    top["warmOffS"] = warm_off_s_;
    xSemaphoreGive(mu_);
  }

  bool readFromConfig(JsonObject& root) override {
    ensure_mutex();
    JsonObject top = root[FPSTR(_name)];
    bool ok = !top.isNull();
    Settings s = defaults();
    ok &= getJsonValue(top["signOn"], s.on, true);
    ok &= getJsonValue(top["matrixChips"], s.chips, static_cast<uint8_t>(4));
    ok &= getJsonValue(top["matrixIntensity"], s.intensity, static_cast<uint8_t>(8));
    ok &= getJsonValue(top["matrixMode"], s.mode, static_cast<uint8_t>(0));
    ok &= getJsonValue(top["matrixSpeed"], s.speed, static_cast<uint8_t>(3));
    if (!top["matrixMsg"].isNull()) set_text(s.msg, top["matrixMsg"].as<const char*>());
    clamp(s);
    long warm_s = ledv20gate::kWarmOffDefaultS;
    ok &= getJsonValue(top["warmOffS"], warm_s, static_cast<long>(ledv20gate::kWarmOffDefaultS));
    if (xSemaphoreTake(mu_, portMAX_DELAY) == pdTRUE) {
      want_ = s;
      want_dirty_ = true;
      warm_off_s_ = ledv20gate::clamp_warm_off_s(warm_s);
      warm_dirty_ = true;
      xSemaphoreGive(mu_);
    }
    return ok;
  }

  void appendConfigData() override {
    oappend(F("dd=addDropdown('LedControllerV20','matrixMode');"));
    oappend(F("addOption(dd,'Scroll',0);addOption(dd,'Static',1);addOption(dd,'Blink',2);"));
    oappend(F("addInfo('LedControllerV20:matrixMsg',1,'<br>up to 200 characters; <a href=\"/sign\" target=\"_blank\">sign page</a>');"));
    oappend(F("addInfo('LedControllerV20:matrixSpeed',1,'1 = fastest, 10 = slowest');"));
    oappend(F("addInfo('LedControllerV20:matrixChips',1,'8x8 modules, 1-8');"));
    oappend(F("addInfo('LedControllerV20:warmOffS',1,'s, 1-600: a channel found lit at a warm reset goes off after this even at 1 A or more');"));
  }

  uint16_t getId() override { return USERMOD_ID_LEDCONTROLLERV20; }
};

const char LedControllerV20::_name[] PROGMEM = "LedControllerV20";

static LedControllerV20 led_controller_v20;
REGISTER_USERMOD(led_controller_v20);
