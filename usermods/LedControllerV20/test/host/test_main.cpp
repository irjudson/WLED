// Host tests for LedControllerV20: the sign engine (sign_engine.h), the J4 frame order (j4_frame.h) and the
// strip data gate (strip_gate.h), the last two against the real board library ledv20 on the board repository's
// fake I2C board (fake_board.h).
// Build and run: `make -C usermods/LedControllerV20/test/host test`.
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "board_config.h"
#include "channel_ctrl.h"
#include "fake_board.h"
#include "j4_frame.h"
#include "pins.h"
#include "sign_engine.h"
#include "strip_gate.h"

using namespace ledv20sign;

static int g_checks = 0, g_fail = 0;
static const char* g_test = "";
static const char* g_page = "";
#define CHECK(c)                                                           \
  do {                                                                     \
    ++g_checks;                                                            \
    if (!(c)) {                                                            \
      ++g_fail;                                                            \
      std::printf("FAIL %s:%d [%s] %s\n", __FILE__, __LINE__, g_test, #c); \
    }                                                                      \
  } while (0)

struct TestCase {
  const char* name;
  void (*fn)();
};
static std::vector<TestCase>& tests() {
  static std::vector<TestCase> t;
  return t;
}
struct TestReg {
  TestReg(const char* n, void (*f)()) { tests().push_back(TestCase{n, f}); }
};
#define TEST(n)              \
  static void n();           \
  static TestReg reg_##n(#n, n); \
  static void n()

static Settings with(const char* msg, uint8_t mode = Scroll, uint8_t speed = 1, uint8_t chips = 1) {
  Settings s = defaults();
  set_text(s.msg, msg);
  s.mode = mode;
  s.speed = speed;
  s.chips = chips;
  return s;
}

// The pixel at display column col, row row.
static bool lit(const Engine& e, int col, int row) {
  uint8_t fb[8][CHIPS_MAX];
  e.frame(fb);
  return (fb[row][col / 8] >> (7 - col % 8)) & 1;
}

// ---------------------------------------------------------------- font
TEST(font_is_the_v10_table) {
  CHECK(sizeof(FONT5x7) / sizeof(FONT5x7[0]) == 95);
  // Spot values copied from BFJ_PowerMonitor_MatrixControl.cpp FONT5x7 (WLED fork 4a27110c).
  const uint8_t A[5] = {0x7E, 0x11, 0x11, 0x11, 0x7E};
  const uint8_t tilde[5] = {0x08, 0x04, 0x08, 0x04, 0x08};
  const uint8_t bslash[5] = {0x02, 0x04, 0x08, 0x10, 0x20};
  CHECK(!std::memcmp(FONT5x7['A' - 0x20], A, 5));
  CHECK(!std::memcmp(FONT5x7['~' - 0x20], tilde, 5));
  CHECK(!std::memcmp(FONT5x7['\\' - 0x20], bslash, 5));
  for (int k = 0; k < 5; ++k) CHECK(FONT5x7[0][k] == 0);
}

TEST(page_preview_font_matches_the_firmware_font) {
  std::ifstream in(g_page);
  CHECK(in.good());
  std::stringstream ss;
  ss << in.rdbuf();
  const std::string s = ss.str();
  const size_t a = s.find("const F=[");
  const size_t b = s.find("];", a);
  CHECK(a != std::string::npos && b != std::string::npos);
  if (a == std::string::npos || b == std::string::npos) return;
  std::vector<int> v;
  int cur = -1;
  for (size_t i = a + 9; i < b; ++i) {
    const char c = s[i];
    if (c >= '0' && c <= '9') cur = (cur < 0 ? 0 : cur * 10) + (c - '0');
    else if (cur >= 0) {
      v.push_back(cur);
      cur = -1;
    }
  }
  CHECK(v.size() == 95 * 5);
  if (v.size() != 95 * 5) return;
  int bad = 0;
  for (int g = 0; g < 95; ++g)
    for (int k = 0; k < 5; ++k)
      if (v[g * 5 + k] != FONT5x7[g][k]) ++bad;
  CHECK(bad == 0);
}

// ---------------------------------------------------------------- settings (plan D1)
TEST(messages_hold_200_characters) {
  char dst[MSG_MAX + 1] = "";
  std::string longer(250, 'x');
  CHECK(set_text(dst, longer.c_str()));
  CHECK(std::strlen(dst) == 200);
  CHECK(!set_text(dst, longer.c_str()));  // same text: no change
  std::string exact(200, 'y');
  CHECK(set_text(dst, exact.c_str()) && std::strlen(dst) == 200);
  CHECK(set_text(dst, 0) && dst[0] == 0);
}

TEST(clamp_brings_every_field_into_range) {
  Settings s = defaults();
  s.mode = 5;
  s.speed = 0;
  s.intensity = 0x1F;
  s.chips = 0;
  clamp(s);
  CHECK(s.mode == 2 && s.speed == 1 && s.intensity == 0x0F && s.chips == 1);
  s.speed = 99;
  s.chips = 9;
  clamp(s);
  CHECK(s.speed == 10 && s.chips == 8);
}

// ---------------------------------------------------------------- engine (v1.0 renderMessage / updateDisplay)
TEST(scroll_starts_blank_and_brings_the_text_in_from_the_right) {
  Engine e;
  e.apply(with("A"));
  CHECK(e.length() == 8 + 6);
  for (int c = 0; c < 8; ++c)
    for (int r = 0; r < 8; ++r) CHECK(!lit(e, c, r));
  for (int i = 0; i < 8; ++i) e.step();  // speed 1: one column per tick
  CHECK(e.pos() == 8);
  // 'A' column 0 is 0x7E: rows 1-6 lit, rows 0 and 7 dark, at the leftmost column.
  CHECK(!lit(e, 0, 0) && lit(e, 0, 1) && lit(e, 0, 6) && !lit(e, 0, 7));
  for (int i = 0; i < 6; ++i) e.step();
  CHECK(e.pos() == 0);  // wraps after lead-in + 6 columns
}

TEST(speed_is_ticks_per_column) {
  Engine e;
  e.apply(with("AB", Scroll, 3));
  e.step();
  e.step();
  CHECK(e.pos() == 0);
  e.step();
  CHECK(e.pos() == 1);
}

TEST(static_parks_on_the_first_text_column) {
  Engine e;
  e.apply(with("HI", Static, 1, 2));
  CHECK(e.pos() == 16);
  for (int i = 0; i < 50; ++i) e.step();
  CHECK(e.pos() == 16);
  CHECK(lit(e, 0, 0));  // 'H' column 0 is 0x7F
}

TEST(blink_toggles_every_speed_ticks) {
  Engine e;
  e.apply(with("H", Blink, 2));
  CHECK(e.blink_visible() && lit(e, 0, 0));
  e.step();
  CHECK(e.blink_visible());
  e.step();
  CHECK(!e.blink_visible() && !lit(e, 0, 0));
  e.step();
  e.step();
  CHECK(e.blink_visible());
}

TEST(unprintable_characters_show_as_question_marks) {
  Engine e;
  e.apply(with("\x01", Static));
  for (int k = 0; k < 5; ++k) CHECK(e.column(static_cast<uint16_t>(8 + k)) == FONT5x7['?' - 0x20][k]);
}

TEST(empty_message_is_blank) {
  Engine e;
  e.apply(with("", Scroll));
  CHECK(e.length() == 8);
  for (int i = 0; i < 20; ++i) e.step();
  for (int c = 0; c < 8; ++c) CHECK(!lit(e, c, 3));
}

TEST(a_200_character_message_scrolls_to_its_end) {
  Engine e;
  std::string m(199, 'A');
  m += 'Z';
  e.apply(with(m.c_str(), Scroll, 1, 8));
  CHECK(e.length() == 64 + 6 * 200);
  const uint16_t z = static_cast<uint16_t>(64 + 6 * 199);
  for (int k = 0; k < 5; ++k) CHECK(e.column(static_cast<uint16_t>(z + k)) == FONT5x7['Z' - 0x20][k]);
  CHECK(e.column(static_cast<uint16_t>(z + 5)) == 0);
}

TEST(intensity_change_keeps_the_animation) {
  Engine e;
  Settings s = with("ABC");
  e.apply(s);
  for (int i = 0; i < 5; ++i) e.step();
  s.intensity = 2;
  e.apply(s);
  CHECK(e.pos() == 5);
  set_text(s.msg, "XYZ");
  e.apply(s);
  CHECK(e.pos() == 0);  // a new message restarts
}

// ---------------------------------------------------------------- MAX7219 bytes
TEST(rows_go_to_the_farthest_chip_first) {
  uint8_t fb[8][CHIPS_MAX] = {};
  fb[2][0] = 0xA0;
  fb[2][1] = 0xB1;
  fb[2][2] = 0xC2;
  uint8_t out[GROUP_BYTES];
  CHECK(encode_row(fb, 2, 3, out) == 6);
  const uint8_t want[6] = {3, 0xC2, 3, 0xB1, 3, 0xA0};  // digit register 3 = row 2
  CHECK(!std::memcmp(out, want, 6));
}

TEST(frame_on_sets_up_the_sign_every_time) {
  Engine e;
  Settings s = with("A", Scroll, 1, 2);
  s.intensity = 5;
  e.apply(s);
  Frame f;
  e.build(f);
  CHECK(f.groups == 13 && f.len == 4);
  CHECK(f.bytes[0][0] == DISPLAY_TEST && f.bytes[0][1] == 0);
  CHECK(f.bytes[1][0] == DECODE && f.bytes[1][1] == 0);
  CHECK(f.bytes[2][0] == SCAN_LIMIT && f.bytes[2][1] == 7);
  CHECK(f.bytes[3][0] == INTENSITY && f.bytes[3][1] == 5 && f.bytes[3][2] == INTENSITY && f.bytes[3][3] == 5);
  for (int r = 0; r < 8; ++r) CHECK(f.bytes[4 + r][0] == DIGIT0 + r && f.bytes[4 + r][2] == DIGIT0 + r);
  CHECK(f.bytes[12][0] == SHUTDOWN && f.bytes[12][1] == 1);
}

TEST(frame_off_is_shutdown_only) {
  Engine e;
  Settings s = with("A", Scroll, 1, 4);
  s.on = false;
  e.apply(s);
  Frame f;
  e.build(f);
  CHECK(f.groups == 1 && f.len == 8);
  for (int c = 0; c < 4; ++c) CHECK(f.bytes[0][2 * c] == SHUTDOWN && f.bytes[0][2 * c + 1] == 0);
}

// ---------------------------------------------------------------- J4 order with the real controller (F13)
TEST(j4_clock_is_the_f13_limit) { CHECK(J4_SPI_HZ == 1000000u); }

struct Rig {
  fake::Board b;
  ledv20::Controller c;
  ledv20::Analog a;
  uint32_t t;
  Rig() : c(b.bus), t(0) {
    a.adc_calibrated = true;
    a.vsys_v = a.vled_v = 24.0;
    a.th1_valid = true;
    a.th1_c = 30.0;
  }
  void ready() {
    b.step(t);
    c.begin(t);
    for (int i = 0; i < 260; ++i) {
      t += 10;
      b.step(t);
      c.tick(t, a);
    }
  }
};

// Records CS and transfers with OE_125 (U6 3h bit 2: 1 = U8 off) as the fake U6 holds it at that moment.
struct LogPort {
  fake::Board& b;
  std::vector<std::string> log;
  int nack_after = -1;  // make U6 stop answering after this many transfers
  int transfers = 0;
  explicit LogPort(fake::Board& board) : b(board) {}
  int oe() const { return (b.u6.out[1] >> 2) & 1; }
  void cs(bool high) { log.push_back(std::string(high ? "CS1" : "CS0") + "/OE" + char('0' + oe())); }
  void transfer(const uint8_t*, size_t n) {
    log.push_back("TX" + std::to_string(n) + "/OE" + char('0' + oe()));
    if (++transfers == nack_after) b.bus.nack.insert(TCA9535_ADDR);
  }
};

TEST(frame_order_cs_low_then_oe_low_then_groups_then_oe_high) {
  Rig r;
  r.ready();
  CHECK(r.c.ready() && !r.c.i2c_fault());
  Engine e;
  e.apply(with("A", Scroll, 1, 2));
  Frame f;
  e.build(f);
  ControllerGate g(r.c);
  LogPort p(r.b);
  CHECK(send_frame(g, p, f, r.t) == J4Result::Ok);
  CHECK(p.log.size() == 1 + 13 * 2 + 12);
  CHECK(p.log[0] == "CS0/OE1");  // CS low while U8 is still off
  CHECK(p.log[1] == "TX4/OE0");  // the first group goes out with U8 on
  CHECK(p.log[2] == "CS1/OE0");
  CHECK(p.log[3] == "CS0/OE0" && p.log[4] == "TX4/OE0" && p.log[5] == "CS1/OE0");
  CHECK(p.log.back() == "CS1/OE0");
  CHECK(r.b.u6.out[1] == 0x06 && !r.c.j4_is_open());  // OE_125 high again after the frame
  CHECK(r.b.u6.guard_violations == 0);
}

TEST(frame_is_refused_before_the_controller_is_ready) {
  Rig r;  // no begin()
  Engine e;
  Frame f;
  e.build(f);
  ControllerGate g(r.c);
  LogPort p(r.b);
  CHECK(send_frame(g, p, f, r.t) == J4Result::Refused);
  CHECK(p.transfers == 0);
  CHECK(p.log.size() == 1 && p.log[0] == "CS0/OE1");
}

TEST(u6_lost_mid_frame_fails_the_controller) {
  Rig r;
  r.ready();
  Engine e;
  Frame f;
  e.build(f);
  ControllerGate g(r.c);
  LogPort p(r.b);
  p.nack_after = 3;
  CHECK(send_frame(g, p, f, r.t) == J4Result::CloseFailed);
  CHECK(r.c.i2c_fault());
  CHECK(send_frame(g, p, f, r.t) == J4Result::Refused);  // latched until begin() again
}

// ---------------------------------------------------------------- strip data gate (F6, F11, F12, F15)
// The frame path on the board: a WLED bus on one GPIO sends each frame unless that pin is held low; U7 passes it
// to the channel's terminal only while OE_245 (U6 P11: 3h bit 1, 7h bit 1) is driven low. `held` is cleared
// before every frame, as if WLED re-created its buses each time: the gate must hold the pins again every frame.
struct WledPath {
  fake::Board& b;
  std::vector<uint32_t> px;
  bool held[40];
  int blacks;
  WledPath(fake::Board& board, size_t n) : b(board), px(n, 0), blacks(0) { clear(); }
  void clear() {
    for (bool& h : held) h = false;
  }
  void hold_low(uint8_t p) { held[p] = true; }
  void black_frame() {
    for (uint32_t& v : px) v = 0;
    ++blacks;
  }
  bool oe245_low() const { return !((b.u6.cfg[1] >> 1) & 1) && !((b.u6.out[1] >> 1) & 1); }
  bool black() const {
    for (uint32_t v : px)
      if (v) return false;
    return true;
  }
};

// What reached the strip on the channel that a WLED bus on `pin` feeds.
struct Seen {
  int frames = 0, nonblack = 0;
  int64_t first_black_t = -1;
};

static const uint32_t kOrange = 0x00FF8000;  // WLED's own frame content

static void wled_frame(uint8_t gate, WledPath& w, uint8_t pin, Seen& s, uint32_t t) {
  w.clear();
  for (uint32_t& v : w.px) v = kOrange;
  ledv20gate::on_frame(gate, w);
  if (w.held[pin] || !w.oe245_low()) return;  // nothing leaves U7 toward that strip
  ++s.frames;
  if (!w.black()) ++s.nonblack;
  else if (s.first_black_t < 0) s.first_black_t = t;
}

// A warm reset: U6 configured, the channels in `lit` on, OE_245 low (U7 driving), as a reset mid-frame leaves it
// (F15, DEFECT_REGISTER line 8073-8075).
static void warm(Rig& r, uint8_t lit, double amps) {
  r.b.u6.cfg[0] = 0xF0;
  r.b.u6.cfg[1] = 0xF9;
  r.b.u6.out[0] = lit;
  r.b.u6.out[1] = 0x04;
  r.b.pgood_delay_ms = 0;
  for (int c = 0; c < 4; ++c) {
    r.b.ina[c].set_volts(24.0);
    r.b.ina[c].set_amps((lit >> c) & 1 ? amps : 0.0);
  }
}

static bool all_held_but(const WledPath& w, int ch) {
  for (int c = 0; c < 4; ++c) {
    const bool want = c != ch;
    if (w.held[ledv20gate::kPins[c][0]] != want || w.held[ledv20gate::kPins[c][1]] != want) return false;
  }
  return true;
}

TEST(gate_pins_are_the_f12_list) {
  // DEFECT_REGISTER line 7094-7095: GPIO16/GPIO4 (CH1), GPIO17/GPIO27 (CH2), GPIO25/GPIO14 (CH3), GPIO26/GPIO12 (CH4).
  const uint8_t want[4][2] = {{16, 4}, {17, 27}, {25, 14}, {26, 12}};
  for (int c = 0; c < 4; ++c) CHECK(ledv20gate::kPins[c][0] == want[c][0] && ledv20gate::kPins[c][1] == want[c][1]);
}

TEST(warm_lit_ch1_with_a_wled_bus_on_gpio16_sees_only_black_then_goes_off) {
  Rig r;
  warm(r, 0x01, 3.0);
  r.b.step(0);
  CHECK(r.c.begin(0));
  uint8_t g = ledv20gate::state_of(r.c);
  CHECK(g == 0x01 && ledv20gate::blanking(g));
  CHECK(r.b.shdn(0) && r.b.u6.out[1] == 0x04);  // F6: SHDN and OE_245 as read
  WledPath w(r.b, 60);
  Seen s;
  // 3 A: the library keeps CH1 on (F6/F11: off only under 1 A); every frame that reaches it is black.
  for (int i = 0; i < 30; ++i) {
    r.t += 10;
    wled_frame(g, w, PIN_LED_DAT1, s, r.t);
    r.b.step(r.t);
    r.c.tick(r.t, r.a);
    g = ledv20gate::state_of(r.c);
  }
  CHECK(r.c.channel(0).state == ledv20::ChState::On && r.b.shdn(0));
  CHECK(s.frames == 30 && s.nonblack == 0);
  CHECK(all_held_but(w, 0));  // F12: the three off channels' DAT and CLK held low
  // The strip goes dark under the black frames: under 1 A, SHDN low, OE_245 high.
  r.b.ina[0].set_amps(0.05);
  int64_t t_off = -1;
  for (int i = 0; i < 30; ++i) {
    r.t += 10;
    wled_frame(g, w, PIN_LED_DAT1, s, r.t);
    r.b.step(r.t);
    r.c.tick(r.t, r.a);
    g = ledv20gate::state_of(r.c);
    if (t_off < 0 && !r.b.shdn(0)) t_off = r.t;
  }
  CHECK(r.c.channel(0).state == ledv20::ChState::Off && r.c.channel(0).why == ledv20::Why::WarmIdle);
  CHECK(t_off > 0 && s.first_black_t >= 0 && s.first_black_t < t_off);  // F15: blanked before SHDN low
  CHECK((r.b.u6.out[1] >> 1) & 1);                                      // F12: OE_245 high, nothing is on
  CHECK(g == 0 && !ledv20gate::blanking(g));
  const int blacks = w.blacks;
  wled_frame(g, w, PIN_LED_DAT1, s, r.t);
  CHECK(all_held_but(w, -1));  // CH1 is off now: its pins are held too (F12)
  CHECK(w.blacks == blacks);   // frames are no longer forced black
  CHECK(s.nonblack == 0);
  CHECK(r.b.u6.guard_violations == 0);
}

TEST(warm_lit_ch2_keeps_a_wled_bus_on_gpio16_off_ch1) {
  // OE_245 is shared by all eight lines (F12, line 7087-7089): while it is low for CH2, CH1 (off) must get nothing.
  Rig r;
  warm(r, 0x02, 3.0);
  r.b.step(0);
  CHECK(r.c.begin(0));
  uint8_t g = ledv20gate::state_of(r.c);
  CHECK(g == 0x02);
  WledPath w(r.b, 60);
  Seen ch1, ch2;
  for (int i = 0; i < 20; ++i) {
    r.t += 10;
    CHECK(w.oe245_low());
    wled_frame(g, w, PIN_LED_DAT1, ch1, r.t);  // the default WLED bus, GPIO16 (wled00/const.h:683)
    wled_frame(g, w, PIN_LED_DAT2, ch2, r.t);  // a second bus on CH2's own pin
    r.b.step(r.t);
    r.c.tick(r.t, r.a);
    g = ledv20gate::state_of(r.c);
  }
  CHECK(ch1.frames == 0);
  CHECK(ch2.frames == 20 && ch2.nonblack == 0);
  CHECK(all_held_but(w, 1));
}

TEST(cold_start_is_unchanged_and_holds_every_channel_pin) {
  Rig r;
  r.b.step(0);
  CHECK(r.c.begin(0));
  // REVISION_PROPOSAL 7 step 3 (lines 807-808): 02h=00h, 03h=06h, 04h=05h=00h, then 06h=F0h, 07h=F9h; nothing else.
  std::vector<std::pair<uint8_t, uint8_t> > want;
  want.push_back(std::make_pair(2, 0x00));
  want.push_back(std::make_pair(3, 0x06));
  want.push_back(std::make_pair(4, 0x00));
  want.push_back(std::make_pair(5, 0x00));
  want.push_back(std::make_pair(6, 0xF0));
  want.push_back(std::make_pair(7, 0xF9));
  CHECK(r.b.u6.writes == want);
  const uint8_t g = ledv20gate::state_of(r.c);
  CHECK(g == 0 && !ledv20gate::blanking(g));
  WledPath w(r.b, 60);
  Seen s;
  wled_frame(g, w, PIN_LED_DAT1, s, r.t);
  CHECK(w.blacks == 0 && w.px[0] == kOrange);  // WLED's frame is left as it is
  CHECK(!w.oe245_low() && s.frames == 0);      // U7 off (OE_245 high), as before
  CHECK(all_held_but(w, -1));                  // F12: every channel pin held low, a bus's pins too
}

TEST(before_the_controller_reads_u6_frames_are_black_and_no_pin_is_touched) {
  fake::Board b;
  WledPath w(b, 8);
  for (uint32_t& v : w.px) v = kOrange;
  ledv20gate::on_frame(ledv20gate::kUnknown, w);
  CHECK(w.black() && w.blacks == 1);
  for (bool h : w.held) CHECK(!h);
  CHECK(!ledv20gate::blanking(ledv20gate::kUnknown));
}

TEST(i2c_error_while_blanking_holds_every_channel_pin) {
  Rig r;
  warm(r, 0x01, 3.0);
  r.b.step(0);
  CHECK(r.c.begin(0));
  r.b.bus.nack.insert(TCA9535_ADDR);
  r.t += 10;
  r.b.step(r.t);
  r.c.tick(r.t, r.a);
  CHECK(r.c.i2c_fault() && r.c.channel(0).state == ledv20::ChState::Faulted);
  const uint8_t g = ledv20gate::state_of(r.c);
  CHECK(g == 0);
  WledPath w(r.b, 8);
  Seen s;
  wled_frame(g, w, PIN_LED_DAT1, s, r.t);
  CHECK(all_held_but(w, -1) && s.frames == 0);  // U6 cannot be reached: no data to any strip
}

// ---------------------------------------------------------------- warm-reset force-off (F6 timeout)
// A channel found lit that never reads under 1 A goes off by the normal off path once the timeout has run from
// begin(); owner decision 2026-12-28 ("Add a timeout"). Frames are then no longer forced black.

static std::string note(const Rig& r) {
  ledv20::Channel ch[ledv20::NCH];
  for (int c = 0; c < ledv20::NCH; ++c) ch[c] = r.c.channel(c);
  char buf[160];
  return ledv20gate::warm_note(ledv20gate::state_of(r.c), ch, r.c.warm_off_ms(), buf, sizeof(buf));
}

// One 10 ms step: a WLED frame toward `pin` with the gate as it stands, then the board and the controller.
static void step(Rig& r, uint8_t& g, WledPath& w, uint8_t pin, Seen& s) {
  r.t += 10;
  wled_frame(g, w, pin, s, r.t);
  r.b.step(r.t);
  r.c.tick(r.t, r.a);
  g = ledv20gate::state_of(r.c);
}

static bool saw(ledv20::Controller& c, ledv20::Why why) {
  ledv20::Event e;
  bool hit = false;
  while (c.pop_event(e)) hit = hit || e.why == why;
  return hit;
}

TEST(warm_off_setting_defaults_to_10_s_and_clamps_to_1_600) {
  CHECK(ledv20gate::kWarmOffDefaultS == 10);
  CHECK(ledv20gate::clamp_warm_off_s(0) == 1 && ledv20gate::clamp_warm_off_s(-5) == 1);
  CHECK(ledv20gate::clamp_warm_off_s(10) == 10 && ledv20gate::clamp_warm_off_s(601) == 600);
  fake::Board b;
  ledv20::Controller c(b.bus);
  CHECK(c.warm_off_ms() == 0);  // the library alone (bring-up console): no timeout, as before
}

TEST(warm_stuck_at_1_a_goes_off_at_the_timeout_not_before) {
  Rig r;
  warm(r, 0x01, 1.0);  // F11: off only under 1 A, so 1.0 A keeps it on
  r.c.set_warm_off_ms(10000);
  r.b.step(0);
  CHECK(r.c.begin(0));
  uint8_t g = ledv20gate::state_of(r.c);
  WledPath w(r.b, 60);
  Seen s;
  int64_t t_off = -1;
  while (r.t < 12000) {
    step(r, g, w, PIN_LED_DAT1, s);
    if (t_off < 0 && !r.b.shdn(0)) t_off = r.t;
    if (r.t == 9990) {
      CHECK(r.c.channel(0).state == ledv20::ChState::On && r.b.shdn(0) && ledv20gate::blanking(g));
      CHECK(note(r) == "CH1 found lit: frames black until under 1 A, at most 10 s (F6)");
    }
  }
  CHECK(t_off == 10000);  // not before the timeout, and on the first tick at it
  CHECK(r.c.channel(0).state == ledv20::ChState::Off && r.c.channel(0).why == ledv20::Why::WarmTimeout);
  CHECK(r.c.channel(0).adopted_for_ms == 10000);
  CHECK(!r.c.i2c_fault());
  CHECK((r.b.u6.out[1] >> 1) & 1);  // normal off path: OE_245 high once nothing is on (F12)
  CHECK(g == 0 && !ledv20gate::blanking(g));
  CHECK(s.frames > 0 && s.nonblack == 0);  // every frame that reached CH1 while it was lit was black
  const int blacks = w.blacks;
  wled_frame(g, w, PIN_LED_DAT1, s, r.t);
  CHECK(all_held_but(w, -1));  // its pins are held low like any off channel
  CHECK(w.blacks == blacks);   // frames are no longer forced black
  CHECK(note(r) == "CH1 forced off after 10 s");
  CHECK(saw(r.c, ledv20::Why::WarmTimeout));
  CHECK(r.b.u6.guard_violations == 0);
}

TEST(warm_under_1_a_before_the_timeout_takes_todays_path_and_no_forced_off_note) {
  Rig r;
  warm(r, 0x01, 3.0);
  r.c.set_warm_off_ms(10000);
  r.b.step(0);
  CHECK(r.c.begin(0));
  uint8_t g = ledv20gate::state_of(r.c);
  WledPath w(r.b, 60);
  Seen s;
  int64_t t_off = -1;
  bool forced_note = false;
  while (r.t < 12000) {
    if (r.t == 2000) {
      CHECK(note(r) == "CH1 found lit: frames black until under 1 A, at most 10 s (F6)");
      r.b.ina[0].set_amps(0.05);  // the black frames took effect
    }
    step(r, g, w, PIN_LED_DAT1, s);
    if (t_off < 0 && !r.b.shdn(0)) t_off = r.t;
    forced_note = forced_note || note(r).find("forced off") != std::string::npos;
  }
  CHECK(t_off > 2000 && t_off <= 2200);  // the next CH1 result after the drop (one result per 50 ms)
  CHECK(r.c.channel(0).state == ledv20::ChState::Off && r.c.channel(0).why == ledv20::Why::WarmIdle);
  CHECK(r.c.channel(0).adopted_for_ms == static_cast<uint32_t>(t_off));
  CHECK(!forced_note && note(r).empty());
  CHECK(!saw(r.c, ledv20::Why::WarmTimeout));
  CHECK(s.nonblack == 0);
}

TEST(two_channels_lit_each_goes_off_by_its_own_path) {
  {  // CH1 drops under 1 A at 3 s, CH2 stays at 2 A
    Rig r;
    warm(r, 0x03, 2.0);
    r.c.set_warm_off_ms(10000);
    r.b.step(0);
    CHECK(r.c.begin(0));
    uint8_t g = ledv20gate::state_of(r.c);
    CHECK(g == 0x03);
    WledPath w(r.b, 60);
    Seen ch1, ch2;
    int64_t t1 = -1, t2 = -1;
    while (r.t < 12000) {
      if (r.t == 3000) r.b.ina[0].set_amps(0.05);
      wled_frame(g, w, PIN_LED_DAT1, ch1, r.t + 10);
      step(r, g, w, PIN_LED_DAT2, ch2);
      if (t1 < 0 && !r.b.shdn(0)) t1 = r.t;
      if (t2 < 0 && !r.b.shdn(1)) t2 = r.t;
      if (r.t == 5000) {
        CHECK(g == 0x02 && w.oe245_low());  // CH2 still lit: OE_245 stays low, frames still black
        CHECK(note(r) == "CH2 found lit: frames black until under 1 A, at most 10 s (F6)");
        CHECK(all_held_but(w, 1));  // CH1 off: its pins held low
      }
    }
    CHECK(t1 > 3000 && t1 <= 3200);
    CHECK(t2 == 10000);
    CHECK(r.c.channel(0).why == ledv20::Why::WarmIdle && r.c.channel(1).why == ledv20::Why::WarmTimeout);
    CHECK(r.c.channel(1).state == ledv20::ChState::Off);
    CHECK((r.b.u6.out[1] >> 1) & 1);
    CHECK(g == 0 && note(r) == "CH2 forced off after 10 s");
    CHECK(ch1.nonblack == 0 && ch2.nonblack == 0);
  }
  {  // both stay at 2 A: both off on the same tick
    Rig r;
    warm(r, 0x03, 2.0);
    r.c.set_warm_off_ms(10000);
    r.b.step(0);
    CHECK(r.c.begin(0));
    uint8_t g = ledv20gate::state_of(r.c);
    WledPath w(r.b, 60);
    Seen s;
    int64_t t1 = -1, t2 = -1;
    while (r.t < 12000) {
      step(r, g, w, PIN_LED_DAT1, s);
      if (t1 < 0 && !r.b.shdn(0)) t1 = r.t;
      if (t2 < 0 && !r.b.shdn(1)) t2 = r.t;
    }
    CHECK(t1 == 10000 && t2 == 10000);
    CHECK(r.c.channel(0).why == ledv20::Why::WarmTimeout && r.c.channel(1).why == ledv20::Why::WarmTimeout);
    CHECK((r.b.u6.out[1] >> 1) & 1);
    CHECK(note(r) == "CH1 forced off after 10 s; CH2 forced off after 10 s");
  }
}

TEST(i2c_error_at_the_force_off_turns_every_channel_off) {
  Rig r;
  warm(r, 0x03, 2.0);
  r.c.set_warm_off_ms(10000);
  r.b.step(0);
  CHECK(r.c.begin(0));
  uint8_t g = ledv20gate::state_of(r.c);
  WledPath w(r.b, 60);
  Seen s;
  while (r.t < 9990) step(r, g, w, PIN_LED_DAT1, s);
  CHECK(r.b.shdn(0) && r.b.shdn(1) && !r.c.i2c_fault());
  saw(r.c, ledv20::Why::None);  // drop earlier events
  r.b.bus.nack_write.insert(std::make_pair(static_cast<uint8_t>(TCA9535_ADDR), static_cast<uint8_t>(2)));  // U6 OUT0
  step(r, g, w, PIN_LED_DAT1, s);  // t = 10000: the force-off's SHDN write fails
  CHECK(r.c.i2c_fault());
  for (int c = 0; c < 2; ++c)
    CHECK(r.c.channel(c).state == ledv20::ChState::Faulted && r.c.channel(c).why == ledv20::Why::I2cError);
  CHECK(note(r).empty());  // not reported as forced off: the write did not land
  CHECK(g == 0);
  wled_frame(g, w, PIN_LED_DAT1, s, r.t);
  CHECK(all_held_but(w, -1));  // no data toward any strip
  ledv20::Event e;
  bool i2c = false, timeout = false;
  while (r.c.pop_event(e)) {
    i2c = i2c || e.why == ledv20::Why::I2cError;
    timeout = timeout || e.why == ledv20::Why::WarmTimeout;
  }
  CHECK(i2c && !timeout);
  r.b.bus.nack_write.clear();  // U6 answers again: SHDN low is retried on the next tick
  step(r, g, w, PIN_LED_DAT1, s);
  CHECK(!r.b.shdn(0) && !r.b.shdn(1));
}

int main(int argc, char** argv) {
  g_page = argc > 1 ? argv[1] : "../../sign_htm.h";
  for (size_t i = 0; i < tests().size(); ++i) {
    g_test = tests()[i].name;
    const int before = g_fail;
    tests()[i].fn();
    std::printf("%s %s\n", g_fail == before ? "ok  " : "FAIL", g_test);
  }
  std::printf("%zu tests, %d checks, %d failed\n", tests().size(), g_checks, g_fail);
  return g_fail ? 1 : 0;
}
