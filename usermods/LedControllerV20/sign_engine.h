// MAX7219 matrix sign for LED Controller v2.0 (J4): settings, 5x7 font, scroll/static/blink engine and the
// MAX7219 byte stream. Portable C++11: no Arduino, no RTOS, no I/O; host-tested in test/host.
// Ported from the v1.0 usermod BFJ_PowerMonitor_MatrixControl.cpp (font, renderMessage(), updateDisplay(),
// maxEach()), with the firmware plan's decision D1: sign on/off at run time and messages of 200 characters.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace ledv20sign {

const int MSG_MAX = 200;     // characters (plan D1)
const int CHIPS_MAX = 8;     // 8x8 modules in the chain
const int SPEED_MIN = 1, SPEED_MAX = 10;
const int GROUPS_MAX = 14;   // latch groups in one frame (see Engine::build)
const int GROUP_BYTES = 2 * CHIPS_MAX;

enum Mode : uint8_t { Scroll = 0, Static = 1, Blink = 2 };

// MAX7219 registers (datasheet 19-4452, Table 2).
enum Reg : uint8_t {
  NOOP = 0x00, DIGIT0 = 0x01, DECODE = 0x09, INTENSITY = 0x0A, SCAN_LIMIT = 0x0B, SHUTDOWN = 0x0C, DISPLAY_TEST = 0x0F
};

// 95 printable ASCII characters, 0x20-0x7E. One byte per column, bit 0 = top row, bit 6 = bottom row.
extern const uint8_t FONT5x7[95][5];

struct Settings {
  bool on;            // sign on/off (D1)
  uint8_t mode;       // Mode
  uint8_t speed;      // scroll: ticks per column; blink: ticks per toggle (1 = fastest)
  uint8_t intensity;  // 0-15
  uint8_t chips;      // 1-CHIPS_MAX
  char msg[MSG_MAX + 1];
};

Settings defaults();
// Brings every field into range: mode modulo 3, speed 1-10, intensity 0-15, chips 1-8, msg terminated.
void clamp(Settings& s);
// Copies at most MSG_MAX characters of src into dst (MSG_MAX + 1 bytes). True if dst changed.
bool set_text(char* dst, const char* src);

// One frame for J4: groups of 2 x chips bytes, each latched by its own CS rising edge.
struct Frame {
  uint8_t groups;
  uint8_t len;  // bytes per group
  uint8_t bytes[GROUPS_MAX][GROUP_BYTES];
};

class Engine {
 public:
  Engine();
  // Takes new settings; the animation restarts when the message, mode or module count changed.
  void apply(const Settings& s);
  const Settings& settings() const { return s_; }
  // One 50 ms tick of the animation (the v1.0 MAT_INTERVAL).
  void step();
  // Pixels now: fb[row][chip], bit 7 = the chip's leftmost column.
  void frame(uint8_t fb[8][CHIPS_MAX]) const;
  // Everything J4 needs this tick, so a sign plugged in late, or reset, is set up by the next frame.
  // On: display test off, decode off, scan limit 7, intensity, the eight rows, shutdown off (display on).
  // Off: shutdown on (display blank) only.
  void build(Frame& f) const;

  // The message as a column strip: a blank lead-in one display wide, then 5 columns and 1 blank per character.
  uint16_t length() const;
  uint8_t column(uint16_t i) const;
  uint16_t pos() const { return pos_; }
  bool blink_visible() const { return blink_on_; }

 private:
  void restart();
  uint8_t cols() const { return static_cast<uint8_t>(s_.chips * 8); }
  Settings s_;
  uint16_t nchars_;
  uint16_t pos_;
  uint8_t tick_, btick_;
  bool blink_on_;
};

// MAX7219 encoding. The first word shifted in ends in the chip farthest from J4, so chip n-1 goes first.
size_t encode_all(uint8_t reg, uint8_t data, uint8_t chips, uint8_t* out);
size_t encode_row(const uint8_t fb[8][CHIPS_MAX], uint8_t row, uint8_t chips, uint8_t* out);

}  // namespace ledv20sign
