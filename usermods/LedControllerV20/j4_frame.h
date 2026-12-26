// Sends one sign frame to J4 through U8. Portable C++11; host-tested with the real ledv20::Controller.
//
// Order (firmware contract F13, DEFECT_REGISTER.md lines 7910-7916 and 6945 of the LED repo):
//   1. MATRIX_CS low, so LOAD does not rise when U8's outputs come on;
//   2. OE_125 low through the controller (U6 P12), never by a raw expander write;
//   3. each latch group: CS low, the bytes at the F13 clock, CS high (the MAX7219 latches on that edge);
//   4. OE_125 high again: U8 off, R89-R91 hold J4's lines low.
// The port runs the clock at J4_SPI_HZ.
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "board_config.h"
#include "channel_ctrl.h"
#include "sign_engine.h"

namespace ledv20sign {

// F13: the J4 clock, from the spec (board_config.h, hw gen fw). The clock on the pins is checked at the bench.
const uint32_t J4_SPI_HZ = static_cast<uint32_t>(F13_J4_SPI_MAX_HZ);
static_assert(F13_J4_SPI_MAX_HZ <= 1e6, "F13: the J4 matrix clock is 1 MHz or less");

// The controller owns U6: OE_125 moves only through it.
struct ControllerGate {
  ledv20::Controller& c;
  explicit ControllerGate(ledv20::Controller& ctl) : c(ctl) {}
  bool open(uint32_t now) { return c.j4_open(now) == ledv20::Refuse::Ok; }
  bool close(uint32_t now) { return c.j4_close(now); }
};

enum class J4Result : uint8_t { Ok, Refused, CloseFailed };

// Gate: bool open(uint32_t now) and bool close(uint32_t now).
// Port: void cs(bool high) and void transfer(const uint8_t* d, size_t n).
template <class Gate, class Port>
J4Result send_frame(Gate& gate, Port& port, const Frame& f, uint32_t now) {
  port.cs(false);
  if (!gate.open(now)) return J4Result::Refused;
  for (uint8_t g = 0; g < f.groups; ++g) {
    if (g) port.cs(false);
    port.transfer(f.bytes[g], f.len);
    port.cs(true);
  }
  return gate.close(now) ? J4Result::Ok : J4Result::CloseFailed;
}

}  // namespace ledv20sign
