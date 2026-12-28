// What WLED's frames may do on the eight channel data lines (U7 inputs), decided before every frame.
// Portable C++11; host-tested with the real ledv20::Controller.
//
// LED repo controller/hardware/v2.0/DEFECT_REGISTER.md:
//   F6 (lines 6938-6941): on a warm reset a lit channel keeps SHDN and OE_245 as read "until each lit channel is
//     blanked and its INA228 reads under 1 A (F11); then its SHDN goes low and F12 governs its bus".
//   F11 (lines 7071-7072): "blank its strip and wait until its INA228 reads under 1 A before SHDN goes low".
//   F12 (lines 7092-7095): while a channel's SHDN is low, "detach its DAT and CLK GPIOs from RMT/SPI and hold them
//     low, or stop that bus".
//   F15 (lines 8066-8071): "F6's warm-reset path blanks each lit channel before its SHDN goes low".
//
// Blank = every frame toward the strip is black, sent by the WLED bus on that channel's pins (only WLED knows the
// strip's type and length). The library already holds SHDN high until the channel's current is under 1 A, then
// turns it off (Why::WarmIdle) and raises OE_245 when no channel is on; a channel still at 1 A or more when the
// force-off time has run out goes off by the same path (Why::WarmTimeout). This file adds the data side:
//   - a channel found lit at a warm reset and still on: its pins are left to its WLED bus, and the whole frame is
//     black, so nothing but black reaches it;
//   - every other channel (SHDN low in this build, which switches no channel on): DAT and CLK are detached from
//     their bus and held low before every frame (F12);
//   - before the controller has read U6 (WLED's beginStrip() frame, wled.cpp:636): the frame is black and no pin
//     is touched, since which channel is lit is not known yet.
#pragma once
#include <stdint.h>
#include <stdio.h>

#include "channel_ctrl.h"
#include "pins.h"

namespace ledv20gate {

const uint8_t kUnknown = 0x80;  // the controller has not read U6 yet

const uint8_t kPins[ledv20::NCH][2] = {{PIN_LED_DAT1, PIN_LED_CLK1}, {PIN_LED_DAT2, PIN_LED_CLK2},
                                       {PIN_LED_DAT3, PIN_LED_CLK3}, {PIN_LED_DAT4, PIN_LED_CLK4}};

// Warm-reset force-off time, a WLED setting (LedControllerV20:warmOffS), in seconds. No spec value exists
// (readme "Warm reset"); 10 s is a choice, not a measured or specified figure.
const uint16_t kWarmOffDefaultS = 10;
const uint16_t kWarmOffMinS = 1;
const uint16_t kWarmOffMaxS = 600;
inline uint16_t clamp_warm_off_s(long s) {
  return static_cast<uint16_t>(s < kWarmOffMinS ? kWarmOffMinS : s > kWarmOffMaxS ? kWarmOffMaxS : s);
}

// Bit c set: channel c was found lit at a warm reset (F6) and is still on, so it is being blanked.
inline uint8_t state_of(const ledv20::Controller& c) {
  uint8_t s = 0;
  for (int ch = 0; ch < ledv20::NCH; ++ch) {
    const ledv20::Channel& k = c.channel(ch);
    if (k.adopted && k.state == ledv20::ChState::On) s = static_cast<uint8_t>(s | (1u << ch));
  }
  return s;
}

// True while some channel is being blanked: WLED must keep sending (black) frames even when it is off.
inline bool blanking(uint8_t s) { return !(s & kUnknown) && (s & 0x0F) != 0; }

// Called last before WLED paints a frame into its buses.
// Port: void hold_low(uint8_t pin) detaches the pin from any peripheral and drives it low;
//       void black_frame() sets every pixel of the frame to black.
template <class Port>
void on_frame(uint8_t s, Port& port) {
  if (s & kUnknown) {
    port.black_frame();
    return;
  }
  if (s & 0x0F) port.black_frame();
  for (int ch = 0; ch < ledv20::NCH; ++ch) {
    if ((s >> ch) & 1) continue;
    port.hold_low(kPins[ch][0]);
    port.hold_low(kPins[ch][1]);
  }
}

// The Info panel's "Warm reset" line, or "" when there is nothing to say. ch: the four channels as last seen;
// timeout_ms: the controller's warm-reset force-off time (Controller::warm_off_ms()).
//   lit and being blanked: "CH1 found lit: frames black until under 1 A, at most 10 s (F6)"
//   off by the timeout:     "CH2 forced off after 10 s" (stays until the channel is next switched)
inline const char* warm_note(uint8_t s, const ledv20::Channel* ch, uint32_t timeout_ms, char* out, size_t n) {
  out[0] = 0;
  size_t k = 0;
  const auto put = [&](const char* fmt, unsigned a) {
    if (k >= n) return;
    const int w = snprintf(out + k, n - k, fmt, a);
    if (w > 0) k += static_cast<size_t>(w);
  };
  if (blanking(s)) {
    for (int c = 0; c < ledv20::NCH; ++c)
      if ((s >> c) & 1) put(k ? ", CH%u" : "CH%u", static_cast<unsigned>(c + 1));
    put(" found lit: frames black until under 1 A, at most %u s (F6)", static_cast<unsigned>((timeout_ms + 500) / 1000));
  }
  for (int c = 0; c < ledv20::NCH; ++c) {
    if (ch[c].state != ledv20::ChState::Off || ch[c].why != ledv20::Why::WarmTimeout) continue;
    put(k ? "; CH%u" : "CH%u", static_cast<unsigned>(c + 1));
    put(" forced off after %u s", static_cast<unsigned>((ch[c].adopted_for_ms + 500) / 1000));
  }
  return out;
}

}  // namespace ledv20gate
