#!/usr/bin/env python3
"""
Flash ESP32 with retry: on FLASH_DATA failure, restart FLASH_BEGIN at the
failure address with erase_size=0 (no re-erase) to reset ROM seq counter,
then resend the failed block as seq 0 of the new session.

Usage: python flash_small_blocks.py [block_size] [delay_ms] [before_reset] [stub] [low_baud] [port]
"""
import sys, os, time, struct
os.chdir(os.path.dirname(os.path.abspath(__file__)))

BLOCK_SIZE   = int(sys.argv[1])   if len(sys.argv) > 1 else 256
DELAY_MS     = float(sys.argv[2]) if len(sys.argv) > 2 else 0
BEFORE_RESET = sys.argv[3]        if len(sys.argv) > 3 else "no_reset"
USE_STUB     = sys.argv[4]        != "no_stub" if len(sys.argv) > 4 else False
LOW_BAUD     = int(sys.argv[5])   if len(sys.argv) > 5 else 0
PORT         = sys.argv[6]        if len(sys.argv) > 6 else "/dev/ttyUSB0"
print(f"[*] block={BLOCK_SIZE}B  delay={DELAY_MS}ms  before={BEFORE_RESET}  stub={'yes' if USE_STUB else 'no'}  port={PORT}")

import esptool.loader
esptool.loader.ESPLoader.ESP_RAM_BLOCK    = BLOCK_SIZE
esptool.loader.ESPLoader.FLASH_WRITE_SIZE = BLOCK_SIZE
try:
    import esptool.targets.esp32
    esptool.targets.esp32.ESP32ROM.FLASH_WRITE_SIZE = BLOCK_SIZE
    esptool.targets.esp32.ESP32ROM.ESP_RAM_BLOCK    = BLOCK_SIZE
    print(f"[*] Patched ESP32ROM block size to {BLOCK_SIZE}")
except Exception as e:
    print(f"[!] Patch ESP32ROM: {e}")

from esptool.util import FatalError
_slip_reader_fn = esptool.loader.slip_reader

# After any FatalError inside slip_reader the generator closes; subsequent next()
# calls get StopIteration.  Patch read() to auto-reset the generator on that so
# the next caller gets a live generator rather than a permanently-dead one.
_orig_read = esptool.loader.ESPLoader.read
def _read_with_slip_reset(self):
    try:
        return _orig_read(self)
    except StopIteration:
        self._slip_reader = _slip_reader_fn(self._port, self.trace)
        raise
esptool.loader.ESPLoader.read = _read_with_slip_reset

# Retry non-FLASH_DATA commands (READ_REG, SPI flash cmds, etc.) on StopIteration.
# FLASH_DATA (op 0x03) is handled by _flash_block_with_retry below.
_orig_command = esptool.loader.ESPLoader.command
def _command_with_retry(self, op=None, data=b"", chk=0, wait_response=True, timeout=3):
    ESP_FLASH_DATA = 0x03
    for attempt in range(5):
        try:
            return _orig_command(self, op, data, chk, wait_response, timeout)
        except StopIteration:
            if op == ESP_FLASH_DATA or attempt >= 4:
                raise
            time.sleep(0.05)
            self._port.reset_input_buffer()
            self._slip_reader = _slip_reader_fn(self._port, self.trace)
esptool.loader.ESPLoader.command = _command_with_retry

# Capture flash_begin params so retry handler knows the base offset and total size
_flash_state  = {'offset': 0, 'total_size': 0}
_seq_offset   = 0   # ROM seq 0 corresponds to write_flash seq _seq_offset

_orig_flash_begin = esptool.loader.ESPLoader.flash_begin
def _patched_flash_begin(self, size, offset, *args, **kwargs):
    global _seq_offset
    _flash_state['offset']     = offset
    _flash_state['total_size'] = size
    _seq_offset = 0
    return _orig_flash_begin(self, size, offset, *args, **kwargs)
esptool.loader.ESPLoader.flash_begin = _patched_flash_begin

_orig_flash_block = esptool.loader.ESPLoader.flash_block
def _flash_block_with_retry(self, data, seq, timeout=3, encrypted=False):
    global _seq_offset
    adjusted = seq - _seq_offset

    for attempt in range(30):
        try:
            result = _orig_flash_block(self, data, adjusted, timeout, encrypted)
            if attempt > 0:
                print(f" recovered (attempt {attempt+1})")
            if DELAY_MS > 0:
                time.sleep(DELAY_MS / 1000.0)
            return result
        except (FatalError, StopIteration) as e:
            print(f"\n[!] seq {seq} (rom_seq {adjusted}) attempt {attempt+1}: {e}")
            # 0105 = format-invalid; ROM should NOT have incremented seq counter,
            # so retrying the same adjusted seq should be accepted.
            # Don't touch RTS (USB-C connector is fragile; toggling EN disconnects USB).
            # Don't try FLASH_END (ROM rejects it mid-session with 0106).
            # Just drain the line, reset the slip reader, and retry.
            time.sleep(0.15)
            try:
                self._port.reset_input_buffer()
            except Exception:
                pass
            self._slip_reader = _slip_reader_fn(self._port, self.trace)

    raise FatalError(f"seq {seq} failed after 30 attempts")
esptool.loader.ESPLoader.flash_block = _flash_block_with_retry

if LOW_BAUD:
    import esptool.cmds
    _orig_write_flash = esptool.cmds.write_flash
    def _write_flash_low_baud(esp, args):
        print(f"[*] Switching to {LOW_BAUD} baud...")
        esp.change_baud(LOW_BAUD)
        time.sleep(2.0)
        esp._port.reset_input_buffer()
        return _orig_write_flash(esp, args)
    esptool.cmds.write_flash = _write_flash_low_baud

import esptool
cmd = ["esptool", "--chip", "esp32", "--port", PORT, "--baud", "115200",
       "--before", BEFORE_RESET, "--after", "no_reset", "--connect-attempts", "20"]
if not USE_STUB:
    cmd.append("--no-stub")
cmd += ["write_flash", "--flash_size", "4MB", "0x0", "WLED_16.0.0_ESP32.bin"]
sys.argv = cmd

print(f"[*] {' '.join(sys.argv[1:])}")
if BEFORE_RESET == "no_reset":
    print("[*] Tap RESET on 'Connecting...'")
print()
esptool.main()
