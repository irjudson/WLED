"""
Tests for BFJ_PowerMonitor_MatrixControl usermod.

Mirrors the exact constants and formulas from BFJ_PowerMonitor_MatrixControl.cpp
so any change to the C++ math must be reflected here (and vice versa).
"""

import math
import json
import pytest

# ---- Constants (must match #defines in .cpp) ---------------------------------

INA_LSB_MA      = 0.2       # 200 µA per current register LSB
INA_CAL_VAL     = 4096
INA_CONFIG_VAL  = 0x399F

NTC_B           = 3950.0
NTC_T0_K        = 298.15    # 25 °C
NTC_R0          = 10000.0   # 10 kΩ nominal
NTC_RDIV        = 10000.0   # R9 (VCC-side resistor)
ADC_MAX         = 4095.0

OC_LIMIT_MA     = 3000.0    # default overcurrent limit
OT_LIMIT_C      = 70.0      # default over-temp limit


# ---- Pure Python implementations of the C++ formulas -------------------------

def ina_current_mA(raw_register: int) -> float:
    """int16 current register → milliamps.  Mirrors: ch_mA[i] = raw * INA_LSB_MA"""
    # Treat as signed 16-bit (two's complement)
    if raw_register > 32767:
        raw_register -= 65536
    return raw_register * INA_LSB_MA


def ina_bus_voltage_V(raw_register: int) -> float:
    """Raw bus-voltage register → volts.
    Mirrors: ch_V[i] = ((raw >> 3) & 0x1FFF) * 0.004f
    Bits 15:3 hold the value; LSB = 4 mV.  Bit 1 = CNVR, bit 0 = OVF (ignored).
    """
    return ((raw_register >> 3) & 0x1FFF) * 0.004


def ntc_adc_to_temp_C(adc_raw: float) -> float:
    """ADC reading (0–4095) → °C.
    Mirrors readTemp() in .cpp.
    Divider: +3V3 → R9(10kΩ) → IO35 → NTC → GND
    """
    if adc_raw < 1.0 or adc_raw > 4094.0:
        return float('nan')
    r = NTC_RDIV * adc_raw / (ADC_MAX - adc_raw)
    return 1.0 / (1.0 / NTC_T0_K + math.log(r / NTC_R0) / NTC_B) - 273.15


def ntc_temp_to_adc(temp_C: float) -> float:
    """Inverse: known temperature → expected ADC reading (for test fixtures)."""
    T_K = temp_C + 273.15
    r = NTC_R0 * math.exp(NTC_B * (1.0 / T_K - 1.0 / NTC_T0_K))
    return ADC_MAX * r / (r + NTC_RDIV)


def ina_calibration_check() -> int:
    """Verify CAL = 0.04096 / (current_LSB_A * R_shunt_ohm)."""
    current_lsb_A = INA_LSB_MA / 1000.0   # 0.0002 A
    r_shunt       = 0.05                   # 50 mΩ
    return round(0.04096 / (current_lsb_A * r_shunt))


# ---- INA219 math tests -------------------------------------------------------

class TestINA219Current:
    def test_zero(self):
        assert ina_current_mA(0) == pytest.approx(0.0)

    def test_positive(self):
        # 1000 LSBs → 200 mA
        assert ina_current_mA(1000) == pytest.approx(200.0)

    def test_full_scale_3A(self):
        # 3 A = 3000 mA → raw = 3000 / 0.2 = 15000
        assert ina_current_mA(15000) == pytest.approx(3000.0)

    def test_negative_current(self):
        # Reverse current: raw = -500 (stored as 0xFF06 = 65286 unsigned)
        assert ina_current_mA(65536 - 500) == pytest.approx(-100.0)

    def test_calibration_register(self):
        assert ina_calibration_check() == INA_CAL_VAL  # must be 4096

    def test_config_register(self):
        cfg = INA_CONFIG_VAL
        brng  = (cfg >> 13) & 0x1   # bus voltage range:  1 = 32V
        pg    = (cfg >> 11) & 0x3   # PGA gain:           3 = ±320mV
        badc  = (cfg >>  7) & 0xF   # bus ADC resolution: 3 = 12-bit
        sadc  = (cfg >>  3) & 0xF   # shunt ADC:          3 = 12-bit
        mode  =  cfg        & 0x7   # operating mode:     7 = continuous
        assert brng == 1,  "BRNG should be 32V"
        assert pg   == 3,  "PGA should be ±320mV"
        assert badc == 3,  "BADC should be 12-bit"
        assert sadc == 3,  "SADC should be 12-bit"
        assert mode == 7,  "MODE should be continuous shunt+bus"


class TestINA219BusVoltage:
    def test_zero(self):
        assert ina_bus_voltage_V(0) == pytest.approx(0.0)

    def test_12v(self):
        # 12 V / 0.004 V = 3000 counts; stored in bits 15:3 → raw = 3000 << 3
        raw = 3000 << 3
        assert ina_bus_voltage_V(raw) == pytest.approx(12.0)

    def test_5v(self):
        raw = 1250 << 3   # 1250 * 4mV = 5.0 V
        assert ina_bus_voltage_V(raw) == pytest.approx(5.0)

    def test_ovf_cnvr_bits_ignored(self):
        # OVF (bit 0) and CNVR (bit 1) must not affect voltage reading
        raw_clean = 3000 << 3
        raw_flags = raw_clean | 0x3
        assert ina_bus_voltage_V(raw_clean) == pytest.approx(ina_bus_voltage_V(raw_flags))


# ---- NTC thermistor math tests -----------------------------------------------

class TestNTCThermistor:
    def test_25c_nominal(self):
        """At 25 °C NTC = R0 = 10 kΩ, divider is balanced → ADC ≈ 2047."""
        adc = ntc_temp_to_adc(25.0)
        assert adc == pytest.approx(ADC_MAX / 2, abs=1.0)
        assert ntc_adc_to_temp_C(adc) == pytest.approx(25.0, abs=0.1)

    def test_0c(self):
        """At 0 °C NTC resistance is higher → ADC reading is higher (more V across NTC)."""
        adc = ntc_temp_to_adc(0.0)
        assert adc > ADC_MAX / 2           # NTC > RDIV at 0°C
        assert ntc_adc_to_temp_C(adc) == pytest.approx(0.0, abs=0.5)

    def test_50c(self):
        """At 50 °C NTC resistance is lower → ADC reading is lower."""
        adc = ntc_temp_to_adc(50.0)
        assert adc < ADC_MAX / 2           # NTC < RDIV at 50°C
        assert ntc_adc_to_temp_C(adc) == pytest.approx(50.0, abs=0.5)

    def test_roundtrip_range(self):
        """temp → ADC → temp should be stable across operating range."""
        for temp in [-10, 0, 15, 25, 40, 60, 70]:
            adc = ntc_temp_to_adc(float(temp))
            result = ntc_adc_to_temp_C(adc)
            assert result == pytest.approx(temp, abs=0.1), f"Roundtrip failed at {temp}°C"

    def test_adc_limits_return_nan(self):
        """ADC at rail (0 or 4095) means open/shorted NTC → should return NaN."""
        assert math.isnan(ntc_adc_to_temp_C(0.0))
        assert math.isnan(ntc_adc_to_temp_C(4095.0))
        assert not math.isnan(ntc_adc_to_temp_C(2048.0))

    def test_over_temp_threshold(self):
        """Board should trip safety at 70 °C."""
        adc_safe = ntc_temp_to_adc(65.0)
        adc_fault = ntc_temp_to_adc(71.0)
        assert ntc_adc_to_temp_C(adc_safe)  < OT_LIMIT_C
        assert ntc_adc_to_temp_C(adc_fault) > OT_LIMIT_C


# ---- Safety logic tests ------------------------------------------------------

class TestSafetyLogic:
    def _check_safety(self, ch_mA_list, temp_C, oc_limit=OC_LIMIT_MA, ot_limit=OT_LIMIT_C):
        """Mirror checkSafety() from .cpp."""
        fault = False
        for mA in ch_mA_list:
            if mA > oc_limit:
                fault = True
                break
        if not math.isnan(temp_C) and temp_C > ot_limit:
            fault = True
        return fault

    def test_no_fault_nominal(self):
        assert not self._check_safety([100, 200, 150, 300], 35.0)

    def test_overcurrent_ch1(self):
        assert self._check_safety([3001, 100, 100, 100], 35.0)

    def test_overcurrent_ch3(self):
        assert self._check_safety([100, 100, 3001, 100], 35.0)

    def test_at_limit_no_fault(self):
        # Exactly at limit is not > limit → no fault
        assert not self._check_safety([3000, 3000, 3000, 3000], 70.0)

    def test_over_temp_fault(self):
        assert self._check_safety([100, 100, 100, 100], 70.1)

    def test_nan_temp_no_fault(self):
        # NaN temp (disconnected sensor) must not trigger over-temp shutdown
        assert not self._check_safety([100, 100, 100, 100], float('nan'))


# ---- WLED info panel JSON structure tests ------------------------------------

class TestWLEDInfoPanelJSON:
    """
    WLED renders the 'u' object from /json/info as a table.
    Each key maps to an array: [value, " unit"] displays as  "value unit"
                               ["string"]        displays as  "string"
    Verify addToJsonInfo() would produce valid renderable output.
    """

    def _build_info_json(self, ch_mA, ch_V, ch_ok, temp_C, safety_tripped):
        """Python equivalent of addToJsonInfo() in the C++ class."""
        u = {}
        labels = ["CH1 Current", "CH2 Current", "CH3 Current", "CH4 Current"]
        for i, label in enumerate(labels):
            if ch_ok[i]:
                u[label] = [round(ch_mA[i], 2), " mA"]
            else:
                u[label] = ["N/A"]

        if not math.isnan(temp_C):
            u["Board Temp"] = [int(temp_C), " °C"]
        else:
            u["Board Temp"] = ["N/A"]

        if safety_tripped:
            u["Safety"] = ["SHUTDOWN ACTIVE"]

        return {"u": u}

    def test_normal_operation(self):
        ch_mA = [450.0, 820.0, 1200.0, 300.0]
        ch_V  = [12.0, 12.0, 12.0, 12.0]
        ch_ok = [True, True, True, True]
        info  = self._build_info_json(ch_mA, ch_V, ch_ok, 38.0, False)

        u = info["u"]
        assert u["CH1 Current"] == [450.0, " mA"]
        assert u["CH2 Current"] == [820.0, " mA"]
        assert u["CH3 Current"] == [1200.0, " mA"]
        assert u["CH4 Current"] == [300.0, " mA"]
        assert u["Board Temp"]  == [38, " °C"]
        assert "Safety" not in u

    def test_missing_sensors_show_na(self):
        info = self._build_info_json([0]*4, [0]*4, [False]*4, float('nan'), False)
        u = info["u"]
        for label in ["CH1 Current", "CH2 Current", "CH3 Current", "CH4 Current"]:
            assert u[label] == ["N/A"]
        assert u["Board Temp"] == ["N/A"]

    def test_partial_sensors(self):
        """Mixed present/absent channels render correctly."""
        ch_ok = [True, False, True, False]
        ch_mA = [500.0, 0.0, 750.0, 0.0]
        info  = self._build_info_json(ch_mA, [0]*4, ch_ok, 42.0, False)
        u = info["u"]
        assert u["CH1 Current"] == [500.0, " mA"]
        assert u["CH2 Current"] == ["N/A"]
        assert u["CH3 Current"] == [750.0, " mA"]
        assert u["CH4 Current"] == ["N/A"]

    def test_safety_shutdown_shown(self):
        info = self._build_info_json([4000.0]*4, [0]*4, [True]*4, 25.0, True)
        assert info["u"]["Safety"] == ["SHUTDOWN ACTIVE"]

    def test_json_serialisable(self):
        """The whole structure must be JSON-serialisable (no NaN, no special types)."""
        info = self._build_info_json([123.4, 567.8, 910.0, 0.1], [0]*4,
                                     [True]*4, 55.0, False)
        serialised = json.dumps(info)
        recovered  = json.loads(serialised)
        assert recovered["u"]["CH1 Current"][0] == pytest.approx(123.4, abs=0.01)

    def test_wled_two_element_array_convention(self):
        """
        WLED info panel convention: [numeric, " unit"] → renders as "numeric unit".
        Every present channel must follow this exact two-element pattern.
        """
        ch_mA = [1000.0, 2000.0, 500.0, 100.0]
        info  = self._build_info_json(ch_mA, [0]*4, [True]*4, 25.0, False)
        for label in ["CH1 Current", "CH2 Current", "CH3 Current", "CH4 Current"]:
            arr = info["u"][label]
            assert len(arr) == 2,              f"{label}: expected [value, unit]"
            assert isinstance(arr[0], float),  f"{label}: first element must be numeric"
            assert isinstance(arr[1], str),    f"{label}: second element must be unit string"
            assert arr[1].strip(),             f"{label}: unit string must not be blank"

    def test_temp_displays_as_integer_degrees(self):
        """Temperature is truncated to int before display (matches C++ cast)."""
        info = self._build_info_json([0]*4, [0]*4, [False]*4, 38.9, False)
        assert info["u"]["Board Temp"][0] == 38  # int(38.9) = 38, not rounded


# ---- End-to-end mock: INA219 register bytes → displayed milliamps ------------

class TestEndToEnd:
    """
    Simulate a complete INA219 I2C read cycle and verify the value
    that would appear in the WLED info panel.
    """

    def _mock_i2c_current_register(self, desired_mA: float) -> bytes:
        """Build the 2-byte I2C payload the INA219 would return for a given current."""
        raw = round(desired_mA / INA_LSB_MA)
        raw = max(-32768, min(32767, raw))
        # Pack as big-endian signed 16-bit (MSB first, as INA219 sends it)
        raw_unsigned = raw & 0xFFFF
        return bytes([(raw_unsigned >> 8) & 0xFF, raw_unsigned & 0xFF])

    def _parse_i2c_current(self, payload: bytes) -> float:
        """Mirror the Wire.read() + read() pattern in inaReadReg."""
        raw = (payload[0] << 8) | payload[1]
        return ina_current_mA(raw)

    @pytest.mark.parametrize("target_mA", [0, 100, 500, 1000, 2000, 2999, -50])
    def test_roundtrip_current(self, target_mA):
        payload  = self._mock_i2c_current_register(float(target_mA))
        measured = self._parse_i2c_current(payload)
        assert measured == pytest.approx(target_mA, abs=INA_LSB_MA)

    def test_overcurrent_triggers_at_3001mA(self):
        payload  = self._mock_i2c_current_register(3001.0)
        measured = self._parse_i2c_current(payload)
        assert measured > OC_LIMIT_MA

    def test_safe_current_does_not_trigger(self):
        payload  = self._mock_i2c_current_register(2999.0)
        measured = self._parse_i2c_current(payload)
        assert measured <= OC_LIMIT_MA
