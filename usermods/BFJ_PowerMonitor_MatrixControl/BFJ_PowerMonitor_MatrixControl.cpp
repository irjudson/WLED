#include "wled.h"
#include <Wire.h>
#include "sign_htm.h"

// Buffalo Jump Forge — LED Controller v1.0
// Power Monitor + Matrix Sign usermod
// Hardware: 4× INA219 (I2C), NTC on GPIO35, MAX7219 matrix via GPIO32/33/27

// ---- INA219 ------------------------------------------------------------------
static const uint8_t INA_ADDRS[4] = {0x40, 0x41, 0x44, 0x45};
#define INA_REG_CONFIG   0x00
#define INA_REG_BUS_V    0x02
#define INA_REG_CURRENT  0x04
#define INA_REG_CALIB    0x05
#define INA_CONFIG_VAL   0x399F
#define INA_CAL_VAL      4096
#define INA_LSB_MA       0.2f

// ---- NTC thermistor ----------------------------------------------------------
#define NTC_PIN    35
#define NTC_B      3950.0f
#define NTC_T0_K   298.15f
#define NTC_R0     10000.0f
#define NTC_RDIV   10000.0f

// ---- MAX7219 bit-bang SPI ----------------------------------------------------
#define MAX_DIN  32
#define MAX_CLK  33
#define MAX_CS   27
#define MAX_CHIPS_MAX 8

#define MAX_REG_NOOP     0x00
#define MAX_REG_DECODE   0x09
#define MAX_REG_INTENS   0x0A
#define MAX_REG_SCANLIM  0x0B
#define MAX_REG_SHUTDOWN 0x0C

#define BFJ_PMC_USERMOD_ID  59

// ---- 5×7 bitmap font ---------------------------------------------------------
// 95 printable ASCII chars, 0x20 (' ') – 0x7E ('~'). Column-encoded:
// each byte = one column, bit 0 = row 0 (top), bit 6 = row 6 (bottom), bit 7 = 0.
static const uint8_t FONT5x7[][5] PROGMEM = {
    {0x00,0x00,0x00,0x00,0x00}, // ' '
    {0x00,0x00,0x5F,0x00,0x00}, // '!'
    {0x00,0x07,0x00,0x07,0x00}, // '"'
    {0x14,0x7F,0x14,0x7F,0x14}, // '#'
    {0x24,0x2A,0x7F,0x2A,0x12}, // '$'
    {0x23,0x13,0x08,0x64,0x62}, // '%'
    {0x36,0x49,0x55,0x22,0x50}, // '&'
    {0x00,0x05,0x03,0x00,0x00}, // '''
    {0x00,0x1C,0x22,0x41,0x00}, // '('
    {0x00,0x41,0x22,0x1C,0x00}, // ')'
    {0x14,0x08,0x3E,0x08,0x14}, // '*'
    {0x08,0x08,0x3E,0x08,0x08}, // '+'
    {0x00,0x50,0x30,0x00,0x00}, // ','
    {0x08,0x08,0x08,0x08,0x08}, // '-'
    {0x00,0x60,0x60,0x00,0x00}, // '.'
    {0x20,0x10,0x08,0x04,0x02}, // '/'
    {0x3E,0x51,0x49,0x45,0x3E}, // '0'
    {0x00,0x42,0x7F,0x40,0x00}, // '1'
    {0x42,0x61,0x51,0x49,0x46}, // '2'
    {0x21,0x41,0x45,0x4B,0x31}, // '3'
    {0x18,0x14,0x12,0x7F,0x10}, // '4'
    {0x27,0x45,0x45,0x45,0x39}, // '5'
    {0x3C,0x4A,0x49,0x49,0x30}, // '6'
    {0x01,0x71,0x09,0x05,0x03}, // '7'
    {0x36,0x49,0x49,0x49,0x36}, // '8'
    {0x06,0x49,0x49,0x29,0x1E}, // '9'
    {0x00,0x36,0x36,0x00,0x00}, // ':'
    {0x00,0x56,0x36,0x00,0x00}, // ';'
    {0x08,0x14,0x22,0x41,0x00}, // '<'
    {0x14,0x14,0x14,0x14,0x14}, // '='
    {0x00,0x41,0x22,0x14,0x08}, // '>'
    {0x02,0x01,0x51,0x09,0x06}, // '?'
    {0x32,0x49,0x79,0x41,0x3E}, // '@'
    {0x7E,0x11,0x11,0x11,0x7E}, // 'A'
    {0x7F,0x49,0x49,0x49,0x36}, // 'B'
    {0x3E,0x41,0x41,0x41,0x22}, // 'C'
    {0x7F,0x41,0x41,0x22,0x1C}, // 'D'
    {0x7F,0x49,0x49,0x49,0x41}, // 'E'
    {0x7F,0x09,0x09,0x09,0x01}, // 'F'
    {0x3E,0x41,0x49,0x49,0x7A}, // 'G'
    {0x7F,0x08,0x08,0x08,0x7F}, // 'H'
    {0x00,0x41,0x7F,0x41,0x00}, // 'I'
    {0x20,0x40,0x41,0x3F,0x01}, // 'J'
    {0x7F,0x08,0x14,0x22,0x41}, // 'K'
    {0x7F,0x40,0x40,0x40,0x40}, // 'L'
    {0x7F,0x02,0x04,0x02,0x7F}, // 'M'
    {0x7F,0x04,0x08,0x10,0x7F}, // 'N'
    {0x3E,0x41,0x41,0x41,0x3E}, // 'O'
    {0x7F,0x09,0x09,0x09,0x06}, // 'P'
    {0x3E,0x41,0x51,0x21,0x5E}, // 'Q'
    {0x7F,0x09,0x19,0x29,0x46}, // 'R'
    {0x46,0x49,0x49,0x49,0x31}, // 'S'
    {0x01,0x01,0x7F,0x01,0x01}, // 'T'
    {0x3F,0x40,0x40,0x40,0x3F}, // 'U'
    {0x1F,0x20,0x40,0x20,0x1F}, // 'V'
    {0x3F,0x40,0x38,0x40,0x3F}, // 'W'
    {0x63,0x14,0x08,0x14,0x63}, // 'X'
    {0x07,0x08,0x70,0x08,0x07}, // 'Y'
    {0x61,0x51,0x49,0x45,0x43}, // 'Z'
    {0x00,0x7F,0x41,0x41,0x00}, // '['
    {0x02,0x04,0x08,0x10,0x20}, // '\'
    {0x00,0x41,0x41,0x7F,0x00}, // ']'
    {0x04,0x02,0x01,0x02,0x04}, // '^'
    {0x40,0x40,0x40,0x40,0x40}, // '_'
    {0x00,0x01,0x02,0x04,0x00}, // '`'
    {0x20,0x54,0x54,0x54,0x78}, // 'a'
    {0x7F,0x48,0x44,0x44,0x38}, // 'b'
    {0x38,0x44,0x44,0x44,0x20}, // 'c'
    {0x38,0x44,0x44,0x48,0x7F}, // 'd'
    {0x38,0x54,0x54,0x54,0x18}, // 'e'
    {0x08,0x7E,0x09,0x01,0x02}, // 'f'
    {0x0C,0x52,0x52,0x52,0x3E}, // 'g'
    {0x7F,0x08,0x04,0x04,0x78}, // 'h'
    {0x00,0x44,0x7D,0x40,0x00}, // 'i'
    {0x20,0x40,0x44,0x3D,0x00}, // 'j'
    {0x7F,0x10,0x28,0x44,0x00}, // 'k'
    {0x00,0x41,0x7F,0x40,0x00}, // 'l'
    {0x7C,0x04,0x18,0x04,0x7C}, // 'm'
    {0x7C,0x08,0x04,0x04,0x78}, // 'n'
    {0x38,0x44,0x44,0x44,0x38}, // 'o'
    {0x7C,0x14,0x14,0x14,0x08}, // 'p'
    {0x08,0x14,0x14,0x18,0x7C}, // 'q'
    {0x7C,0x08,0x04,0x04,0x08}, // 'r'
    {0x48,0x54,0x54,0x54,0x20}, // 's'
    {0x04,0x3F,0x44,0x40,0x40}, // 't'
    {0x3C,0x40,0x40,0x40,0x7C}, // 'u'
    {0x1C,0x20,0x40,0x20,0x1C}, // 'v'
    {0x3C,0x40,0x30,0x40,0x3C}, // 'w'
    {0x44,0x28,0x10,0x28,0x44}, // 'x'
    {0x0C,0x50,0x50,0x50,0x3C}, // 'y'
    {0x44,0x64,0x54,0x4C,0x44}, // 'z'
    {0x00,0x08,0x36,0x41,0x00}, // '{'
    {0x00,0x00,0x7F,0x00,0x00}, // '|'
    {0x00,0x41,0x36,0x08,0x00}, // '}'
    {0x08,0x04,0x08,0x04,0x08}, // '~'
};

class BFJPowerMonitorMatrixControl : public Usermod {
private:
    bool enabled       = false;
    bool hwInitDone    = false;
    unsigned long lastUpdate     = 0;
    unsigned long updateInterval = 500;

    float ch_mA[4] = {};
    float ch_V[4]  = {};
    bool  ch_ok[4] = {};
    float temp_C   = NAN;

    float oc_limit_mA    = 3000.0f;
    float ot_limit_C     = 70.0f;
    bool  safety_tripped = false;

    // Matrix sign config
    bool    mat_enabled   = true;
    uint8_t mat_chips     = 4;      // number of 8×8 MAX7219 modules in chain
    uint8_t mat_intensity = 8;      // 0–15
    uint8_t mat_mode      = 0;      // 0=scroll, 1=static, 2=blink
    uint8_t mat_speed     = 3;      // scroll: ticks/pixel (1=fast,10=slow); blink: ticks/toggle
    char    mat_msg[65]   = "HELLO";

    // Framebuffer: fb[row][chip] — bit7=leftmost col of chip, bit0=rightmost
    uint8_t fb[8][MAX_CHIPS_MAX] = {};

    // Scroll engine
    static constexpr uint16_t SCROLL_BUF_SIZE = 512;
    uint8_t  scroll_buf[SCROLL_BUF_SIZE] = {};
    uint16_t scroll_len  = 0;
    uint16_t scroll_pos  = 0;
    uint8_t  scroll_tick = 0;
    uint8_t  blink_tick  = 0;
    bool     blink_on    = true;
    bool     msg_dirty   = true;

    unsigned long matLastUpdate = 0;
    static constexpr unsigned long MAT_INTERVAL = 50;  // 20 Hz matrix refresh

    bool _signRouteRegistered = false;

    static const char _name[];
    static const char _en[];

    // ---- INA219 ---------------------------------------------------------------

    bool inaWriteReg(uint8_t addr, uint8_t reg, uint16_t val) {
        Wire.beginTransmission(addr);
        Wire.write(reg);
        Wire.write((val >> 8) & 0xFF);
        Wire.write(val & 0xFF);
        return Wire.endTransmission() == 0;
    }

    bool inaReadReg(uint8_t addr, uint8_t reg, int16_t &out) {
        Wire.beginTransmission(addr);
        Wire.write(reg);
        if (Wire.endTransmission(false) != 0) return false;
        if (Wire.requestFrom(addr, (uint8_t)2) != 2) return false;
        out = ((int16_t)Wire.read() << 8) | Wire.read();
        return true;
    }

    bool inaInit(uint8_t i) {
        uint8_t a = INA_ADDRS[i];
        return inaWriteReg(a, INA_REG_CONFIG, INA_CONFIG_VAL) &&
               inaWriteReg(a, INA_REG_CALIB,  INA_CAL_VAL);
    }

    void inaUpdate(uint8_t i) {
        if (!ch_ok[i]) return;
        uint8_t a = INA_ADDRS[i];
        int16_t raw;
        if (inaReadReg(a, INA_REG_CURRENT, raw)) ch_mA[i] = raw * INA_LSB_MA;
        if (inaReadReg(a, INA_REG_BUS_V,   raw)) ch_V[i]  = ((raw >> 3) & 0x1FFF) * 0.004f;
    }

    // ---- NTC ------------------------------------------------------------------

    float readTemp() {
        uint32_t sum = 0;
        for (int s = 0; s < 4; s++) sum += analogRead(NTC_PIN);
        float adc = sum * 0.25f;
        if (adc < 1.0f || adc > 4094.0f) return NAN;
        float r = NTC_RDIV * adc / (4095.0f - adc);
        return 1.0f / (1.0f / NTC_T0_K + logf(r / NTC_R0) / NTC_B) - 273.15f;
    }

    // ---- MAX7219 low-level ----------------------------------------------------

    void maxShiftWord(uint8_t reg, uint8_t data) {
        for (int b = 7; b >= 0; b--) {
            digitalWrite(MAX_DIN, (reg  >> b) & 1);
            digitalWrite(MAX_CLK, HIGH);
            digitalWrite(MAX_CLK, LOW);
        }
        for (int b = 7; b >= 0; b--) {
            digitalWrite(MAX_DIN, (data >> b) & 1);
            digitalWrite(MAX_CLK, HIGH);
            digitalWrite(MAX_CLK, LOW);
        }
    }

    void maxAll(uint8_t reg, uint8_t data) {
        uint8_t n = min((uint8_t)MAX_CHIPS_MAX, mat_chips);
        digitalWrite(MAX_CS, LOW);
        for (uint8_t c = 0; c < n; c++) maxShiftWord(reg, data);
        digitalWrite(MAX_CS, HIGH);
    }

    // chipData[0] → chip 0 (closest to MCU DIN), chipData[n-1] → farthest
    void maxEach(uint8_t reg, const uint8_t *chipData) {
        uint8_t n = min((uint8_t)MAX_CHIPS_MAX, mat_chips);
        digitalWrite(MAX_CS, LOW);
        for (int c = n - 1; c >= 0; c--) maxShiftWord(reg, chipData[c]);
        digitalWrite(MAX_CS, HIGH);
    }

    void maxHwInit() {
        pinMode(MAX_DIN, OUTPUT);
        pinMode(MAX_CLK, OUTPUT);
        pinMode(MAX_CS,  OUTPUT);
        digitalWrite(MAX_CS,  HIGH);
        digitalWrite(MAX_CLK, LOW);
        delay(1);
        maxAll(MAX_REG_SHUTDOWN, 0x00);
        maxAll(MAX_REG_DECODE,   0x00);
        maxAll(MAX_REG_SCANLIM,  0x07);
        maxAll(MAX_REG_INTENS,   mat_intensity & 0x0F);
        for (uint8_t r = 1; r <= 8; r++) maxAll(r, 0x00);
        maxAll(MAX_REG_SHUTDOWN, 0x01);
    }

    // ---- Sign / font / scroll engine ------------------------------------------

    // Build scroll_buf from mat_msg. Buffer layout:
    //   [0 .. display_cols-1]  : blank lead-in (message enters from right)
    //   [display_cols .. end]  : font columns for each character, 5 cols + 1 blank gap
    // Wrapping scroll_pos over this buffer produces continuous looped scrolling.
    void renderMessage() {
        uint8_t display_cols = (uint8_t)min((int)(mat_chips * 8), MAX_CHIPS_MAX * 8);
        scroll_len = 0;

        for (uint8_t c = 0; c < display_cols && scroll_len < SCROLL_BUF_SIZE; c++)
            scroll_buf[scroll_len++] = 0x00;

        for (const char *p = mat_msg; *p != '\0' && scroll_len + 6 <= SCROLL_BUF_SIZE; p++) {
            uint8_t ch = (uint8_t)*p;
            if (ch < 0x20 || ch > 0x7E) ch = 0x3F;  // '?' for unmapped chars
            const uint8_t *glyph = FONT5x7[ch - 0x20];
            for (uint8_t col = 0; col < 5; col++)
                scroll_buf[scroll_len++] = pgm_read_byte(&glyph[col]);
            scroll_buf[scroll_len++] = 0x00;  // 1-pixel inter-character gap
        }

        // For non-scrolling modes, park at the first text column
        if (mat_mode != 0) {
            scroll_pos = (scroll_len > display_cols) ? display_cols : 0;
        } else {
            scroll_pos = 0;
        }
        scroll_tick = 0;
        blink_tick  = 0;
        blink_on    = true;
        msg_dirty   = false;
    }

    void maxWriteFB() {
        for (uint8_t row = 0; row < 8; row++)
            maxEach(row + 1, fb[row]);
    }

    void updateDisplay() {
        if (msg_dirty) renderMessage();
        if (scroll_len == 0) return;

        uint8_t n            = min((uint8_t)MAX_CHIPS_MAX, mat_chips);
        uint8_t display_cols = n * 8;
        bool    render       = true;

        switch (mat_mode) {
            case 1:  // static — position locked, no animation
                break;

            case 2:  // blink — toggle every mat_speed ticks
                if (++blink_tick >= mat_speed) {
                    blink_tick = 0;
                    blink_on   = !blink_on;
                }
                render = blink_on;
                break;

            default:  // scroll (mode 0)
                if (++scroll_tick >= mat_speed) {
                    scroll_tick = 0;
                    scroll_pos  = (scroll_pos + 1) % scroll_len;
                }
                break;
        }

        memset(fb, 0, sizeof(fb));

        if (render) {
            for (uint8_t col = 0; col < display_cols; col++) {
                uint16_t src      = (uint16_t)(scroll_pos + col) % scroll_len;
                uint8_t  col_data = scroll_buf[src];
                uint8_t  chip     = col / 8;
                uint8_t  bit_pos  = 7 - (col % 8);  // bit7 = leftmost column of chip
                for (uint8_t row = 0; row < 8; row++) {
                    if (col_data & (1u << row))
                        fb[row][chip] |= (1u << bit_pos);
                }
            }
        }

        maxWriteFB();
    }

    // ---- Safety ---------------------------------------------------------------

    void checkSafety() {
        bool fault = false;
        for (int i = 0; i < 4 && !fault; i++)
            if (ch_ok[i] && ch_mA[i] > oc_limit_mA) fault = true;
        if (!isnan(temp_C) && temp_C > ot_limit_C) fault = true;

        if (fault && !safety_tripped) {
            safety_tripped = true;
            briT = 0;
            stateUpdated(CALL_MODE_DIRECT_CHANGE);
        } else if (!fault) {
            safety_tripped = false;
        }
    }

    void hwInit() {
        for (int i = 0; i < 4; i++) ch_ok[i] = inaInit(i);
        pinMode(NTC_PIN, INPUT);
        if (mat_enabled) maxHwInit();
        hwInitDone = true;
    }

    void ensureSignPage() {
        if (!WLED_FS.exists("/sign.htm")) {
            File f = WLED_FS.open("/sign.htm", "w");
            if (f) {
                f.print(FPSTR(SIGN_HTM_CONTENT));
                f.close();
            }
        }
    }

public:
    void setup() override {
        ensureSignPage();
        if (enabled) hwInit();
    }

    void loop() override {
        if (!_signRouteRegistered) {
            server.on("/sign", HTTP_GET, [](AsyncWebServerRequest *r) {
                if (!handleFileRead(r, "/sign.htm"))
                    r->send_P(200, "text/html", SIGN_HTM_CONTENT);
            });
            _signRouteRegistered = true;
        }

        if (enabled && !hwInitDone) hwInit();
        if (!enabled || !hwInitDone) return;

        unsigned long now = millis();

        if (now - lastUpdate >= updateInterval) {
            lastUpdate = now;
            for (int i = 0; i < 4; i++) inaUpdate(i);
            temp_C = readTemp();
            checkSafety();
        }

        if (mat_enabled && now - matLastUpdate >= MAT_INTERVAL) {
            matLastUpdate = now;
            updateDisplay();
        }
    }

    void addToJsonState(JsonObject &root) override {
        if (!enabled) return;
        JsonObject top = root.createNestedObject(FPSTR(_name));
        top["matrixMsg"]       = (const char*)mat_msg;
        top["matrixMode"]      = mat_mode;
        top["matrixSpeed"]     = mat_speed;
        top["matrixIntensity"] = mat_intensity;
        top["matrixChips"]     = mat_chips;
    }

    void readFromJsonState(JsonObject &root) override {
        JsonObject top = root[FPSTR(_name)];
        if (top.isNull()) return;
        bool changed = false;
        JsonVariant v = top["matrixMsg"];
        if (!v.isNull()) {
            const char *s = v.as<const char*>();
            if (s && strcmp(s, mat_msg) != 0) {
                strncpy(mat_msg, s, 64); mat_msg[64] = '\0'; changed = true;
            }
        }
        if (!top["matrixMode"].isNull()) {
            mat_mode  = top["matrixMode"].as<uint8_t>() % 3; changed = true;
        }
        if (!top["matrixSpeed"].isNull()) {
            mat_speed = max((uint8_t)1, min((uint8_t)10, top["matrixSpeed"].as<uint8_t>())); changed = true;
        }
        if (!top["matrixIntensity"].isNull()) {
            mat_intensity = top["matrixIntensity"].as<uint8_t>() & 0x0F;
            if (mat_enabled && hwInitDone) maxAll(MAX_REG_INTENS, mat_intensity);
        }
        if (changed) msg_dirty = true;
    }

    void addToJsonInfo(JsonObject &root) override {
        if (!enabled) return;
        JsonObject user = root["u"];
        if (user.isNull()) user = root.createNestedObject("u");

        const char *cur_lbl[4] = {"CH1 Current","CH2 Current","CH3 Current","CH4 Current"};
        const char *pwr_lbl[4] = {"CH1 Power",  "CH2 Power",  "CH3 Power",  "CH4 Power"  };
        float total_A = 0.0f, total_W = 0.0f;

        for (int i = 0; i < 4; i++) {
            JsonArray a = user.createNestedArray(cur_lbl[i]);
            if (ch_ok[i]) {
                float A = ch_mA[i] / 1000.0f;
                float W = A * ch_V[i];
                total_A += A;
                total_W += W;
                a.add(roundf(A * 1000.0f) / 1000.0f);
                a.add(" A");
                JsonArray pw = user.createNestedArray(pwr_lbl[i]);
                pw.add(roundf(W * 100.0f) / 100.0f);
                pw.add(" W");
            } else {
                a.add("N/A");
            }
        }

        JsonArray tc = user.createNestedArray("Total Current");
        tc.add(roundf(total_A * 1000.0f) / 1000.0f); tc.add(" A");
        JsonArray tp = user.createNestedArray("Total Power");
        tp.add(roundf(total_W * 100.0f) / 100.0f); tp.add(" W");

        JsonArray t = user.createNestedArray("Board Temp");
        if (!isnan(temp_C)) { t.add((float)(int)temp_C); t.add(" \xc2\xb0""C"); }
        else t.add("N/A");

        if (safety_tripped) user.createNestedArray("Safety").add("SHUTDOWN ACTIVE");

        JsonArray sl = user.createNestedArray("Matrix Sign");
        sl.add("<a href='/sign' target='_blank'>Sign Control \xe2\x86\x97</a>");
        sl.add("");
    }

    void appendConfigData() override {
        oappend(SET_F("dd=addDropdown('BFJ_PowerMonitor_MatrixControl','matrixMode');"));
        oappend(SET_F("addOption(dd,'Scroll',0);"));
        oappend(SET_F("addOption(dd,'Static',1);"));
        oappend(SET_F("addOption(dd,'Blink',2);"));
        oappend(SET_F("addInfo('BFJ_PowerMonitor_MatrixControl:matrixMsg',1,'<br><a href=\"/sign\" target=\"_blank\">&#x2197; Sign Control</a>');"));
    }

    void addToConfig(JsonObject &root) override {
        JsonObject top = root.createNestedObject(FPSTR(_name));
        top[FPSTR(_en)]        = enabled;
        top["interval"]        = updateInterval;
        top["oc_mA"]           = oc_limit_mA;
        top["ot_C"]            = ot_limit_C;
        top["matrixEnabled"]   = mat_enabled;
        top["matrixChips"]     = mat_chips;
        top["matrixIntensity"] = mat_intensity;
        top["matrixMode"]      = mat_mode;
        top["matrixSpeed"]     = mat_speed;
        top["matrixMsg"]       = (const char*)mat_msg;
    }

    bool readFromConfig(JsonObject &root) override {
        JsonObject top = root[FPSTR(_name)];
        bool ok = !top.isNull();
        bool wasEnabled = enabled;
        ok &= getJsonValue(top[FPSTR(_en)],       enabled,        false);
        ok &= getJsonValue(top["interval"],        updateInterval, 500UL);
        ok &= getJsonValue(top["oc_mA"],           oc_limit_mA,    3000.0f);
        ok &= getJsonValue(top["ot_C"],            ot_limit_C,     70.0f);
        ok &= getJsonValue(top["matrixEnabled"],   mat_enabled,    true);
        ok &= getJsonValue(top["matrixChips"],     mat_chips,      (uint8_t)4);
        ok &= getJsonValue(top["matrixIntensity"], mat_intensity,  (uint8_t)8);
        ok &= getJsonValue(top["matrixMode"],      mat_mode,       (uint8_t)0);
        ok &= getJsonValue(top["matrixSpeed"],     mat_speed,      (uint8_t)3);

        JsonVariant msgVar = top["matrixMsg"];
        if (!msgVar.isNull()) {
            const char *s = msgVar.as<const char*>();
            if (s) { strncpy(mat_msg, s, 64); mat_msg[64] = '\0'; }
        }

        msg_dirty = true;
        if (enabled && !wasEnabled) hwInitDone = false;
        return ok;
    }

    uint16_t getId() override { return BFJ_PMC_USERMOD_ID; }
};

const char BFJPowerMonitorMatrixControl::_name[] PROGMEM = "BFJ_PowerMonitor_MatrixControl";
const char BFJPowerMonitorMatrixControl::_en[]   PROGMEM = "enabled";

static BFJPowerMonitorMatrixControl bfj_power_monitor_matrix_control;
REGISTER_USERMOD(bfj_power_monitor_matrix_control);
