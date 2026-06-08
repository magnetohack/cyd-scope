/**
 * CYD Oscilloscope  —  Phase 1–4  (single trace, triggered, touch controls)
 * ──────────────────────────────────────────────────────────────────────────
 * Hardware  : ESP32-2432S028R  (Cheap Yellow Display)
 * Display   : ILI9341  320×240  via TFT_eSPI
 * ADC input : GPIO35  (ADC1_CH7 — input-only, P3 connector on board back)
 * Touch     : XPT2046 on GPIO33
 *
 * Signal conditioning required (see below) — do NOT connect raw
 * generator output directly to GPIO35.
 *
 * ── Signal conditioning schematic (÷4 3-resistor front-end) ───────
 *
 *  GEN(+) ──[R1 20k]──┬──────────── GPIO35 (ADC)
 *                     │  ADC_NODE
 *                     ├──►|── 3V3   D1 clamp high
 *                     ├──|◄── GND   D2 clamp low
 *              ┌──────┴──────┐
 *          [Rup 10k]    [Rdn 20k]
 *              │              │
 *             3V3            GND
 *  GEN(−) ──────────────────── GND
 *
 *  ÷4 attenuation, nominal centre 1.65 V at GEN = 0.
 *  Actual zero code is MEASURED at boot (see autoZero), not assumed,
 *  and counts are converted to mV via esp_adc_cal so + and − read
 *  symmetrically despite the ESP32 ADC's nonlinear, off-centre curve.
 *
 * ── Architecture ─────────────────────────────────────────────────
 *  Core 0 – samplingTask : fills raw sample buffers at SAMPLE_RATE Hz
 *  Core 1 – loop         : trigger, measurements, rendering, touch
 *
 * ── Display layout ───────────────────────────────────────────────
 *  ┌──────────────────────────────────────────────────────────────┐
 *  │  47.3 Hz      Vpp 3.21V                       16ms/div      │ ← 28 px status
 *  ├──────────────────────────────────────────────────────────────┤
 *  │                                                              │
 *  │                   waveform  (180 px tall)                    │
 *  │                                                              │
 *  ├──────────────────────────────────────────────────────────────┤
 *  │  [TIME-]    [TIME+]    [GAIN-]    [GAIN+]                   │ ← 32 px buttons
 *  └──────────────────────────────────────────────────────────────┘
 */

#include <Arduino.h>
#include <SPI.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#include <esp_adc_cal.h>   // factory eFuse ADC calibration

// ─────────────────────────────────────────────────────────────────
//  Configuration
// ─────────────────────────────────────────────────────────────────

constexpr int   ADC_PIN          = 35;     // GPIO35 — ADC1_CH7, P3 connector
constexpr int   BACKLIGHT_PIN    = 21;

// Touch — XPT2046 on its own SPI bus (separate from display SPI)
constexpr int   TOUCH_CS         = 33;
constexpr int   TOUCH_SCLK       = 25;
constexpr int   TOUCH_MISO       = 39;
constexpr int   TOUCH_MOSI       = 32;
constexpr int   BACKLIGHT_ON     = HIGH;   // change to LOW if screen stays dark

constexpr int   SAMPLE_RATE      = 10000;  // Sa/s

constexpr int   BUF_LEN          = 2560;   // 2× max dispSamples — ensures trigger search room at all timebases
constexpr int   DISP_LEN         = 320;    // default visible samples (= screen width)

constexpr int   TRIG_HYSTERESIS  = 60;
int             trigLevel        = 2048;   // set to measured zero in setup(); adjustable via touch

constexpr float DIVIDER_RATIO    = 4.0f;   // 3-resistor front-end: R1=20k, Rup=10k(3V3), Rdn=20k(GND) → ÷4, centered at 1.65V

// ── Vertical gain: round volts-per-division (generator-referenced) ──
// Each waveform grid row spans one V/div. The trace is scaled so a division
// equals a round voltage; cycle with the GAIN-/GAIN+ buttons.
constexpr float V_PER_DIV[]  = { 0.2f, 0.5f, 1.0f, 2.0f };
constexpr int   N_VDIV       = sizeof(V_PER_DIV) / sizeof(V_PER_DIV[0]);
constexpr int   VDIV_DEFAULT = 2;   // → 1.0 V/div

// ── ADC calibration / auto-zero ──────────────────────────────────
// zeroCode  : the raw ADC code that corresponds to GEN = 0 V (≈ mid-scale,
//             but MEASURED at boot so resistor tolerance + diode leakage
//             can't bias one polarity). All +/- math is referenced to this.
// adcChars  : factory eFuse calibration so raw counts → millivolts on the
//             ESP32's nonlinear, non-centre-symmetric ADC curve.
int                       zeroCode = 2048;
esp_adc_cal_characteristics_t adcChars;

// Calibrated millivolts at the ADC pin for a raw count.
inline float codeToMv(float code) {
    return static_cast<float>(
        esp_adc_cal_raw_to_voltage(static_cast<uint32_t>(constrain(code, 0.0f, 4095.0f)),
                                   &adcChars));
}

// Real generator volts for a raw count, referenced to the measured zero.
// Symmetric by construction: equal mV above/below zeroCode → equal ±volts.
inline float codeToGenV(uint16_t code) {
    return (codeToMv(code) - codeToMv(zeroCode)) / 1000.0f * DIVIDER_RATIO;
}

// ─────────────────────────────────────────────────────────────────
//  Display constants
// ─────────────────────────────────────────────────────────────────

constexpr int   SCR_W      = 320;
constexpr int   SCR_H      = 240;
constexpr int   STATUS_H   = 28;
constexpr int   BTN_H      = 32;
constexpr int   WAVE_Y     = STATUS_H;
constexpr int   WAVE_H     = SCR_H - STATUS_H - BTN_H;  // 180 px
constexpr int   BTN_Y      = STATUS_H + WAVE_H;          // 208
constexpr int   GRID_COLS  = 8;
constexpr int   GRID_ROWS  = 6;  // 180 / 6 = 30 px/row, centre at row 3

// Colours (RGB565)
constexpr uint16_t C_BG        = TFT_BLACK;
constexpr uint16_t C_GRID      = 0x2104;
constexpr uint16_t C_GRID_MID  = 0x528A;
constexpr uint16_t C_TRACE     = TFT_GREEN;
constexpr uint16_t C_STATUS_BG = 0x1082;
constexpr uint16_t C_TEXT      = TFT_WHITE;
constexpr uint16_t C_TRIGGER   = TFT_YELLOW;
constexpr uint16_t C_WARN      = TFT_RED;
constexpr uint16_t C_BTN_TIME  = 0x2124;  // dark blue
constexpr uint16_t C_BTN_GAIN  = 0x0228;  // dark green
constexpr uint16_t C_BTN_BORD  = 0x528A;  // grey border

// ─────────────────────────────────────────────────────────────────
//  Globals
// ─────────────────────────────────────────────────────────────────

TFT_eSPI    tft;
TFT_eSprite sprite(&tft);

SPIClass          touchSpi(VSPI);
XPT2046_Touchscreen ts(TOUCH_CS);

uint16_t          rawBuf[2][BUF_LEN];
volatile int      writeBufIdx = 0;
volatile int      readBufIdx  = 1;
volatile bool     frameReady  = false;
SemaphoreHandle_t swapMutex;

// Runtime display parameters (touch-adjustable)
int   dispSamples = 1280;       // 80…1280; default 1280 → 16 ms/div (1280/10000*1000/8)
int   vDivIdx     = VDIV_DEFAULT;  // index into V_PER_DIV (GAIN-/GAIN+)
bool  statusDirty = false;      // force status + button redraw on next frame

// ─────────────────────────────────────────────────────────────────
//  ADC calibration + auto-zero
//  Call BEFORE starting samplingTask. Configures the ADC the same way
//  the sampler will, loads the eFuse calibration curve, then averages
//  the resting input to capture the true GEN = 0 code.
//
//  IMPORTANT: leave the input at 0 V during boot (generator at 0 V, or
//  briefly short GEN(+)→GEN(−)). The front-end's nominal rest is 1.65 V
//  ≈ code 2048; the measured value corrects for tolerance + leakage.
// ─────────────────────────────────────────────────────────────────
void calibrateAndAutoZero() {
    analogSetWidth(12);
    analogSetAttenuation(ADC_11db);
    for (int i = 0; i < 64; i++) analogRead(ADC_PIN);  // discard settling reads

    esp_adc_cal_characterize(ADC_UNIT_1, ADC_ATTEN_DB_11,
                             ADC_WIDTH_BIT_12, 1100 /*default Vref mV*/, &adcChars);

    uint32_t acc = 0;
    constexpr int N = 512;
    for (int i = 0; i < N; i++) { acc += analogRead(ADC_PIN); delayMicroseconds(50); }
    zeroCode  = static_cast<int>(acc / N);
    trigLevel = zeroCode;   // default trigger at the true zero crossing

    Serial.printf("Auto-zero: code=%d  (%.0f mV at pin, nominal 1650)\n",
                  zeroCode, codeToMv(zeroCode));
}


void samplingTask(void* /*pvParam*/) {
    // ADC width/attenuation already configured in calibrateAndAutoZero().
    for (int i = 0; i < 64; i++) analogRead(ADC_PIN);

    const uint32_t intervalUs = 1000000UL / SAMPLE_RATE;
    int      idx   = 0;
    int      buf   = writeBufIdx;
    uint32_t tLast = micros();

    for (;;) {
        const uint32_t now = micros();
        if (now - tLast >= intervalUs) {
            tLast += intervalUs;
            rawBuf[buf][idx++] = static_cast<uint16_t>(analogRead(ADC_PIN));

            if (idx >= BUF_LEN) {
                idx = 0;
                xSemaphoreTake(swapMutex, portMAX_DELAY);
                if (!frameReady) {
                    writeBufIdx = 1 - buf;
                    readBufIdx  = buf;
                    frameReady  = true;
                }
                xSemaphoreGive(swapMutex);
                buf = writeBufIdx;
                vTaskDelay(1);   // let IDLE0 run — prevents watchdog reset on Core 0
            }
        }
        portYIELD();
    }
}

// ─────────────────────────────────────────────────────────────────
//  Trigger: first rising edge through trigLevel
//  Searches only the first (BUF_LEN - dispSamples) samples so
//  DISP window always fits after the trigger point.
// ─────────────────────────────────────────────────────────────────
int findTrigger(const uint16_t* buf) {
    bool armed = false;
    for (int i = 1; i < BUF_LEN - dispSamples; i++) {
        if (!armed && buf[i] < static_cast<uint16_t>(trigLevel - TRIG_HYSTERESIS))
            armed = true;
        if (armed
            && buf[i - 1] < static_cast<uint16_t>(trigLevel)
            && buf[i]     >= static_cast<uint16_t>(trigLevel))
            return i;
    }
    return 0;
}

// ─────────────────────────────────────────────────────────────────
//  Frequency from rising-edge crossings
// ─────────────────────────────────────────────────────────────────
float measureFreq(const uint16_t* buf, int start) {
    int  crossings = 0;
    int  first = -1, last = -1;
    bool armed = true;

    for (int i = start + 1; i < start + dispSamples; i++) {
        if (buf[i] < static_cast<uint16_t>(trigLevel - TRIG_HYSTERESIS))
            armed = true;
        if (armed
            && buf[i - 1] < static_cast<uint16_t>(trigLevel)
            && buf[i]     >= static_cast<uint16_t>(trigLevel)) {
            if (first < 0) first = i;
            last = i;
            crossings++;
            armed = false;
        }
    }
    if (crossings < 2 || last == first) return 0.0f;
    const float samplesPerCycle =
        static_cast<float>(last - first) / static_cast<float>(crossings - 1);
    return static_cast<float>(SAMPLE_RATE) / samplesPerCycle;
}

// ─────────────────────────────────────────────────────────────────
//  ADC count → Y pixel, Y zoom centred on the MEASURED signal zero
//  0 V (zeroCode) is pinned to the VERTICAL CENTRE of the waveform
//  area so the trace swings symmetrically above/below mid-screen,
//  regardless of where the measured zero falls on the ADC scale.
// ─────────────────────────────────────────────────────────────────
// Pixels per ADC code at the current V/div. One grid row (WAVE_H/GRID_ROWS px)
// represents V_PER_DIV[vDivIdx] generator-volts, converted to codes via the
// nominal 3.3 V / 4095 ADC scale and the ÷DIVIDER_RATIO front-end.
inline float pxPerCode() {
    const float codesPerDiv = V_PER_DIV[vDivIdx] * 4095.0f / (DIVIDER_RATIO * 3.3f);
    return (static_cast<float>(WAVE_H) / GRID_ROWS) / codesPerDiv;
}

inline int adcToY(uint16_t v) {
    const float yCentre = (WAVE_H - 1) / 2.0f;                          // 0 V → mid-screen
    const float dy      = (static_cast<float>(v) - static_cast<float>(zeroCode))
                          * pxPerCode();
    return static_cast<int>(constrain(yCentre - dy, 0.0f, static_cast<float>(WAVE_H - 1)));
}

// ─────────────────────────────────────────────────────────────────
//  Waveform sprite
// ─────────────────────────────────────────────────────────────────
void drawWaveform(const uint16_t* buf, int trigOffset) {
    sprite.fillSprite(C_BG);

    // Grid
    for (int c = 0; c <= GRID_COLS; c++)
        sprite.drawFastVLine(c * SCR_W / GRID_COLS, 0, WAVE_H, C_GRID);
    for (int r = 0; r <= GRID_ROWS; r++) {
        const int      y   = r * WAVE_H / GRID_ROWS;
        const uint16_t col = (r == GRID_ROWS / 2) ? C_GRID_MID : C_GRID;
        sprite.drawFastHLine(0, y, SCR_W, col);
    }

    // Trigger level arrow
    const int ty = adcToY(trigLevel);
    sprite.fillTriangle(0, ty - 5, 8, ty, 0, ty + 5, C_TRIGGER);

    // Trace — dispSamples samples stretched across SCR_W pixels
    int prevY = adcToY(buf[trigOffset]);
    for (int x = 1; x < SCR_W; x++) {
        const int si = x * dispSamples / SCR_W;
        const int y  = adcToY(buf[trigOffset + si]);
        sprite.drawLine(x - 1, prevY, x, y, C_TRACE);
        prevY = y;
    }

    sprite.pushSprite(0, WAVE_Y);
}

// ─────────────────────────────────────────────────────────────────
//  Status bar
// ─────────────────────────────────────────────────────────────────
void drawStatus(float freqHz, float vpp) {
    tft.fillRect(0, 0, SCR_W, STATUS_H, C_STATUS_BG);
    tft.setTextColor(C_TEXT, C_STATUS_BG);
    tft.setTextFont(2);
    tft.setTextDatum(MC_DATUM);

    char tmp[32];
    const int y = STATUS_H / 2;

    // Col 1 — frequency
    if (freqHz > 0.5f)
        snprintf(tmp, sizeof(tmp), "%.1fHz", freqHz);
    else
        snprintf(tmp, sizeof(tmp), "---Hz");
    tft.drawString(tmp, 40, y);

    // Col 2 — Vpp
    snprintf(tmp, sizeof(tmp), "%.2fVpp", vpp);
    tft.drawString(tmp, 120, y);

    // Col 3 — V/div  (round volts per grid row; selected by GAIN-/GAIN+)
    const float vDiv = V_PER_DIV[vDivIdx];
    if (vDiv >= 1.0f) snprintf(tmp, sizeof(tmp), "%.0fV/div", vDiv);
    else              snprintf(tmp, sizeof(tmp), "%.0fmV/div", vDiv * 1000.0f);
    tft.drawString(tmp, 200, y);

    // Col 4 — time/div
    const float msDiv =
        (static_cast<float>(dispSamples) / static_cast<float>(SAMPLE_RATE) * 1000.0f)
        / static_cast<float>(GRID_COLS);
    if (msDiv >= 1.0f)
        snprintf(tmp, sizeof(tmp), "%.0fms/div", msDiv);
    else
        snprintf(tmp, sizeof(tmp), "%.0fus/div", msDiv * 1000.0f);
    tft.drawString(tmp, 280, y);
}

// ─────────────────────────────────────────────────────────────────
//  Touch button bar
// ─────────────────────────────────────────────────────────────────
void drawButtons() {
    struct { const char* label; uint16_t bg; } btns[4] = {
        {"TIME-", C_BTN_TIME}, {"TIME+", C_BTN_TIME},
        {"GAIN-", C_BTN_GAIN}, {"GAIN+", C_BTN_GAIN}
    };
    tft.setTextFont(2);
    tft.setTextDatum(MC_DATUM);
    for (int i = 0; i < 4; i++) {
        const int x = i * SCR_W / 4;
        const int w = SCR_W / 4;
        tft.fillRect(x + 1, BTN_Y + 1, w - 2, BTN_H - 2, btns[i].bg);
        tft.drawRect(x, BTN_Y, w, BTN_H, C_BTN_BORD);
        tft.setTextColor(TFT_WHITE, btns[i].bg);
        tft.drawString(btns[i].label, x + w / 2, BTN_Y + BTN_H / 2);
    }
}

// ─────────────────────────────────────────────────────────────────
//  Touch handler — debounced, polled each loop iteration
//  XPT2046 raw coords mapped to screen space then button zones.
//  If buttons feel offset, check Serial output for raw values and
//  adjust TOUCH_X_MIN/MAX or TOUCH_Y_MIN/MAX below.
// ─────────────────────────────────────────────────────────────────
constexpr int TOUCH_X_MIN = 340,  TOUCH_X_MAX = 3900;
constexpr int TOUCH_Y_MIN = 220,  TOUCH_Y_MAX = 3900;

void handleTouch() {
    static uint32_t lastMs = 0;
    if (millis() - lastMs < 300) return;
    if (!ts.touched()) return;

    TS_Point p = ts.getPoint();
    lastMs = millis();

    // Map raw ADC coords to screen pixels (landscape, rotation 1)
    int sx = map(p.x, TOUCH_X_MIN, TOUCH_X_MAX, 0, SCR_W - 1);
    int sy = map(p.y, TOUCH_Y_MIN, TOUCH_Y_MAX, 0, SCR_H - 1);
    sx = constrain(sx, 0, SCR_W - 1);
    sy = constrain(sy, 0, SCR_H - 1);

    Serial.printf("touch raw(%4d,%4d)  screen(%3d,%3d)\n", p.x, p.y, sx, sy);

    // Left 25 px of waveform area → set trigger level
    // Inverse of adcToY: screen centre = zeroCode, deviation scaled back to codes.
    if (sx < 25 && sy >= WAVE_Y && sy < BTN_Y) {
        const float sy_wave = static_cast<float>(sy - WAVE_Y);
        const float yCentre = (WAVE_H - 1) / 2.0f;
        const float dCode   = (yCentre - sy_wave) / pxPerCode();
        trigLevel = constrain(static_cast<int>(zeroCode + dCode), 0, 4095);
        return;
    }

    if (sy < BTN_Y) return;  // rest of waveform area — ignore

    switch (sx / (SCR_W / 4)) {
        case 0:  if (dispSamples < BUF_LEN / 2) dispSamples *= 2;  break;  // TIME-
        case 1:  if (dispSamples > 80)      dispSamples /= 2;    break;  // TIME+
        case 2:  if (vDivIdx < N_VDIV - 1) vDivIdx++; break;  // GAIN- (coarser, larger V/div)
        case 3:  if (vDivIdx > 0)          vDivIdx--; break;  // GAIN+ (finer, smaller V/div)
    }
    statusDirty = true;
}

// ─────────────────────────────────────────────────────────────────
//  Setup
// ─────────────────────────────────────────────────────────────────
void setup() {
    Serial.begin(115200);

    pinMode(BACKLIGHT_PIN, OUTPUT);
    digitalWrite(BACKLIGHT_PIN, BACKLIGHT_ON);

    tft.init();
    tft.setRotation(1);  // landscape, USB connector on right
    tft.fillScreen(TFT_BLACK);

    // Touch: XPT2046 on its own VSPI bus (different pins from display SPI)
    touchSpi.begin(TOUCH_SCLK, TOUCH_MISO, TOUCH_MOSI, TOUCH_CS);
    ts.begin(touchSpi);
    ts.setRotation(1);

    // Sprite: 320×180×8-bit ≈ 57 KB
    sprite.setColorDepth(8);
    if (!sprite.createSprite(SCR_W, WAVE_H)) {
        tft.setTextColor(C_WARN, TFT_BLACK);
        tft.setTextFont(2);
        tft.drawString("Sprite alloc FAILED — insufficient heap", 4, 4);
        Serial.printf("ERROR: sprite alloc failed. Free heap: %lu bytes\n",
                      ESP.getFreeHeap());
        for (;;) delay(1000);
    }
    Serial.printf("Sprite OK. Free heap: %lu bytes\n", ESP.getFreeHeap());

    swapMutex = xSemaphoreCreateMutex();

    calibrateAndAutoZero();   // measure true GEN=0 code + load ADC calibration

    // Splash
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(TFT_GREEN, TFT_BLACK);
    tft.setTextFont(4);
    tft.drawString("CYD Scope", SCR_W / 2, SCR_H / 2 - 22);
    tft.setTextFont(2);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.drawString("GPIO35   10 kSa/s   triggered", SCR_W / 2, SCR_H / 2 + 10);
    delay(1200);
    tft.fillScreen(TFT_BLACK);
    drawStatus(0.0f, 0.0f);
    drawButtons();

    xTaskCreatePinnedToCore(samplingTask, "sampler", 4096, nullptr, 5, nullptr, 0);
}

// ─────────────────────────────────────────────────────────────────
//  Main loop  (Core 1)
// ─────────────────────────────────────────────────────────────────
void loop() {
    handleTouch();

    bool got  = false;
    int  rBuf = 0;

    xSemaphoreTake(swapMutex, portMAX_DELAY);
    if (frameReady) {
        got        = true;
        rBuf       = readBufIdx;
        frameReady = false;
    }
    xSemaphoreGive(swapMutex);

    if (!got) {
        delay(1);
        return;
    }

    const uint16_t* buf = rawBuf[rBuf];

    const int   trig = findTrigger(buf);
    const float freq = measureFreq(buf, trig);

    uint16_t lo = buf[trig], hi = buf[trig];
    for (int i = trig; i < trig + dispSamples; i++) {
        if (buf[i] < lo) lo = buf[i];
        if (buf[i] > hi) hi = buf[i];
    }
    const float vpp = (codeToMv(hi) - codeToMv(lo)) / 1000.0f * DIVIDER_RATIO;

    static float lastFreq = -1.0f;
    static float lastVpp  = -1.0f;
    if (statusDirty || fabsf(freq - lastFreq) > 0.3f || fabsf(vpp - lastVpp) > 0.03f) {
        drawStatus(freq, vpp);
        lastFreq = freq;
        lastVpp  = vpp;
    }
    if (statusDirty) {
        drawButtons();
        statusDirty = false;
    }

    drawWaveform(buf, trig);
}
