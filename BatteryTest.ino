#include <Arduino.h>
#include <SPI.h>
#include <math.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>

// ============================================================
// 1. PIN MAP (If AA / 9V are swapped on your board, swap D1 & D2)
// ============================================================
// TFT Display (SCK -> D8, SDA/MOSI -> D10 hardware SPI)
#define TFT_DC          D4   // "A0" on display
#define TFT_RST         D5   // "RESET" on display
#define TFT_CS          D6   // "CS" on display

// 3 Battery ADC Pins (All ADC1)
#define PIN_18650       D0   // 10k / 10k -> 1.978 (multimeter calibrated)
#define PIN_AA          D1   // 10k / 10k -> 2.00 (alkaline / NiMH)
#define PIN_9V          D2   // 33k / 10k -> 4.30

// Buttons (Wired to GND with INPUT_PULLUP -> LOW when pressed)
// L* = Left button (D3), R* = Right button (D9), * = Hold (long press)
#define PIN_BTN_LEFT    D3   // Short: Next battery | Hold: AA 2-Pulse Load Test
#define PIN_BTN_RIGHT   D9   // Short: Prev battery | Hold: Summary / Detail

// AA Load Test MOSFET (2N7000 Gate -> 33 Ohm resistor + ~3 Ohm Rds(on))
#define PIN_MOSFET      D7
const float LOAD_RESISTOR_OHM = 36.0f;

// ============================================================
// 2. TIMING, INTERPRETER & OSCILLOSCOPE SETTINGS
// ============================================================
const int           SAMPLE_COUNT        = 32;     // 32 x 625 us = 20 ms (1 full 50 Hz mains cycle)
const unsigned long SAMPLE_INTERVAL_US  = 625;
const unsigned long SUMMARY_INTERVAL_MS = 250;
const unsigned long DETAIL_INTERVAL_MS  = 120;    // Smooth scrolling scope (~15 s window)
const unsigned long DEBOUNCE_MS         = 35;
const unsigned long LONG_PRESS_MS       = 700;
const unsigned long WARNING_DURATION_MS = 1500;
const unsigned long SERIAL_INTERVAL_MS  = 500;
const unsigned long OSC_FREEZE_MS       = 5000;   // Hold double-dip steady for 5 s in Detail view

// Double-pulse timing (14 + 25 + 38 + 25 + 16 = 118 px <= 128 px OSC_W)
const int PRE_SAMPLES         = 14;  // ~140 ms flat baseline before Pulse 1
const int LOAD_PULSE_SAMPLES  = 25;  // ~250 ms ON per pulse
const int LOAD_SETTLE_SAMPLES = 10;  // Skip first 100 ms; average last 150 ms (15 samples)
const int LOAD_REST_SAMPLES   = 38;  // ~380 ms + ~20 ms O2 read = ~400 ms rest between pulses
const int POST_SAMPLES        = 16;  // ~160 ms recovery tail after Pulse 2

// Double-pulse interpreter thresholds
const float R_MIN_TOLERANCE_OHM = 0.50f;  // Min allowed |R1 - R2| spread
const float R_REL_TOLERANCE     = 0.15f;  // Or 15% of R_avg (prevents false fails on dead cells)
const float RECOVERY_MAX_DROP_V = 0.04f;  // O1 - O2 > 40 mV flags sluggish bounce-back
const float READY_MIN_LOAD_V    = 1.25f;  // Loaded voltage floor for READY
const float READY_MAX_R_OHM     = 1.50f;  // Max internal+contact resistance for READY
const float REPLACE_LOAD_V      = 1.05f;  // Loaded voltage floor before REPLACE
const float REPLACE_MAX_R_OHM   = 4.50f;  // Resistance ceiling before REPLACE
const float SWAP_RESET_DELTA_V  = 0.12f;  // Clear stored AA test if cell is swapped

// Oscilloscope plot window (fits cleanly inside 160x128 screen)
const int16_t OSC_X = 28;
const int16_t OSC_Y = 51;
const int16_t OSC_W = 128;
const int16_t OSC_H = 60;

// ============================================================
// 3. COLOR PALETTE (RGB565 - High contrast, classic scope trace)
// ============================================================
const uint16_t COL_BG     = 0x0000;
const uint16_t COL_HDR    = 0x10A5;
const uint16_t COL_BORDER = 0x39E7;
const uint16_t COL_GRID   = 0x0260;  // Dark oscilloscope grid green
const uint16_t COL_CYAN   = 0x07FF;  // Retest / UI accents
const uint16_t COL_WHITE  = 0xFFFF;
const uint16_t COL_LIGHT  = 0xBDF7;
const uint16_t COL_MUTED  = 0x7BEF;
const uint16_t COL_GREEN  = 0x2FE4;  // Live waveform / READY / FULL
const uint16_t COL_YELLOW = 0xFFE0;  // Mean reference line / LIGHT USE / FAIR
const uint16_t COL_RED    = 0xF862;  // REPLACE / DEAD

// ============================================================
// 4. DATA STRUCTURES & STATE VARIABLES
// ============================================================
Adafruit_ST7735 tft(TFT_CS, TFT_DC, TFT_RST);
GFXcanvas16 *oscCanvas = nullptr;

enum Verdict {
    VERDICT_NONE,
    VERDICT_READY,
    VERDICT_LIGHT,
    VERDICT_REPLACE,
    VERDICT_RETEST
};

struct BatteryInfo {
    const char *name;
    int   pin;
    float ratio;
    float minV;
    float maxV;
    float thresholdV;
    float sessionMin;
    float sessionMax;
};

BatteryInfo batteries[3] = {
    { "18650",   PIN_18650, 1.978f, 3.00f, 4.20f, 0.30f, 999.0f, -1.0f },
    { "9V BAT",  PIN_9V,    4.16f,  7.00f, 9.00f, 0.50f, 999.0f, -1.0f },
    { "AA 1.5V", PIN_AA,    1.961f,  1.05f, 1.55f, 0.30f, 999.0f, -1.0f }
};

struct Measurement {
    float filteredV;   // Gaussian (±2 sigma) outlier-rejected mean
    float instantV;    // Latest raw sample
    float sigmaV;      // Standard deviation (V)
    float pinAvg_mV;   // Divider output at ADC pin (mV)
    int   kept;        // Samples kept within ±2 sigma
    bool  valid;
};

struct LoadResult {
    bool    valid;
    float   open1V;
    float   open2V;
    float   openAvgV;
    float   load1V;
    float   load2V;
    float   loadAvgV;
    float   dropAvgV;
    float   recoveryDropV;
    float   r1;
    float   r2;
    float   rAvg;
    float   rDiff;
    bool    consistent;
    bool    weakRecovery;
    int     truePct;
    Verdict verdict;
};

struct Button {
    int           pin;
    int           activeLevel;
    bool          lastRaw;
    bool          stable;
    unsigned long lastChangeMs;
    unsigned long pressStartMs;
    bool          longHandled;
};

enum ButtonEvent { EVT_NONE, EVT_SHORT, EVT_LONG };

// Both buttons wired to GND (INPUT_PULLUP -> active LOW)
Button btnLeft  = { PIN_BTN_LEFT,  LOW, false, false, 0, 0, false }; // D3
Button btnRight = { PIN_BTN_RIGHT, LOW, false, false, 0, 0, false }; // D9

int           activeBattery     = 0;
bool          detailMode        = false;
bool          fullRedrawNeeded  = true;
bool          newOscSample      = false;
bool          aaWaveFresh       = false;
unsigned long oscFreezeUntilMs  = 0;

Measurement   lastReading       = { 0, 0, 0, 0, 0, false };
LoadResult    aaLoad            = {};

float         oscBuf[OSC_W];
char          lastTopStr[8]     = "";
char          lastMidStr[8]     = "";
char          lastBotStr[8]     = "";

unsigned long lastMeasureMs     = 0;
unsigned long lastSerialMs      = 0;
unsigned long warningEndMs      = 0;
const char   *warningText       = "";
bool          prevWarningActive = false;

int           lastDrawnFiltered_cV = -999;
int           lastDrawnInstant_cV  = -999;
int           lastDrawnMin_cV      = -999;
int           lastDrawnMax_cV      = -999;
int           lastDrawnKept        = -1;
int           lastDrawnSigma_mV    = -1;
bool          lastDrawnValid       = false;

// ============================================================
// 5. BUTTONS, MEASUREMENT & GAUSSIAN FILTER
// ============================================================
ButtonEvent readButton(Button &b, unsigned long now) {
    bool raw = (digitalRead(b.pin) == b.activeLevel);
    if (raw != b.lastRaw) {
        b.lastRaw = raw;
        b.lastChangeMs = now;
    }

    if ((now - b.lastChangeMs) >= DEBOUNCE_MS) {
        if (raw != b.stable) {
            b.stable = raw;
            if (b.stable) {
                b.pressStartMs = now;
                b.longHandled = false;
            } else if (!b.longHandled) {
                return EVT_SHORT;
            }
        } else if (b.stable && !b.longHandled &&
                   (now - b.pressStartMs) >= LONG_PRESS_MS) {
            b.longHandled = true;
            return EVT_LONG;
        }
    }
    return EVT_NONE;
}

// Gaussian (±2 sigma) trimmed mean
float gaussianMean(const float *arr, int n, float *outSigma, int *outKept) {
    float sum = 0.0f;
    for (int i = 0; i < n; i++) sum += arr[i];
    float mean = sum / n;

    float varSum = 0.0f;
    for (int i = 0; i < n; i++) {
        float d = arr[i] - mean;
        varSum += d * d;
    }
    float sigma = sqrtf(varSum / n);

    // Minimum 15 mV band (prevents over-rejection when noise is near zero)
    float limit = sigma * 2.0f;
    if (limit < 0.015f) limit = 0.015f;

    float cleanSum = 0.0f;
    int kept = 0;
    for (int i = 0; i < n; i++) {
        if (fabsf(arr[i] - mean) <= limit) {
            cleanSum += arr[i];
            kept++;
        }
    }

    if (outSigma) *outSigma = sigma;
    if (outKept)  *outKept  = kept;
    return (kept > 0) ? (cleanSum / kept) : mean;
}

// Fast 4-sample burst average for crisp load-pulse oscilloscope edges
float readAaBurstV() {
    uint32_t sumMv = 0;
    for (int k = 0; k < 4; k++) {
        sumMv += analogReadMilliVolts(PIN_AA);
    }
    return ((sumMv / 4.0f) / 1000.0f) * batteries[2].ratio;
}

Measurement takeMeasurement(BatteryInfo &b) {
    float samples[SAMPLE_COUNT];
    unsigned long nextUs = micros();

    for (int i = 0; i < SAMPLE_COUNT; i++) {
        uint32_t mv = analogReadMilliVolts(b.pin);
        samples[i] = (mv / 1000.0f) * b.ratio;

        nextUs += SAMPLE_INTERVAL_US;
        long remaining = (long)(nextUs - micros());
        if (remaining > 0 && remaining <= (long)SAMPLE_INTERVAL_US) {
            delayMicroseconds((unsigned int)remaining);
        }
    }

    float sigma = 0.0f;
    int kept = 0;
    float filteredV = gaussianMean(samples, SAMPLE_COUNT, &sigma, &kept);
    float rawLast   = samples[SAMPLE_COUNT - 1];

    Measurement m;
    m.sigmaV = sigma;
    m.kept   = kept;

    if (filteredV < b.thresholdV) {
        m.filteredV = 0.0f;
        m.instantV  = 0.0f;
        m.pinAvg_mV = 0.0f;
        m.valid     = false;
        b.sessionMin = 999.0f;
        b.sessionMax = -1.0f;
    } else {
        m.filteredV = filteredV;
        m.instantV  = (rawLast < b.thresholdV) ? 0.0f : rawLast;
        m.pinAvg_mV = (filteredV / b.ratio) * 1000.0f;
        m.valid     = true;

        if (filteredV < b.sessionMin) b.sessionMin = filteredV;
        if (filteredV > b.sessionMax) b.sessionMax = filteredV;
    }
    return m;
}

// ============================================================
// 6. OSCILLOSCOPE BUFFER & HELPER CALCULATIONS
// ============================================================
void oscReset() {
    for (int i = 0; i < OSC_W; i++) oscBuf[i] = -1.0f;
    lastTopStr[0] = '\0';
    lastMidStr[0] = '\0';
    lastBotStr[0] = '\0';
}

void oscPush(float v) {
    for (int i = 0; i < OSC_W - 1; i++) oscBuf[i] = oscBuf[i + 1];
    oscBuf[OSC_W - 1] = v;
}

int calcPercent(float v, const BatteryInfo &b) {
    if (v <= 0.0f) return 0;
    float pct = ((v - b.minV) / (b.maxV - b.minV)) * 100.0f;
    if (pct < 0.0f)   pct = 0.0f;
    if (pct > 100.0f) pct = 100.0f;
    return (int)(pct + 0.5f);
}

const char* getStatusText(bool valid, int pct) {
    if (!valid)    return "NO CELL";
    if (pct >= 75) return "FULL";
    if (pct >= 50) return "GOOD";
    if (pct >= 25) return "FAIR";
    if (pct >= 10) return "LOW";
    return "DEAD";
}

uint16_t getStatusColor(bool valid, int pct) {
    if (!valid)    return COL_MUTED;
    if (pct >= 50) return COL_GREEN;
    if (pct >= 25) return COL_YELLOW;
    return COL_RED;
}

const char* getVerdictText(Verdict v) {
    switch (v) {
        case VERDICT_READY:   return "READY";
        case VERDICT_LIGHT:   return "LIGHT USE";
        case VERDICT_REPLACE: return "REPLACE";
        case VERDICT_RETEST:  return "RETEST";
        default:              return "--";
    }
}

uint16_t getVerdictColor(Verdict v) {
    switch (v) {
        case VERDICT_READY:   return COL_GREEN;
        case VERDICT_LIGHT:   return COL_YELLOW;
        case VERDICT_REPLACE: return COL_RED;
        case VERDICT_RETEST:  return COL_CYAN;
        default:              return COL_MUTED;
    }
}

// ============================================================
// 7. DISPLAY RENDERING FUNCTIONS
// ============================================================
void drawCenteredText(int16_t y, const char *text, uint8_t size, uint16_t color) {
    int16_t w = strlen(text) * 6 * size;
    int16_t x = (160 - w) / 2;
    if (x < 0) x = 0;
    tft.setTextSize(size);
    tft.setTextColor(color);
    tft.setCursor(x, y);
    tft.print(text);
}

void drawTopBar() {
    tft.fillRect(0, 0, 160, 16, COL_HDR);
    tft.drawFastHLine(0, 16, 160, detailMode ? COL_GREEN : COL_CYAN);

    tft.setTextSize(1);
    tft.setTextColor(COL_CYAN);
    tft.setCursor(4, 4);
    tft.print("<");

    const char *title = batteries[activeBattery].name;
    int16_t tW = strlen(title) * 6;
    tft.setTextColor(COL_WHITE);
    tft.setCursor((160 - tW) / 2, 4);
    tft.print(title);

    tft.setTextColor(detailMode ? COL_GREEN : COL_LIGHT);
    tft.setCursor(detailMode ? 129 : 131, 4);
    if (detailMode) tft.print("DET");
    else            tft.printf("%d/3", activeBattery + 1);

    tft.setTextColor(COL_CYAN);
    tft.setCursor(151, 4);
    tft.print(">");
}

void drawBottomBar(bool warningActive) {
    tft.drawFastHLine(0, 116, 160, COL_HDR);
    tft.fillRect(0, 117, 160, 11, COL_BG);

    tft.setTextSize(1);
    if (warningActive) {
        drawCenteredText(119, warningText, 1, COL_YELLOW);
        return;
    }

    // Bottom-left: L* (D3 = AA 2-Pulse Test) | Bottom-right: R* (D9 = Detail / Summary)
    const char *leftLabel  = (activeBattery == 2) ? "L*:Test" : "L*:Test(AA)";
    const char *rightLabel = detailMode ? "R*:Summary" : "R*:Detail";

    tft.setTextColor(COL_LIGHT);
    tft.setCursor(4, 119);
    tft.print(leftLabel);

    int16_t rightX = 156 - (strlen(rightLabel) * 6);
    tft.setCursor(rightX, 119);
    tft.print(rightLabel);
}

void drawSummaryValues(const Measurement &m, const BatteryInfo &b) {
    bool hasAaResult = (activeBattery == 2 && m.valid && aaLoad.valid);
    int idlePct      = m.valid ? calcPercent(m.filteredV, b) : 0;

    int barPct       = idlePct;
    uint16_t color   = getStatusColor(m.valid, idlePct);
    const char *verdictStr = getStatusText(m.valid, idlePct);

    if (hasAaResult) {
        color      = getVerdictColor(aaLoad.verdict);
        verdictStr = getVerdictText(aaLoad.verdict);
        barPct     = (aaLoad.verdict == VERDICT_RETEST) ? 0 : aaLoad.truePct;
    }

    // 1. Large filtered voltage
    tft.fillRect(0, 24, 160, 26, COL_BG);
    char vBuf[12];
    if (m.valid) snprintf(vBuf, sizeof(vBuf), "%.2fV", m.filteredV);
    else         snprintf(vBuf, sizeof(vBuf), "EMPTY");
    drawCenteredText(26, vBuf, 3, m.valid ? COL_WHITE : COL_MUTED);

    // 2. Subtitle (plain-English guidance on AA, live sample on 18650/9V)
    tft.fillRect(0, 54, 160, 10, COL_BG);
    char subBuf[28];
    if (!m.valid) {
        snprintf(subBuf, sizeof(subBuf), "Insert battery");
    } else if (hasAaResult) {
        if (aaLoad.verdict == VERDICT_RETEST) {
            snprintf(subBuf, sizeof(subBuf), "Pulse mismatch! (Check)");
        } else {
            snprintf(subBuf, sizeof(subBuf), "True: ~%d%% (load test)", aaLoad.truePct);
        }
    } else if (activeBattery == 2) {
        snprintf(subBuf, sizeof(subBuf), "Idle: %d%% (Hold L:Test)", idlePct);
    } else {
        snprintf(subBuf, sizeof(subBuf), "Live: %.2fV", m.instantV);
    }
    drawCenteredText(55, subBuf, 1, hasAaResult ? COL_WHITE : COL_LIGHT);

    // 3. Charge bar + percentage
    int16_t bx = 8, by = 71, bw = 86, bh = 14;
    tft.drawRect(bx, by, bw, bh, m.valid ? COL_WHITE : COL_MUTED);
    tft.fillRect(bx + bw, by + 4, 4, 6, m.valid ? COL_WHITE : COL_MUTED);
    tft.fillRect(bx + 2, by + 2, bw - 4, bh - 4, COL_BG);
    if (m.valid && barPct > 0) {
        int16_t fill = ((bw - 4) * barPct) / 100;
        if (fill < 2) fill = 2;
        tft.fillRect(bx + 2, by + 2, fill, bh - 4, color);
    }

    tft.fillRect(102, 70, 58, 16, COL_BG);
    char pctBuf[8];
    if (!m.valid || (hasAaResult && aaLoad.verdict == VERDICT_RETEST)) {
        snprintf(pctBuf, sizeof(pctBuf), "---");
    } else {
        snprintf(pctBuf, sizeof(pctBuf), "%d%%", barPct);
    }
    tft.setTextSize(2);
    tft.setTextColor(color);
    tft.setCursor(104, 71);
    tft.print(pctBuf);

    // 4. Plain-English verdict
    tft.fillRect(0, 93, 160, 18, COL_BG);
    drawCenteredText(94, verdictStr, 2, color);
}

void drawDetailHeaderText(const Measurement &m, const BatteryInfo &b) {
    tft.fillRect(0, 17, 160, 32, COL_BG);
    tft.setTextSize(1);

    int pct = m.valid ? calcPercent(m.filteredV, b) : 0;
    uint16_t color = getStatusColor(m.valid, pct);

    // AA view after double-pulse test: plain-English engineering readout
    if (activeBattery == 2 && m.valid && aaLoad.valid) {
        uint16_t vColor = getVerdictColor(aaLoad.verdict);

        tft.setTextColor(COL_WHITE);
        tft.setCursor(4, 19);
        tft.printf("Open:%.2fV  Load:%.2fV", aaLoad.openAvgV, aaLoad.loadAvgV);

        tft.setTextColor(COL_LIGHT);
        tft.setCursor(4, 29);
        if (aaLoad.consistent) {
            int sagMv = (int)(aaLoad.dropAvgV * 1000.0f + 0.5f);
            tft.printf("Sag:%3dmV  R:%4.1f ohm", sagMv, aaLoad.rAvg);
        } else {
            tft.printf("R1:%.1f  R2:%.1f  ohm", aaLoad.r1, aaLoad.r2);
        }

        tft.setTextColor(vColor);
        tft.setCursor(4, 39);
        if (!aaLoad.consistent) {
            tft.print("Match:FAIL  Retest cell");
        } else if (aaLoad.weakRecovery) {
            tft.print("Match:OK (2/2) Rec:SLOW");
        } else {
            tft.print("Match:OK (2/2) Rec:OK");
        }
        return;
    }

    // Standard live engineering readout (18650, 9V, or untested AA)
    tft.setTextColor(COL_WHITE);
    tft.setCursor(4, 19);
    if (m.valid) {
        tft.printf("Avg:%.2fV  Live:%.2fV", m.filteredV, m.instantV);
    } else {
        tft.print("Avg: ---   Live: ---");
    }

    tft.setTextColor(COL_LIGHT);
    tft.setCursor(4, 29);
    if (m.valid && b.sessionMax >= 0.0f) {
        int smv = (int)(m.sigmaV * 1000.0f + 0.5f);
        if (smv > 999) smv = 999;
        tft.printf("Min:%.2f Max:%.2f s:%dmV", b.sessionMin, b.sessionMax, smv);
    } else {
        tft.print("Min: --- Max: --- s: --");
    }

    tft.setCursor(4, 39);
    if (activeBattery == 2) {
        tft.setTextColor(m.valid ? COL_CYAN : COL_MUTED);
        if (m.valid) tft.printf("ADC:%4.0fmV  Hold L:Test", m.pinAvg_mV);
        else         tft.print("ADC: ---   Hold L:Test");
    } else {
        tft.setTextColor(m.valid ? color : COL_MUTED);
        if (m.valid) tft.printf("ADC:%4.0fmV  x%.2f  %s",
                                m.pinAvg_mV, b.ratio, getStatusText(true, pct));
        else         tft.printf("ADC: ---    x%.2f  EMPTY", b.ratio);
    }
}

void formatOscLabel(char *buf, size_t len, float v) {
    if (v >= 10.0f) snprintf(buf, len, "%.1f", v);
    else            snprintf(buf, len, "%.2f", v);
}

void drawOscilloscope(const Measurement &m, bool force) {
    if (force) {
        tft.drawRect(OSC_X - 1, OSC_Y - 1, OSC_W + 2, OSC_H + 2, COL_BORDER);
    }

    if (!oscCanvas || !oscCanvas->getBuffer()) return;

    oscCanvas->fillScreen(COL_BG);

    // Classic dotted oscilloscope graticule
    for (int gy = 15; gy < OSC_H; gy += 15) {
        for (int gx = 0; gx < OSC_W; gx += 3) {
            oscCanvas->drawPixel(gx, gy, COL_GRID);
        }
    }
    for (int gx = 32; gx < OSC_W; gx += 32) {
        for (int gy = 0; gy < OSC_H; gy += 3) {
            oscCanvas->drawPixel(gx, gy, COL_GRID);
        }
    }

    // Find min/max range across valid buffer samples
    float dMin = 999.0f;
    float dMax = -1.0f;
    int validCount = 0;
    for (int i = 0; i < OSC_W; i++) {
        if (oscBuf[i] >= 0.0f) {
            if (oscBuf[i] < dMin) dMin = oscBuf[i];
            if (oscBuf[i] > dMax) dMax = oscBuf[i];
            validCount++;
        }
    }

    char topStr[8], midStr[8], botStr[8];

    if (!m.valid || validCount == 0) {
        strcpy(topStr, " -- ");
        strcpy(midStr, " -- ");
        strcpy(botStr, " -- ");

        oscCanvas->setTextSize(1);
        oscCanvas->setTextColor(COL_MUTED);
        oscCanvas->setCursor(37, 26);
        oscCanvas->print("NO SIGNAL");
    } else {
        // Auto-scale (minimum ±0.10 V span so small ripples remain visible)
        float yMin, yMax;
        float span = dMax - dMin;
        if (span < 0.20f) {
            float mid = (dMin + dMax) * 0.5f;
            yMin = mid - 0.10f;
            yMax = mid + 0.10f;
            if (yMin < 0.0f) {
                yMin = 0.0f;
                yMax = 0.20f;
            }
        } else {
            float pad = span * 0.15f;
            yMin = dMin - pad;
            yMax = dMax + pad;
            if (yMin < 0.0f) yMin = 0.0f;
        }

        float yMid = (yMin + yMax) * 0.5f;
        formatOscLabel(topStr, sizeof(topStr), yMax);
        formatOscLabel(midStr, sizeof(midStr), yMid);
        formatOscLabel(botStr, sizeof(botStr), yMin);

        auto voltToY = [&](float v) -> int16_t {
            float frac = (v - yMin) / (yMax - yMin);
            if (frac < 0.0f) frac = 0.0f;
            if (frac > 1.0f) frac = 1.0f;
            return (int16_t)((OSC_H - 1) - (frac * (OSC_H - 1)) + 0.5f);
        };

        // Dashed yellow line: Gaussian resting mean reference
        int16_t meanY = voltToY(m.filteredV);
        for (int gx = 0; gx < OSC_W; gx += 4) {
            oscCanvas->drawFastHLine(gx, meanY, 2, COL_YELLOW);
        }

        // Live green waveform trace
        int16_t lastX = -1, lastY = -1;
        for (int i = 1; i < OSC_W; i++) {
            if (oscBuf[i - 1] >= 0.0f && oscBuf[i] >= 0.0f) {
                int16_t y1 = voltToY(oscBuf[i - 1]);
                int16_t y2 = voltToY(oscBuf[i]);
                oscCanvas->drawLine(i - 1, y1, i, y2, COL_GREEN);
                lastX = i;
                lastY = y2;
            } else if (oscBuf[i] >= 0.0f) {
                int16_t y2 = voltToY(oscBuf[i]);
                oscCanvas->drawPixel(i, y2, COL_GREEN);
                lastX = i;
                lastY = y2;
            }
        }
        if (lastX >= 0) {
            oscCanvas->fillCircle(lastX, lastY, 1, COL_WHITE);
        }
    }

    // Only redraw left Y-axis labels when they change (flicker-free)
    if (force || strcmp(topStr, lastTopStr) != 0 ||
        strcmp(midStr, lastMidStr) != 0 || strcmp(botStr, lastBotStr) != 0) {
        strcpy(lastTopStr, topStr);
        strcpy(lastMidStr, midStr);
        strcpy(lastBotStr, botStr);

        tft.fillRect(0, OSC_Y - 1, OSC_X - 1, OSC_H + 2, COL_BG);
        tft.setTextSize(1);
        tft.setTextColor(COL_LIGHT);
        tft.setCursor(1, OSC_Y);
        tft.print(topStr);
        tft.setCursor(1, OSC_Y + (OSC_H / 2) - 4);
        tft.print(midStr);
        tft.setCursor(1, OSC_Y + OSC_H - 8);
        tft.print(botStr);
    }

    // Blit full buffer over SPI in one pass -> zero flicker
    tft.drawRGBBitmap(OSC_X, OSC_Y, oscCanvas->getBuffer(), OSC_W, OSC_H);
}

void showWarning(const char *text, unsigned long now) {
    warningText = text;
    warningEndMs = now + WARNING_DURATION_MS;
    prevWarningActive = true;
    drawBottomBar(true);
}

void showStatusNow(const char *text) {
    warningText = text;
    warningEndMs = millis() + 2000;
    prevWarningActive = true;
    drawBottomBar(true);
}

void updateScreen(bool force) {
    unsigned long now = millis();
    bool warningActive = (now < warningEndMs);

    if (force) {
        tft.fillScreen(COL_BG);
        drawTopBar();
        drawBottomBar(warningActive);
        prevWarningActive = warningActive;

        if (detailMode) {
            drawDetailHeaderText(lastReading, batteries[activeBattery]);
            drawOscilloscope(lastReading, true);
        } else {
            drawSummaryValues(lastReading, batteries[activeBattery]);
        }

        lastDrawnFiltered_cV = (int)(lastReading.filteredV * 100.0f + 0.5f);
        lastDrawnInstant_cV  = (int)(lastReading.instantV  * 100.0f + 0.5f);
        lastDrawnMin_cV      = (int)(batteries[activeBattery].sessionMin * 100.0f + 0.5f);
        lastDrawnMax_cV      = (int)(batteries[activeBattery].sessionMax * 100.0f + 0.5f);
        lastDrawnKept        = lastReading.kept;
        lastDrawnSigma_mV    = (int)(lastReading.sigmaV * 1000.0f + 0.5f);
        lastDrawnValid       = lastReading.valid;
        newOscSample = false;
        return;
    }

    if (warningActive != prevWarningActive) {
        prevWarningActive = warningActive;
        drawBottomBar(warningActive);
    }

    int newFiltered_cV = (int)(lastReading.filteredV * 100.0f + 0.5f);
    int newInstant_cV  = (int)(lastReading.instantV  * 100.0f + 0.5f);
    int newMin_cV      = (int)(batteries[activeBattery].sessionMin * 100.0f + 0.5f);
    int newMax_cV      = (int)(batteries[activeBattery].sessionMax * 100.0f + 0.5f);
    int newSigma_mV    = (int)(lastReading.sigmaV * 1000.0f + 0.5f);

    bool textChanged = (newFiltered_cV != lastDrawnFiltered_cV) ||
                       (newInstant_cV  != lastDrawnInstant_cV)  ||
                       (lastReading.valid != lastDrawnValid)    ||
                       (detailMode && !(activeBattery == 2 && aaLoad.valid) &&
                        (newMin_cV != lastDrawnMin_cV ||
                         newMax_cV != lastDrawnMax_cV ||
                         lastReading.kept != lastDrawnKept ||
                         newSigma_mV != lastDrawnSigma_mV));

    if (textChanged) {
        lastDrawnFiltered_cV = newFiltered_cV;
        lastDrawnInstant_cV  = newInstant_cV;
        lastDrawnMin_cV      = newMin_cV;
        lastDrawnMax_cV      = newMax_cV;
        lastDrawnKept        = lastReading.kept;
        lastDrawnSigma_mV    = newSigma_mV;
        lastDrawnValid       = lastReading.valid;

        if (detailMode) drawDetailHeaderText(lastReading, batteries[activeBattery]);
        else            drawSummaryValues(lastReading, batteries[activeBattery]);
    }

    if (detailMode && newOscSample) {
        newOscSample = false;
        drawOscilloscope(lastReading, false);
    }
}

// ============================================================
// 8. AUTOMATED AA DOUBLE-PULSE LOAD TEST + INTERPRETER
//    Sequence: O1 -> 250ms Load (L1) -> 400ms Rest (O2) -> 250ms Load (L2)
// ============================================================
float calcInternalR(float openV, float loadV) {
    float drop = openV - loadV;
    if (drop < 0.0f) drop = 0.0f;
    float r = (loadV > 0.05f) ? LOAD_RESISTOR_OHM * (drop / loadV) : 99.9f;
    return (r > 99.9f) ? 99.9f : r;
}

void runAaDoublePulseTest() {
    unsigned long now = millis();

    if (activeBattery != 2) {
        showWarning("Load test: AA only!", now);
        return;
    }

    Measurement o1 = takeMeasurement(batteries[2]);
    if (!o1.valid || o1.filteredV < 0.40f) {
        aaLoad.valid = false;
        aaWaveFresh = false;
        oscFreezeUntilMs = 0;
        showWarning("No AA battery!", now);
        return;
    }

    // Clear scope so both dips frame cleanly across the window
    oscReset();
    showStatusNow("Testing (1/2)...");

    // Pre-pulse flat baseline (140 ms)
    for (int i = 0; i < PRE_SAMPLES; i++) {
        oscPush(readAaBurstV());
        delay(10);
    }

    // --- PULSE 1 (250 ms ON) ---
    const int avgSamples = LOAD_PULSE_SAMPLES - LOAD_SETTLE_SAMPLES;
    float load1Buf[avgSamples];
    digitalWrite(PIN_MOSFET, HIGH);
    for (int i = 0; i < LOAD_PULSE_SAMPLES; i++) {
        float v = readAaBurstV();
        oscPush(v);
        if (i >= LOAD_SETTLE_SAMPLES) load1Buf[i - LOAD_SETTLE_SAMPLES] = v;
        delay(10);
    }
    digitalWrite(PIN_MOSFET, LOW);

    // --- REST INTERVAL (~400 ms total: 380 ms loop + ~20 ms O2 measurement) ---
    showStatusNow("Resting...");
    for (int i = 0; i < LOAD_REST_SAMPLES; i++) {
        oscPush(readAaBurstV());
        delay(10);
    }
    Measurement o2 = takeMeasurement(batteries[2]);
    if (!o2.valid) o2 = o1; // Safety fallback if cell bumped loose mid-test

    // --- PULSE 2 (250 ms ON) ---
    showStatusNow("Testing (2/2)...");
    float load2Buf[avgSamples];
    digitalWrite(PIN_MOSFET, HIGH);
    for (int i = 0; i < LOAD_PULSE_SAMPLES; i++) {
        float v = readAaBurstV();
        oscPush(v);
        if (i >= LOAD_SETTLE_SAMPLES) load2Buf[i - LOAD_SETTLE_SAMPLES] = v;
        delay(10);
    }
    digitalWrite(PIN_MOSFET, LOW);

    // --- RECOVERY TAIL (160 ms) ---
    for (int i = 0; i < POST_SAMPLES; i++) {
        oscPush(readAaBurstV());
        delay(10);
    }

    // --- INTERPRETER CALCULATIONS ---
    float load1V = gaussianMean(load1Buf, avgSamples, nullptr, nullptr);
    float load2V = gaussianMean(load2Buf, avgSamples, nullptr, nullptr);
    float r1     = calcInternalR(o1.filteredV, load1V);
    float r2     = calcInternalR(o2.filteredV, load2V);

    float openAvgV      = (o1.filteredV + o2.filteredV) * 0.5f;
    float loadAvgV      = (load1V + load2V) * 0.5f;
    float dropAvgV      = openAvgV - loadAvgV;
    if (dropAvgV < 0.0f) dropAvgV = 0.0f;
    float recoveryDropV = o1.filteredV - o2.filteredV;
    float rAvg          = (r1 + r2) * 0.5f;
    float rDiff         = fabsf(r1 - r2);
    float rTol          = fmaxf(R_MIN_TOLERANCE_OHM, R_REL_TOLERANCE * rAvg);

    bool consistent   = (rDiff <= rTol);
    bool weakRecovery = (recoveryDropV > RECOVERY_MAX_DROP_V);
    int  truePct      = calcPercent(loadAvgV, batteries[2]);

    Verdict verdict;
    if (!consistent) {
        verdict = VERDICT_RETEST;
    } else if (loadAvgV < REPLACE_LOAD_V || rAvg > REPLACE_MAX_R_OHM) {
        verdict = VERDICT_REPLACE;
    } else if (loadAvgV >= READY_MIN_LOAD_V && rAvg <= READY_MAX_R_OHM && !weakRecovery) {
        verdict = VERDICT_READY;
    } else {
        verdict = VERDICT_LIGHT;
    }

    aaLoad.valid         = true;
    aaLoad.open1V        = o1.filteredV;
    aaLoad.open2V        = o2.filteredV;
    aaLoad.openAvgV      = openAvgV;
    aaLoad.load1V        = load1V;
    aaLoad.load2V        = load2V;
    aaLoad.loadAvgV      = loadAvgV;
    aaLoad.dropAvgV      = dropAvgV;
    aaLoad.recoveryDropV = recoveryDropV;
    aaLoad.r1            = r1;
    aaLoad.r2            = r2;
    aaLoad.rAvg          = rAvg;
    aaLoad.rDiff         = rDiff;
    aaLoad.consistent    = consistent;
    aaLoad.weakRecovery  = weakRecovery;
    aaLoad.truePct       = truePct;
    aaLoad.verdict       = verdict;

    // Report-friendly Serial log
    Serial.println("---- AA DOUBLE-PULSE LOAD TEST ----");
    Serial.printf("Pulse 1 -> O1: %.3fV | L1: %.3fV | R1: %.2f Ohm\n", o1.filteredV, load1V, r1);
    Serial.printf("Pulse 2 -> O2: %.3fV | L2: %.3fV | R2: %.2f Ohm\n", o2.filteredV, load2V, r2);
    Serial.printf("Average -> Open: %.3fV | Load: %.3fV | Sag: %.0fmV | R_avg: %.2f Ohm\n",
                  openAvgV, loadAvgV, dropAvgV * 1000.0f, rAvg);
    Serial.printf("Checks  -> |R1-R2|: %.2f Ohm (tol %.2f, %s) | RecDrop: %.0fmV (%s)\n",
                  rDiff, rTol, consistent ? "OK" : "FAIL",
                  recoveryDropV * 1000.0f, weakRecovery ? "SLOW" : "OK");
    Serial.printf("Result  -> True ~%d%% | Verdict: %s\n", truePct, getVerdictText(verdict));
    Serial.println("-----------------------------------");

    // Preserve double-dip trace: freeze 5 s if in Detail, or wait until user opens Detail
    if (detailMode) {
        aaWaveFresh = false;
        oscFreezeUntilMs = millis() + OSC_FREEZE_MS;
    } else {
        aaWaveFresh = true;
        oscFreezeUntilMs = 0;
    }

    lastReading = o2;
    warningEndMs = 0;
    lastMeasureMs = millis();
    fullRedrawNeeded = true;
}

// ============================================================
// 9. SETUP & LOOP
// ============================================================
void setup() {
    Serial.begin(115200);
    delay(250);

    pinMode(PIN_MOSFET, OUTPUT);
    digitalWrite(PIN_MOSFET, LOW);

    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);

    // Disable MISO (-1) so SPI never touches the D9 button pin
    SPI.begin(D8, -1, D10, -1);
    tft.initR(INITR_BLACKTAB);
    tft.setRotation(3);
    tft.setTextWrap(false);

    // Re-apply internal pull-ups after initR()
    pinMode(PIN_BTN_LEFT, INPUT_PULLUP);
    pinMode(PIN_BTN_RIGHT, INPUT_PULLUP);

    oscCanvas = new GFXcanvas16(OSC_W, OSC_H);
    oscReset();

    lastReading = takeMeasurement(batteries[activeBattery]);
    oscPush(lastReading.valid ? lastReading.instantV : -1.0f);
    updateScreen(true);

    Serial.println("=== C3 BATTERY TESTER + DOUBLE-PULSE INTERPRETER READY ===");
}

void loop() {
    unsigned long now = millis();

    // 1. Buttons
    ButtonEvent evLeft  = readButton(btnLeft, now);
    ButtonEvent evRight = readButton(btnRight, now);

    // Right button (D9): Short = Prev | Hold = Toggle Summary / Detail
    if (evRight == EVT_SHORT) {
        activeBattery = (activeBattery + 2) % 3;
        aaWaveFresh = false;
        oscFreezeUntilMs = 0;
        oscReset();
        lastReading = takeMeasurement(batteries[activeBattery]);
        oscPush(lastReading.valid ? lastReading.instantV : -1.0f);
        fullRedrawNeeded = true;
    } else if (evRight == EVT_LONG) {
        detailMode = !detailMode;
        if (detailMode && activeBattery == 2 && aaWaveFresh) {
            aaWaveFresh = false;
            oscFreezeUntilMs = now + OSC_FREEZE_MS;
        }
        fullRedrawNeeded = true;
    }

    // Left button (D3): Short = Next | Hold = AA 2-Pulse Load Test
    if (evLeft == EVT_SHORT) {
        activeBattery = (activeBattery + 1) % 3;
        aaWaveFresh = false;
        oscFreezeUntilMs = 0;
        oscReset();
        lastReading = takeMeasurement(batteries[activeBattery]);
        oscPush(lastReading.valid ? lastReading.instantV : -1.0f);
        fullRedrawNeeded = true;
    } else if (evLeft == EVT_LONG) {
        runAaDoublePulseTest();
    }

    // Expire oscilloscope post-test freeze timer
    if (oscFreezeUntilMs > 0 && (long)(now - oscFreezeUntilMs) >= 0) {
        oscFreezeUntilMs = 0;
    }

    // 2. Periodic measurement & oscilloscope push
    unsigned long interval = detailMode ? DETAIL_INTERVAL_MS : SUMMARY_INTERVAL_MS;
    if (now - lastMeasureMs >= interval) {
        lastMeasureMs = now;
        lastReading = takeMeasurement(batteries[activeBattery]);

        // Clear stored AA test if cell is pulled out or swapped
        if (activeBattery == 2 && aaLoad.valid) {
            if (!lastReading.valid ||
                fabsf(lastReading.filteredV - aaLoad.openAvgV) > SWAP_RESET_DELTA_V) {
                aaLoad.valid = false;
                aaWaveFresh = false;
                oscFreezeUntilMs = 0;
                fullRedrawNeeded = true;
            }
        }

        // Preserve double-dip waveform while untouched in Summary or during Detail freeze
        bool holdOsc = (activeBattery == 2 && aaLoad.valid &&
                        (aaWaveFresh || oscFreezeUntilMs > 0));
        if (!holdOsc) {
            oscPush(lastReading.valid ? lastReading.instantV : -1.0f);
            newOscSample = true;
        }
    }

    // 3. Screen refresh
    if (fullRedrawNeeded) {
        fullRedrawNeeded = false;
        updateScreen(true);
    } else {
        updateScreen(false);
    }

    // 4. Periodic Serial summary
    if (now - lastSerialMs >= SERIAL_INTERVAL_MS) {
        lastSerialMs = now;
        Serial.printf("[%s] Avg: %.3fV | Live: %.3fV | s: %.1fmV (%d/%d)\n",
                      batteries[activeBattery].name, lastReading.filteredV, lastReading.instantV,
                      lastReading.sigmaV * 1000.0f, lastReading.kept, SAMPLE_COUNT);
    }
}