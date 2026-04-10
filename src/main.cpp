#include <Arduino.h>
#include <DHT.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>

// Pin definitions
#define DHT_PIN       4
#define DHT_TYPE      DHT11
#define LED_RED_PIN   25
#define LED_GREEN_PIN 26
#define LED_BLUE_PIN  27
#define BUZZER_PIN    32
#define BTN_MODE_PIN  34
#define BTN_RESET_PIN 35
#define LDR_PIN       36
#define TFT_CS        5
#define TFT_DC        2
#define TFT_RST       15
#define ENC_CLK       33
#define ENC_DT        14
#define ENC_SW        12

// Operating modes
enum Mode {
    MODE_STANDARD,
    MODE_HIGH_SENSITIVITY,
    MODE_USER_EDITABLE,
    MODE_INSPECTION,
    MODE_COUNT
};


const char* MODE_NAMES[] = { "Standard", "Hi-Sens", "User Edit", "Inspect" };

// System status
enum SystemStatus {
    STATUS_NORMAL,
    STATUS_UNSAFE,
    STATUS_INSPECTION,
    STATUS_LOCKOUT
};

const char* STATUS_NAMES[] = { "NORMAL", "UNSAFE", "INSPECT", "LOCKOUT" };

// Threshold values per mode
struct ThresholdSet {
    float tempMin, tempMax, humMin, humMax;
};

const ThresholdSet PRESETS[] = {
    {18.0, 35.0, 20.0, 60.0},   // Standard
    {15.0, 25.0, 30.0, 55.0},   // High-Sensitivity
    {18.0, 35.0, 20.0, 60.0},   // User Editable defaults
    {-999, 999, -999, 999}       // Inspection (no limits)
};

ThresholdSet thresholds[4];

// Rotary encoder edit state
enum EditField { EDIT_NONE = -1, EDIT_TEMP_MIN = 0, EDIT_TEMP_MAX = 1,
                 EDIT_HUM_MIN = 2, EDIT_HUM_MAX = 3, EDIT_FIELD_COUNT = 4 };

EditField currentEditField = EDIT_NONE;
bool editingActive = false;
float editStep = 0.5;

// User-editable threshold limits (per spec: 0-50C, 0-100%)
float tempMinLimit = 0, tempMaxLimit = 50;
float humMinLimit  = 0, humMaxLimit  = 100;

// Encoder state
int lastEncoderCLK = HIGH;
bool lastEncBtnState = HIGH;
unsigned long lastEncBtnTime = 0;

// Timing constants
const unsigned long SENSOR_INTERVAL        = 2000;
const unsigned long LOG_INTERVAL           = 30000;
const unsigned long SERIAL_INTERVAL        = 5000;
const unsigned long DISPLAY_INTERVAL       = 500;
const unsigned long UNSAFE_TONE_INTERVAL   = 2000;
const unsigned long INSPECT_INTERVAL       = 3000;
const unsigned long LOCKOUT_TONE_INTERVAL  = 30000;
const unsigned long LOCKOUT_FLASH_INTERVAL = 500;
const unsigned long DEBOUNCE_DELAY         = 200;
const unsigned long RESET_HOLD_TIME        = 5000;
const unsigned long LOCKOUT_WINDOW         = 900000;
const unsigned long LOCKOUT_CUMULATIVE     = 300000;
const unsigned long MAX_DATA_AGE           = 86400000UL;
const unsigned long PEAK_WINDOW            = 7200000UL;
const int LDR_STOPPED_THRESHOLD            = 150;

// Circular buffer for 24h data logging (2880 entries at 30s intervals)
const int MAX_ENTRIES = 2880;

struct LogEntry {
    float temperature, humidity;
    SystemStatus status;
    Mode mode;
    unsigned long timestamp;
};

LogEntry logBuffer[MAX_ENTRIES];
int logHead = 0, logCount = 0;

// Unsafe event tracking for lock-out detection
struct UnsafeEvent {
    unsigned long startTime, duration;
};

const int MAX_UNSAFE_EVENTS = 20;
UnsafeEvent unsafeEvents[MAX_UNSAFE_EVENTS];
int unsafeEventCount = 0;

// Global objects
Adafruit_ST7735 tft = Adafruit_ST7735(TFT_CS, TFT_DC, TFT_RST);
DHT dht(DHT_PIN, DHT_TYPE);

// Timing trackers
unsigned long lastSensorRead = 0, lastLogTime = 0, lastSerialTime = 0;
unsigned long lastDisplayTime = 0, lastToneTime = 0, lastFlashTime = 0;
unsigned long lastModeBtnTime = 0, resetHoldStart = 0;

// Sensor readings
float latestTemp = 0, latestHum = 0;
bool latestValid = false;
int ldrValue = 0;

// Mode and status state
Mode currentMode = MODE_STANDARD;
Mode userSelectedMode = MODE_STANDARD;
SystemStatus currentStatus = STATUS_NORMAL;
bool lockedOut = false;
bool flashState = false;
bool lastModeBtnState = HIGH;
bool resetHeld = false;
bool currentlyUnsafe = false;
unsigned long unsafeStartTime = 0;
bool buzzerActive = false;

// LED helpers 
void setLED(bool r, bool g, bool b) {
    digitalWrite(LED_RED_PIN,   r ? HIGH : LOW);
    digitalWrite(LED_GREEN_PIN, g ? HIGH : LOW);
    digitalWrite(LED_BLUE_PIN,  b ? HIGH : LOW);
}
void showGreen() { setLED(false, true,  false); }
void showRed()   { setLED(true,  false, false); }
void showBlue()  { setLED(false, false, true);  }
void ledOff()    { setLED(false, false, false); }

// Buzzer helpers 
void playAlarmTone() { tone(BUZZER_PIN, 1000, 200); buzzerActive = true; }
void playChirp()     { tone(BUZZER_PIN, 2500, 60);  buzzerActive = true; }
void playLockTone()  { tone(BUZZER_PIN, 800,  500); buzzerActive = true; }
void playClickTone() { tone(BUZZER_PIN, 3000, 20);  buzzerActive = true; }

//Circular buffer 
void storeReading(float temp, float hum, SystemStatus status, Mode mode) {
    logBuffer[logHead] = { temp, hum, status, mode, millis() };
    logHead = (logHead + 1) % MAX_ENTRIES;
    if (logCount < MAX_ENTRIES) logCount++;
}

void discardOldEntries() {
    unsigned long now = millis();
    while (logCount > 0) {
        int idx = (logHead - logCount + MAX_ENTRIES) % MAX_ENTRIES;
        if (now - logBuffer[idx].timestamp > MAX_DATA_AGE) logCount--;
        else break;
    }
}

float getPeakTemp() {
    float peak = -999;
    unsigned long now = millis();
    for (int i = 0; i < logCount; i++) {
        int idx = (logHead - logCount + i + MAX_ENTRIES) % MAX_ENTRIES;
        if (now - logBuffer[idx].timestamp <= PEAK_WINDOW && logBuffer[idx].temperature > peak)
            peak = logBuffer[idx].temperature;
    }
    return (peak > -999) ? peak : 0;
}

float getPeakHum() {
    float peak = -999;
    unsigned long now = millis();
    for (int i = 0; i < logCount; i++) {
        int idx = (logHead - logCount + i + MAX_ENTRIES) % MAX_ENTRIES;
        if (now - logBuffer[idx].timestamp <= PEAK_WINDOW && logBuffer[idx].humidity > peak)
            peak = logBuffer[idx].humidity;
    }
    return (peak > -999) ? peak : 0;
}

const char* rangeStr(float val, float lo, float hi) {
    if (val < lo) return "BELOW";
    if (val > hi) return "ABOVE";
    return "OK";
}

// Lock-out logic 
void pruneOldUnsafeEvents() {
    // Guard against unsigned underflow in the first 15 minutes of runtime
    if (millis() < LOCKOUT_WINDOW) return;
    unsigned long cutoff = millis() - LOCKOUT_WINDOW;
    int w = 0;
    for (int i = 0; i < unsafeEventCount; i++) {
        if (unsafeEvents[i].startTime >= cutoff) unsafeEvents[w++] = unsafeEvents[i];
    }
    unsafeEventCount = w;
}

void checkLockOutCondition() {
    int count = 0;
    unsigned long total = 0;
    // Same underflow guard: if under 15 minutes, all events are within the window
    if (millis() < LOCKOUT_WINDOW) {
        for (int i = 0; i < unsafeEventCount; i++) {
            count++;
            total += unsafeEvents[i].duration;
        }
    } else {
        unsigned long cutoff = millis() - LOCKOUT_WINDOW;
        for (int i = 0; i < unsafeEventCount; i++) {
            if (unsafeEvents[i].startTime >= cutoff) {
                count++;
                total += unsafeEvents[i].duration;
            }
        }
    }
    if (count >= 2 && total >= LOCKOUT_CUMULATIVE) {
        lockedOut = true;
        currentStatus = STATUS_LOCKOUT;
        editingActive = false;
        currentEditField = EDIT_NONE;
        Serial.println(F("[LOG] LOCKOUT triggered"));
    }
}

// Rotary encoder 
void readEncoder() {
    if (!editingActive || currentMode != MODE_USER_EDITABLE) return;
    int currentCLK = digitalRead(ENC_CLK);
    if (currentCLK == LOW && lastEncoderCLK == HIGH) {
        float delta = (digitalRead(ENC_DT) == HIGH) ? editStep : -editStep;
        ThresholdSet& t = thresholds[MODE_USER_EDITABLE];
        switch (currentEditField) {
            case EDIT_TEMP_MIN: t.tempMin = constrain(t.tempMin + delta, tempMinLimit, t.tempMax - editStep); break;
            case EDIT_TEMP_MAX: t.tempMax = constrain(t.tempMax + delta, t.tempMin + editStep, tempMaxLimit); break;
            case EDIT_HUM_MIN:  t.humMin  = constrain(t.humMin  + delta, humMinLimit,  t.humMax  - editStep); break;
            case EDIT_HUM_MAX:  t.humMax  = constrain(t.humMax  + delta, t.humMin  + editStep, humMaxLimit);  break;
            default: break;
        }
        playClickTone();
    }
    lastEncoderCLK = currentCLK;
}

void handleEncoderButton() {
    if (currentMode != MODE_USER_EDITABLE || lockedOut) return;
    bool btnState = digitalRead(ENC_SW);
    unsigned long now = millis();
    if (btnState == LOW && lastEncBtnState == HIGH && (now - lastEncBtnTime >= DEBOUNCE_DELAY)) {
        lastEncBtnTime = now;
        if (!editingActive) {
            editingActive = true;
            currentEditField = EDIT_TEMP_MIN;
            playChirp();
        } else {
            int next = (int)currentEditField + 1;
            if (next >= EDIT_FIELD_COUNT) {
                editingActive = false;
                currentEditField = EDIT_NONE;
                playChirp();
            } else {
                currentEditField = (EditField)next;
                playClickTone();
            }
        }
    }
    lastEncBtnState = btnState;
}

// Mode management 
void cycleMode() {
    if (editingActive) { editingActive = false; currentEditField = EDIT_NONE; }
    switch (currentMode) {
        case MODE_STANDARD:         currentMode = MODE_HIGH_SENSITIVITY; break;
        case MODE_HIGH_SENSITIVITY: currentMode = MODE_USER_EDITABLE;   break;
        case MODE_USER_EDITABLE:    currentMode = MODE_STANDARD;        break;
        default:                    currentMode = MODE_STANDARD;        break;
    }
    userSelectedMode = currentMode;
    Serial.print(F("[LOG] Mode: ")); Serial.println(MODE_NAMES[currentMode]);
}

SystemStatus evaluateStatus() {
    if (lockedOut) return STATUS_LOCKOUT;
    if (currentMode == MODE_INSPECTION) return STATUS_INSPECTION;
    if (!latestValid) return STATUS_UNSAFE;
    const ThresholdSet& t = thresholds[currentMode];
    bool ok = (latestTemp >= t.tempMin && latestTemp <= t.tempMax &&
               latestHum  >= t.humMin  && latestHum  <= t.humMax);
    return ok ? STATUS_NORMAL : STATUS_UNSAFE;
}

// LED and buzzer output patterns 
void updateOutputs() {
    unsigned long now = millis();
    switch (currentStatus) {
        case STATUS_NORMAL:
            showGreen();
            if (buzzerActive) { noTone(BUZZER_PIN); buzzerActive = false; }
            break;
        case STATUS_UNSAFE:
            showRed();
            if (now - lastToneTime >= UNSAFE_TONE_INTERVAL) {
                lastToneTime = now;
                playAlarmTone();
            }
            break;
        case STATUS_INSPECTION:
            if (now - lastFlashTime >= INSPECT_INTERVAL) {
                lastFlashTime = now;
                flashState = !flashState;
                if (flashState) { showBlue(); playChirp(); delay(100); playChirp(); }
                else            { ledOff(); }
            }
            break;
        case STATUS_LOCKOUT:
            if (now - lastFlashTime >= LOCKOUT_FLASH_INTERVAL) {
                lastFlashTime = now;
                flashState = !flashState;
                if (flashState) showRed(); else showBlue();
            }
            if (now - lastToneTime >= LOCKOUT_TONE_INTERVAL) {
                lastToneTime = now;
                playLockTone();
            }
            break;
    }
}

// TFT display colours 
#define COL_BLACK    ST77XX_BLACK
#define COL_WHITE    ST77XX_WHITE
#define COL_RED      ST77XX_RED
#define COL_GREEN    0x07E0
#define COL_BLUE     ST77XX_BLUE
#define COL_DARKGREY 0x4208
#define COL_YELLOW   ST77XX_YELLOW
#define COL_CYAN     ST77XX_CYAN
#define COL_MAGENTA  ST77XX_MAGENTA

uint16_t statusBarColor() {
    switch (currentStatus) {
        case STATUS_NORMAL:     return COL_GREEN;
        case STATUS_UNSAFE:     return COL_RED;
        case STATUS_INSPECTION: return COL_BLUE;
        case STATUS_LOCKOUT:    return COL_MAGENTA;
        default:                return COL_DARKGREY;
    }
}

// Edit overlay shown when adjusting thresholds in User Editable mode
void drawEditOverlay() {
    ThresholdSet& t = thresholds[MODE_USER_EDITABLE];
    tft.fillRect(0, 88, 160, 40, COL_BLACK);
    tft.setTextSize(1);

    tft.setCursor(4, 90);
    tft.setTextColor(COL_CYAN);
    tft.print(F("EDIT: "));
    tft.setTextColor(COL_YELLOW);
    if (currentEditField == EDIT_TEMP_MIN)      tft.print(F("Temp Min"));
    else if (currentEditField == EDIT_TEMP_MAX) tft.print(F("Temp Max"));
    else if (currentEditField == EDIT_HUM_MIN)  tft.print(F("Hum Min"));
    else                                        tft.print(F("Hum Max"));

    tft.setCursor(4, 102);
    tft.setTextColor(currentEditField == EDIT_TEMP_MIN ? COL_YELLOW : COL_DARKGREY);
    tft.print(F("T>")); tft.print(t.tempMin, 1);
    tft.setCursor(60, 102);
    tft.setTextColor(currentEditField == EDIT_TEMP_MAX ? COL_YELLOW : COL_DARKGREY);
    tft.print(F("T<")); tft.print(t.tempMax, 1);

    tft.setCursor(4, 114);
    tft.setTextColor(currentEditField == EDIT_HUM_MIN ? COL_YELLOW : COL_DARKGREY);
    tft.print(F("H>")); tft.print(t.humMin, 1);
    tft.setCursor(60, 114);
    tft.setTextColor(currentEditField == EDIT_HUM_MAX ? COL_YELLOW : COL_DARKGREY);
    tft.print(F("H<")); tft.print(t.humMax, 1);
}

// Main screen, refreshed every 500ms. Fixed layout:
//   y  0-20  status bar (mode + status colour coded)
//   y 22-32  lock-out warning (blank otherwise)
//   y 36-62  temperature reading
//   y 64-90  humidity reading
//   y 92-128 peak values + buffer count, or edit overlay
void drawScreen() {
    const ThresholdSet& t = thresholds[currentMode];

    // Status bar
    tft.fillRect(0, 0, 160, 20, statusBarColor());
    tft.setTextColor(COL_BLACK);
    tft.setTextSize(1);
    tft.setCursor(4, 3);  tft.print(F("Mode: "));   tft.print(MODE_NAMES[currentMode]);
    tft.setCursor(4, 12); tft.print(F("Status: ")); tft.print(STATUS_NAMES[currentStatus]);

    // Lock-out warning row
    tft.fillRect(0, 22, 160, 12, COL_BLACK);
    if (currentStatus == STATUS_LOCKOUT) {
        tft.setTextColor(COL_RED);
        tft.setCursor(4, 24);
        tft.print(F("HOLD RESET 5s TO CLEAR"));
    }

    // Temperature
    tft.fillRect(0, 36, 160, 26, COL_BLACK);
    tft.setTextColor(COL_WHITE); tft.setTextSize(1);
    tft.setCursor(4, 36); tft.print(F("TEMP"));
    if (latestValid) {
        bool ok = (currentMode == MODE_INSPECTION) || (latestTemp >= t.tempMin && latestTemp <= t.tempMax);
        tft.setTextSize(2); tft.setCursor(4, 48);
        tft.setTextColor(ok ? COL_GREEN : COL_RED);
        tft.print(latestTemp, 1); tft.setTextSize(1); tft.print(F("C"));
        if (currentMode != MODE_INSPECTION) {
            tft.setCursor(100, 36); tft.setTextColor(COL_DARKGREY);
            tft.print(t.tempMin, 0); tft.print(F("-")); tft.print(t.tempMax, 0); tft.print(F("C"));
            tft.setCursor(100, 48); tft.setTextColor(COL_YELLOW);
            tft.print(F("[")); tft.print(rangeStr(latestTemp, t.tempMin, t.tempMax)); tft.print(F("]"));
        }
    } else {
        tft.setTextSize(2); tft.setCursor(4, 48); tft.setTextColor(COL_RED); tft.print(F("--.-"));
    }

    // Humidity
    tft.fillRect(0, 64, 160, 26, COL_BLACK);
    tft.setTextColor(COL_WHITE); tft.setTextSize(1);
    tft.setCursor(4, 64); tft.print(F("HUM"));
    if (latestValid) {
        bool ok = (currentMode == MODE_INSPECTION) || (latestHum >= t.humMin && latestHum <= t.humMax);
        tft.setTextSize(2); tft.setCursor(4, 76);
        tft.setTextColor(ok ? COL_GREEN : COL_RED);
        tft.print(latestHum, 1); tft.setTextSize(1); tft.print(F("%"));
        if (currentMode != MODE_INSPECTION) {
            tft.setCursor(100, 64); tft.setTextColor(COL_DARKGREY);
            tft.print(t.humMin, 0); tft.print(F("-")); tft.print(t.humMax, 0); tft.print(F("%"));
            tft.setCursor(100, 76); tft.setTextColor(COL_YELLOW);
            tft.print(F("[")); tft.print(rangeStr(latestHum, t.humMin, t.humMax)); tft.print(F("]"));
        }
    } else {
        tft.setTextSize(2); tft.setCursor(4, 76); tft.setTextColor(COL_RED); tft.print(F("--.-"));
    }

    // Bottom: edit overlay or peak values
    if (editingActive && currentMode == MODE_USER_EDITABLE) {
        drawEditOverlay();
    } else {
        tft.fillRect(0, 92, 160, 36, COL_BLACK);
        tft.setTextSize(1);
        tft.setCursor(4, 94);  tft.setTextColor(COL_CYAN);
        tft.print(F("Peak T: ")); tft.print(getPeakTemp(), 1); tft.print(F("C"));
        tft.setCursor(4, 106); tft.setTextColor(COL_CYAN);
        tft.print(F("Peak H: ")); tft.print(getPeakHum(), 1); tft.print(F("%"));
        tft.setCursor(4, 118); tft.setTextColor(COL_DARKGREY);
        tft.print(F("Log: ")); tft.print(logCount); tft.print(F("/")); tft.print(MAX_ENTRIES);
    }
}

// Serial debug report (Feature B, every 5 seconds)
void printDebugReport() {
    const ThresholdSet& t = thresholds[currentMode];
    Serial.println();
    Serial.println(F("── CNC Monitor ──"));
    Serial.print(F("Mode: "));    Serial.print(MODE_NAMES[currentMode]);
    Serial.print(F(" | Status: ")); Serial.println(STATUS_NAMES[currentStatus]);
    if (latestValid) {
        Serial.print(F("Temp: ")); Serial.print(latestTemp, 1);
        Serial.print(F("C [")); Serial.print(rangeStr(latestTemp, t.tempMin, t.tempMax)); Serial.println(F("]"));
        Serial.print(F("Hum:  ")); Serial.print(latestHum, 1);
        Serial.print(F("% [")); Serial.print(rangeStr(latestHum, t.humMin, t.humMax)); Serial.println(F("]"));
    } else {
        Serial.println(F("Sensor: no valid reading"));
    }
    Serial.print(F("LDR: ")); Serial.print(ldrValue);
    Serial.println(ldrValue < LDR_STOPPED_THRESHOLD ? F(" (STOPPED)") : F(" (RUNNING)"));
    Serial.print(F("Peak T: ")); Serial.print(getPeakTemp(), 1);
    Serial.print(F("C  H: ")); Serial.print(getPeakHum(), 1); Serial.println(F("%"));
    Serial.print(F("Buffer: ")); Serial.print(logCount); Serial.print(F("/")); Serial.println(MAX_ENTRIES);
    Serial.print(F("Unsafe events: ")); Serial.print(unsafeEventCount);
    Serial.print(F("  Locked: ")); Serial.println(lockedOut ? F("YES") : F("NO"));
}

// Setup 
void setup() {
    Serial.begin(115200);
    delay(1000);

    pinMode(LED_RED_PIN,   OUTPUT);
    pinMode(LED_GREEN_PIN, OUTPUT);
    pinMode(LED_BLUE_PIN,  OUTPUT);
    pinMode(BUZZER_PIN,    OUTPUT);
    pinMode(BTN_MODE_PIN,  INPUT);
    pinMode(BTN_RESET_PIN, INPUT);
    pinMode(LDR_PIN,       INPUT);
    pinMode(ENC_CLK,       INPUT_PULLUP);
    pinMode(ENC_DT,        INPUT_PULLUP);
    pinMode(ENC_SW,        INPUT_PULLUP);

    for (int i = 0; i < 4; i++) thresholds[i] = PRESETS[i];

    tft.initR(INITR_GREENTAB);
    tft.setRotation(1);
    tft.fillScreen(COL_BLACK);

    dht.begin();
    lastEncoderCLK = digitalRead(ENC_CLK);
    Serial.println(F("CNC Monitor ready."));
}

// Main loop 
void loop() {
    unsigned long now = millis();

    // 1. Read sensors every 2 seconds (Feature A)
    if (now - lastSensorRead >= SENSOR_INTERVAL) {
        lastSensorRead = now;
        float temp = dht.readTemperature();
        float hum  = dht.readHumidity();
        ldrValue = analogRead(LDR_PIN);
        if (isnan(temp) || isnan(hum)) latestValid = false;
        else { latestTemp = temp; latestHum = hum; latestValid = true; }
    }

    // 2. Poll rotary encoder every loop iteration (Feature E)
    readEncoder();
    handleEncoderButton();

    // 3. Handle lock-out state (Feature D)
    if (lockedOut) {
        currentStatus = STATUS_LOCKOUT;
        bool resetPressed = (digitalRead(BTN_RESET_PIN) == LOW);
        if (resetPressed && !resetHeld) {
            resetHoldStart = now;
            resetHeld = true;
        } else if (!resetPressed) {
            resetHeld = false;
        } else if (resetHeld && (now - resetHoldStart >= RESET_HOLD_TIME)) {
            lockedOut = false;
            unsafeEventCount = 0;
            currentlyUnsafe = false;
            currentMode = userSelectedMode;
            resetHeld = false;
            Serial.println(F("[LOG] Lockout cleared"));
        }

    } else {
        // 4. Automatic inspection mode via LDR (Feature D)
        bool machineStopped = (ldrValue < LDR_STOPPED_THRESHOLD);
        if (machineStopped && currentMode != MODE_INSPECTION) {
            if (editingActive) { editingActive = false; currentEditField = EDIT_NONE; }
            userSelectedMode = currentMode;
            currentMode = MODE_INSPECTION;
            lastFlashTime = 0;
            flashState = false;
            Serial.println(F("[LOG] Mode: Inspect (auto)"));
        } else if (!machineStopped && currentMode == MODE_INSPECTION) {
            currentMode = userSelectedMode;
            Serial.print(F("[LOG] Mode: ")); Serial.println(MODE_NAMES[currentMode]);
        }

        // 5. Mode button, disabled during inspection (Feature D)
        if (currentMode != MODE_INSPECTION) {
            bool btnState = digitalRead(BTN_MODE_PIN);
            if (btnState == LOW && lastModeBtnState == HIGH &&
                (now - lastModeBtnTime >= DEBOUNCE_DELAY)) {
                lastModeBtnTime = now;
                cycleMode();
            }
            lastModeBtnState = btnState;
        }

        // 6. Evaluate system status
        currentStatus = evaluateStatus();

        // 7. Track unsafe events for lock-out detection (Feature D)
        if (currentStatus == STATUS_UNSAFE) {
            if (!currentlyUnsafe) { currentlyUnsafe = true; unsafeStartTime = now; }
        } else {
            if (currentlyUnsafe) {
                currentlyUnsafe = false;
                if (unsafeEventCount < MAX_UNSAFE_EVENTS) {
                    unsafeEvents[unsafeEventCount++] = { unsafeStartTime, now - unsafeStartTime };
                }
                pruneOldUnsafeEvents();
                checkLockOutCondition();
            }
        }
    }

    // 8. Log to circular buffer every 30 seconds (Feature B)
    if (now - lastLogTime >= LOG_INTERVAL) {
        lastLogTime = now;
        if (latestValid) { storeReading(latestTemp, latestHum, currentStatus, currentMode); discardOldEntries(); }
    }

    // 9. Serial debug output every 5 seconds (Feature B)
    if (now - lastSerialTime >= SERIAL_INTERVAL) {
        lastSerialTime = now;
        printDebugReport();
    }

    // 10. Update TFT display every 500ms (Feature C)
    if (now - lastDisplayTime >= DISPLAY_INTERVAL) {
        lastDisplayTime = now;
        drawScreen();
    }

    // 11. Update LED and buzzer patterns (Feature A / C)
    updateOutputs();
}