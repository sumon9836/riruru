/*
 * SMD Hot-Air Blower Controller  --  ESP32-WROOM-32 (38-pin DevKit)
 * Hardware : 2x KY-040 encoder (Temp + Fan), ST7735 1.8" TFT (LANDSCAPE 160x128),
 *            TTP223 touch, reed switch, MAX6675 + K-type, triac/SSR heater, PWM fan, buzzer
 * Libraries: Adafruit GFX Library, Adafruit ST7735 and ST7789 Library
 *
 * v5 (this file): NEW DISPLAY SYSTEM
 *   - Landscape display (160x128).
 *   - Heater ON / adjusting Temp, Fan / channel change / cooling / fault:
 *       normal UI only (fan panel + temperature panel + status line). NO robot eyes.
 *   - SLEEP mode only (touch off, reed switch / holder, auto-off finished):
 *       pure black background + white robot eyes with many cute animations.
 *       Mouth / nose / small icons appear only during special animations.
 *   - Eye color and FX (mouth, nose, Zzz, ?, ! ...) color are editable in Settings.
 *   - Temp / Fan / Heater / PID / Safety code is unchanged from v4.
 *
 * Settings menu: hold both encoder buttons together for 2 seconds.
 *      Fan button (short press)  = next item, turn any encoder to change the value,
 *      Temp button (short press) = save and exit.
 *
 * Encoders: Temp button short press = next channel, Fan button short press = previous channel.
 *
 * Wiring notes: same as v4 (heater GPIO26 -> NPN -> MOC3021 -> BT136, fan GPIO27 -> MOSFET).
 */

#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <Fonts/FreeSansBold9pt7b.h>
#include <Preferences.h>
#include <math.h>
#include "esp_task_wdt.h"

// =====================================================================
//  PIN MAP
// =====================================================================
#define PIN_TFT_CS     5
#define PIN_TFT_DC     16
#define PIN_TFT_RST    17
#define PIN_TFT_BL     4
#define PIN_TC_SCK     22
#define PIN_TC_CS      21
#define PIN_TC_SO      19
#define PIN_ENT_CLK    32
#define PIN_ENT_DT     33
#define PIN_ENT_SW     25
#define PIN_ENF_CLK    34
#define PIN_ENF_DT     35
#define PIN_ENF_SW     36
#define PIN_TOUCH      39
#define PIN_REED       14
#define PIN_HEATER     26
#define PIN_FAN        27
#define PIN_BUZZER     13

// =====================================================================
//  CONFIG
// =====================================================================
#define TFT_TAB          INITR_BLACKTAB
#define TFT_INVERT       false
#define TFT_SPI_HZ       27000000UL
#define TFT_ROTATION     1      // landscape. If the picture is upside down use 3

// 0 = robot eyes only in SLEEP (default). 1 = eyes also while the gun is cooling down
#define EYES_DURING_COOL 0

#define HEATER_DRIVE_PWM 0
#define HEATER_PWM_HZ    490
#define HEATER_WINDOW_MS 500
#define FAN_PWM_HZ       25000
#define FAN_KICK_MS      300
#define FAN_KICK_BELOW   70.0f
#define REED_AUTO        1

#define ENC_TEMP_INVERT  false
#define ENC_FAN_INVERT   false

#define NUM_CH           4
#define AUTO_OFF_DEFAULT_MIN 20
#define AUTO_OFF_WARN_MS 30000
#define SHORT_PRESS_MS   700

const int SET_MIN_C = 100, SET_MAX_C = 500, SET_STEP_C = 5;
const int FAN_MIN_PCT = 10, FAN_MAX_PCT = 100, FAN_STEP_PCT = 5;
const int FAN_DISPLAY_MIN = 10;

const int CH_DEF_SET[NUM_CH] = {180, 250, 320, 380};
const int CH_DEF_FAN[NUM_CH] = { 40,  50,  60,  70};

const float PEAK_MAX_DUTY      = 100.0f;
const float NORMAL_MAX_DUTY    = 90.0f;
const float PEAK_ENTER_ERR_C   = 25.0f;
const float PEAK_EXIT_ERR_C    = 3.0f;
const float PEAK_TAPER_C       = 35.0f;
const uint32_t PEAK_MAX_RUN_MS = 150000;

const float COOL_DONE_C        = 45.0f;

const float SENSOR_CUTOFF_C    = 700.0f;
const float REAL_CUTOFF_C      = 540.0f;
const float OVERSHOOT_INHIBIT_C= 30.0f;
const float OVERSHOOT_FAULT_C  = 80.0f;
const uint32_t TC_READ_MS      = 230;
const uint32_t TC_FAIL_MS      = 1000;
const uint32_t CTRL_STALE_MS   = 600;
const uint32_t NO_RISE_WIN_MS  = 30000;
const float    NO_RISE_MIN_C   = 3.0f;
const float    NO_RISE_BELOW_C = 150.0f;
const float    HOT_FAN_ON_C    = 55.0f;
const float    HOT_FAN_OFF_C   = 48.0f;

// =====================================================================
//  Helpers
// =====================================================================
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  #define PWM_SETUP(pin, ch, freq, bits) ledcAttach(pin, freq, bits)
  #define PWM_WRITE(pin, ch, val)        ledcWrite(pin, val)
#else
  #define PWM_SETUP(pin, ch, freq, bits) do { ledcSetup(ch, freq, bits); ledcAttachPin(pin, ch); } while (0)
  #define PWM_WRITE(pin, ch, val)        ledcWrite(ch, val)
#endif
#define CH_HEATER 0
#define CH_FAN    1
#define CH_BL     2

static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline int   clampi(int v, int lo, int hi)       { return v < lo ? lo : (v > hi ? hi : v); }
static inline uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}

// =====================================================================
//  Shared data  (safetyTask  <->  loop)
// =====================================================================
enum Fault : uint8_t { F_NONE = 0, F_SENSOR, F_OVER_SENSOR, F_OVER_REAL, F_OVERSHOOT, F_NO_RISE };
static const char *faultName(uint8_t f) {
  switch (f) {
    case F_SENSOR:      return "SENSOR ERR";
    case F_OVER_SENSOR: return "OVER TEMP";
    case F_OVER_REAL:   return "OVER TEMP";
    case F_OVERSHOOT:   return "OVERSHOOT";
    case F_NO_RISE:     return "NO HEAT RISE";
    default:            return "";
  }
}

static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile float    g_raw = NAN, g_sensor = NAN, g_real = NAN;
static volatile bool     g_valid = false;
static volatile uint32_t g_seq = 0, g_sampleMs = 0;
static volatile float    g_reqHeater = 0, g_reqFan = 0;
static volatile uint32_t g_reqMs = 0;
static volatile float    g_outHeater = 0, g_outFan = 0;
static volatile uint8_t  g_fault = F_NONE;
static volatile bool     g_clearFault = false;
static volatile int      g_setpoint = 200;
static volatile int      g_offset = 0;
static volatile bool     g_calOn = true;
static volatile int      g_fanMinPct = 30;

struct SensorSnap { bool valid; float raw, sensor, real; uint32_t seq, ms; };
static SensorSnap getSensor() {
  SensorSnap s;
  portENTER_CRITICAL(&g_mux);
  s.valid = g_valid; s.raw = g_raw; s.sensor = g_sensor; s.real = g_real;
  s.seq = g_seq; s.ms = g_sampleMs;
  portEXIT_CRITICAL(&g_mux);
  return s;
}

// =====================================================================
//  Airflow calibration
// =====================================================================
const int16_t calFanPts[]  = {30, 60, 90};
const int16_t calSensPts[] = {100, 150, 200, 250, 300, 350, 400, 450, 500};
const int16_t calRealDefault[3][9] = {
  {81, 116, 156, 193, 235, 273, 315, 349, 383},
  {85, 119, 150, 189, 225, 260, 310, 343, 384},
  {85, 127, 160, 190, 229, 261, 300, 333, 367}};
int16_t calRealTbl[3][9] = {
  {81, 116, 156, 193, 235, 273, 315, 349, 383},
  {85, 119, 150, 189, 225, 260, 310, 343, 384},
  {85, 127, 160, 190, 229, 261, 300, 333, 367}};

static float lerpf(float x, float x0, float x1, float y0, float y1) {
  if (x1 == x0) return y0;
  return y0 + (y1 - y0) * ((x - x0) / (x1 - x0));
}
static float interpSeries(float x, const int16_t *xs, const int16_t *ys, uint8_t n) {
  if (x <= xs[0]) return lerpf(x, xs[0], xs[1], ys[0], ys[1]);
  for (uint8_t i = 1; i < n; i++)
    if (x <= xs[i]) return lerpf(x, xs[i - 1], xs[i], ys[i - 1], ys[i]);
  return lerpf(x, xs[n - 2], xs[n - 1], ys[n - 2], ys[n - 1]);
}
static float airflowCal(float sensorC, float fanPct) {
  uint8_t lo = 0, hi = 1;
  if (fanPct <= calFanPts[0]) { lo = 0; hi = 1; }
  else if (fanPct >= calFanPts[2]) { lo = 1; hi = 2; }
  else for (uint8_t i = 1; i < 3; i++) if (fanPct <= calFanPts[i]) { lo = i - 1; hi = i; break; }
  float a = interpSeries(sensorC, calSensPts, calRealTbl[lo], 9);
  float b = interpSeries(sensorC, calSensPts, calRealTbl[hi], 9);
  return lerpf(fanPct, calFanPts[lo], calFanPts[hi], a, b);
}

static int mapFanDisplayToActual(int disp) {
  int fm = g_fanMinPct;
  if (disp <= FAN_DISPLAY_MIN) return fm;
  if (disp >= FAN_MAX_PCT) return FAN_MAX_PCT;
  return fm + (disp - FAN_DISPLAY_MIN) * (FAN_MAX_PCT - fm) / (FAN_MAX_PCT - FAN_DISPLAY_MIN);
}

// =====================================================================
//  SAFETY TASK  (core 0) : sensor + heater/fan output owner
// =====================================================================
static bool tcRead(float &c) {
  digitalWrite(PIN_TC_CS, LOW);
  delayMicroseconds(10);
  uint16_t v = 0;
  for (int i = 15; i >= 0; i--) {
    digitalWrite(PIN_TC_SCK, LOW);
    delayMicroseconds(2);
    if (digitalRead(PIN_TC_SO)) v |= (1u << i);
    digitalWrite(PIN_TC_SCK, HIGH);
    delayMicroseconds(2);
  }
  digitalWrite(PIN_TC_CS, HIGH);
  digitalWrite(PIN_TC_SCK, LOW);
  if ((v & 0x8000) || (v & 0x0004)) return false;
  if ((v >> 3) == 0) return false;
  c = (v >> 3) * 0.25f;
  return true;
}

static void safetyLatch(uint8_t f) {
  if (g_fault == F_NONE) g_fault = f;
}

static void safetyTask(void *) {
  esp_task_wdt_add(NULL);
  uint32_t startMs = millis(), lastRead = 0, lastValidMs = startMs, lastHeaterOnMs = 0;
  bool forceFan = false, riseActive = false;
  float riseRef = 0; uint32_t riseMs = 0;
  int prevSet = g_setpoint; uint32_t setChgMs = 0;
  float prevFanOut = 0; uint32_t kickUntil = 0;

  for (;;) {
    uint32_t now = millis();
    esp_task_wdt_reset();

    if (now - lastRead >= TC_READ_MS) {
      lastRead = now;
      float c;
      if (tcRead(c)) {
        lastValidMs = now;
        float sensor = c + (g_calOn ? (float)g_offset : 0.0f);
        float real = g_calOn ? airflowCal(sensor, g_outFan) : c;
        portENTER_CRITICAL(&g_mux);
        g_raw = c; g_sensor = sensor; g_real = real; g_valid = true;
        g_sampleMs = now; g_seq++;
        portEXIT_CRITICAL(&g_mux);
      }
    }
    if (now - lastValidMs > TC_FAIL_MS) {
      portENTER_CRITICAL(&g_mux);
      g_valid = false; g_raw = g_sensor = g_real = NAN;
      portEXIT_CRITICAL(&g_mux);
    }

    SensorSnap s = getSensor();

    if (g_setpoint != prevSet) { prevSet = g_setpoint; setChgMs = now; }

    if (g_fault == F_NONE) {
      if (!s.valid) {
        if (now - startMs > TC_FAIL_MS + 500) safetyLatch(F_SENSOR);
      } else {
        if (s.sensor >= SENSOR_CUTOFF_C) safetyLatch(F_OVER_SENSOR);
        else if (s.real >= REAL_CUTOFF_C) safetyLatch(F_OVER_REAL);
        else if (s.real > g_setpoint + OVERSHOOT_FAULT_C && (now - lastHeaterOnMs) < 3000 &&
                 (now - setChgMs) > 5000)
          safetyLatch(F_OVERSHOOT);
        bool cond = (g_outHeater >= 60.0f) && (g_outFan > 0) && s.sensor < NO_RISE_BELOW_C &&
                    (g_setpoint - s.real) > 30.0f;
        if (cond) {
          if (!riseActive) { riseActive = true; riseRef = s.sensor; riseMs = now; }
          else if (now - riseMs >= NO_RISE_WIN_MS) {
            if (s.sensor - riseRef < NO_RISE_MIN_C) safetyLatch(F_NO_RISE);
            riseRef = s.sensor; riseMs = now;
          }
        } else riseActive = false;
      }
    } else if (g_clearFault) {
      g_clearFault = false;
      if (s.valid && s.raw <= COOL_DONE_C) { g_fault = F_NONE; riseActive = false; }
    }

    float heater = clampf(g_reqHeater, 0, PEAK_MAX_DUTY);
    float fan = clampf(g_reqFan, 0, 100);
    if (now - g_reqMs > CTRL_STALE_MS) heater = 0;
    if (g_fault != F_NONE || !s.valid) { heater = 0; fan = 100; }
    else if (s.real > g_setpoint + OVERSHOOT_INHIBIT_C) heater = 0;

    if (s.valid) {
      if (s.raw >= HOT_FAN_ON_C) forceFan = true;
      else if (s.raw <= HOT_FAN_OFF_C) forceFan = false;
    } else forceFan = true;
    if (forceFan && fan < 100) fan = (fan > 0) ? fan : 100;
    if (heater > 0 && fan < g_fanMinPct) fan = g_fanMinPct;

    g_outHeater = heater; g_outFan = fan;
    if (heater > 0) lastHeaterOnMs = now;

#if HEATER_DRIVE_PWM
    PWM_WRITE(PIN_HEATER, CH_HEATER, (uint32_t)(heater * 1023.0f / 100.0f + 0.5f));
#else
    digitalWrite(PIN_HEATER, (now % HEATER_WINDOW_MS) < (uint32_t)(heater * HEATER_WINDOW_MS / 100.0f));
#endif
    float fanDrive = fan;
    if (fan > 0.5f && prevFanOut < 0.5f && fan < FAN_KICK_BELOW) kickUntil = now + FAN_KICK_MS;
    if (fan > 0.5f && (int32_t)(kickUntil - now) > 0) fanDrive = 100.0f;
    prevFanOut = fan;
    PWM_WRITE(PIN_FAN, CH_FAN, (uint32_t)(fanDrive * 1023.0f / 100.0f + 0.5f));

    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// =====================================================================
//  Settings (NVS)
// =====================================================================
Preferences prefs;
int   setpointC = 200;
int   fanCmdPct = 50;
float Kp = 2.0f, Ki = 0.12f, Kd = 6.0f;
bool  settingsDirty = false;
uint32_t settingsDirtyMs = 0;

int      chSet[NUM_CH], chFan[NUM_CH];
int      curCh = 0;
int      autoOffMin = AUTO_OFF_DEFAULT_MIN;
bool     buzzMute = false;
uint32_t runMin = 0, runAccMs = 0;

// color palette for eyes / effects (editable in Settings)
#define PAL_N 8
static const uint16_t PAL[PAL_N] = {0xFFFF, 0x7EFF, 0x5FF1, 0xFF08, 0xFC63, 0xFBD7, 0xABDF, 0xFA28};
static const char *PAL_NAME[PAL_N] = {"White", "Ice", "Green", "Yellow", "Orange", "Pink", "Purple", "Red"};
int eyeColIdx = 0;   // default: white eyes
int fxColIdx  = 0;   // default: white mouth / nose / Zzz / marks

static void markDirty(uint32_t now) { settingsDirty = true; settingsDirtyMs = now; }
static void saveSettings() {
  prefs.putInt("set", setpointC);   prefs.putInt("fan", fanCmdPct);
  prefs.putInt("off", g_offset);    prefs.putInt("fmin", g_fanMinPct);
  prefs.putBool("cal", g_calOn);
  prefs.putFloat("kp", Kp); prefs.putFloat("ki", Ki); prefs.putFloat("kd", Kd);
  prefs.putBytes("tbl", calRealTbl, sizeof(calRealTbl));
  char k[8];
  for (int i = 0; i < NUM_CH; i++) {
    snprintf(k, sizeof k, "c%dt", i); prefs.putInt(k, chSet[i]);
    snprintf(k, sizeof k, "c%df", i); prefs.putInt(k, chFan[i]);
  }
  prefs.putInt("ch", curCh);
  prefs.putInt("aoff", autoOffMin);
  prefs.putBool("mute", buzzMute);
  prefs.putUInt("runm", runMin);
  prefs.putInt("eyec", eyeColIdx);
  prefs.putInt("fxc", fxColIdx);
  settingsDirty = false;
}
static void loadSettings() {
  prefs.begin("blower", false);
  setpointC = clampi(prefs.getInt("set", 200), SET_MIN_C, SET_MAX_C);
  fanCmdPct = clampi(prefs.getInt("fan", 50), FAN_MIN_PCT, FAN_MAX_PCT);
  g_offset = clampi(prefs.getInt("off", 0), -100, 100);
  g_fanMinPct = clampi(prefs.getInt("fmin", 30), 10, 100);
  g_calOn = prefs.getBool("cal", true);
  Kp = prefs.getFloat("kp", Kp); Ki = prefs.getFloat("ki", Ki); Kd = prefs.getFloat("kd", Kd);
  if (prefs.getBytesLength("tbl") == sizeof(calRealTbl)) {
    int16_t tmp[3][9];
    prefs.getBytes("tbl", tmp, sizeof(tmp));
    bool ok = true;
    for (int i = 0; i < 3; i++) for (int j = 0; j < 9; j++) if (tmp[i][j] < 0 || tmp[i][j] > 900) ok = false;
    if (ok) memcpy(calRealTbl, tmp, sizeof(tmp));
  }

  char k[8];
  for (int i = 0; i < NUM_CH; i++) {
    snprintf(k, sizeof k, "c%dt", i); chSet[i] = clampi(prefs.getInt(k, CH_DEF_SET[i]), SET_MIN_C, SET_MAX_C);
    snprintf(k, sizeof k, "c%df", i); chFan[i] = clampi(prefs.getInt(k, CH_DEF_FAN[i]), FAN_MIN_PCT, FAN_MAX_PCT);
  }
  if (!prefs.isKey("ch")) {
    chSet[0] = setpointC; chFan[0] = fanCmdPct; curCh = 0;
  } else curCh = clampi(prefs.getInt("ch", 0), 0, NUM_CH - 1);
  setpointC = chSet[curCh]; fanCmdPct = chFan[curCh];
  autoOffMin = clampi(prefs.getInt("aoff", AUTO_OFF_DEFAULT_MIN), 0, 120);
  buzzMute = prefs.getBool("mute", false);
  runMin = prefs.getUInt("runm", 0);
  eyeColIdx = clampi(prefs.getInt("eyec", 0), 0, PAL_N - 1);
  fxColIdx  = clampi(prefs.getInt("fxc", 0), 0, PAL_N - 1);
  g_setpoint = setpointC;
}

static void syncChannel() { chSet[curCh] = setpointC; chFan[curCh] = fanCmdPct; }

// =====================================================================
//  Rotary encoders (KY-040)
// =====================================================================
#define DIR_CW  0x10
#define DIR_CCW 0x20
enum { R_START, R_CW_FINAL, R_CW_BEGIN, R_CW_NEXT, R_CCW_BEGIN, R_CCW_FINAL, R_CCW_NEXT };
static const uint8_t DRAM_ATTR ttable[7][4] = {
  {R_START,    R_CW_BEGIN,  R_CCW_BEGIN, R_START},
  {R_CW_NEXT,  R_START,     R_CW_FINAL,  R_START | DIR_CW},
  {R_CW_NEXT,  R_CW_BEGIN,  R_START,     R_START},
  {R_CW_NEXT,  R_CW_BEGIN,  R_CW_FINAL,  R_START},
  {R_CCW_NEXT, R_START,     R_CCW_BEGIN, R_START},
  {R_CCW_NEXT, R_CCW_FINAL, R_START,     R_START | DIR_CCW},
  {R_CCW_NEXT, R_CCW_FINAL, R_CCW_BEGIN, R_START}};

struct Encoder {
  uint8_t pClk, pDt, pSw;
  bool invert;
  volatile uint8_t state;
  volatile int32_t delta;
  bool swStable, swLast;
  uint32_t swChangeMs, swPressMs;
  bool swPressedEvent;
  uint32_t lastDetentMs;
  bool swShortEvent;
};
static Encoder encT = {PIN_ENT_CLK, PIN_ENT_DT, PIN_ENT_SW, ENC_TEMP_INVERT, 0, 0, false, false, 0, 0, false, 0, false};
static Encoder encF = {PIN_ENF_CLK, PIN_ENF_DT, PIN_ENF_SW, ENC_FAN_INVERT, 0, 0, false, false, 0, 0, false, 0, false};

static void IRAM_ATTR encIsr(void *arg) {
  Encoder *e = (Encoder *)arg;
  uint8_t p = (digitalRead(e->pDt) << 1) | digitalRead(e->pClk);
  e->state = ttable[e->state & 0x0f][p];
  uint8_t d = e->state & 0x30;
  if (d == DIR_CW) e->delta = e->delta + 1;
  else if (d == DIR_CCW) e->delta = e->delta - 1;
}
static void encBegin(Encoder &e) {
  pinMode(e.pClk, INPUT_PULLUP); pinMode(e.pDt, INPUT_PULLUP); pinMode(e.pSw, INPUT_PULLUP);
  attachInterruptArg(digitalPinToInterrupt(e.pClk), encIsr, &e, CHANGE);
  attachInterruptArg(digitalPinToInterrupt(e.pDt), encIsr, &e, CHANGE);
}
static int32_t encTake(Encoder &e) {
  portENTER_CRITICAL(&g_mux);
  int32_t d = e.delta; e.delta = 0;
  portEXIT_CRITICAL(&g_mux);
  return e.invert ? -d : d;
}
static int encSteps(Encoder &e, int32_t d, uint32_t now, int maxMul) {
  if (d == 0) return 0;
  uint32_t gap = now - e.lastDetentMs;
  e.lastDetentMs = now;
  int mul = 1;
  if (gap < 45 || abs(d) >= 3) mul = 4; else if (gap < 100 || abs(d) >= 2) mul = 2;
  if (mul > maxMul) mul = maxMul;
  return d * mul;
}
static void encPollSwitch(Encoder &e, uint32_t now) {
  bool pressed = (digitalRead(e.pSw) == LOW);
  if (pressed != e.swLast) { e.swLast = pressed; e.swChangeMs = now; }
  if ((now - e.swChangeMs) > 30 && pressed != e.swStable) {
    e.swStable = pressed;
    if (pressed) { e.swPressMs = now; e.swPressedEvent = true; }
    else if (now - e.swPressMs < SHORT_PRESS_MS) e.swShortEvent = true;
  }
}

// =====================================================================
//  ON/OFF inputs  (Touch + Magnetic switch)
// =====================================================================
static bool touchLast = false, touchStable = false, reedLast = false, reedStable = false;
static uint32_t touchChg = 0, reedChg = 0, lastToggleMs = 0;
static bool toggleReq = false;
static int8_t reedReq = 0;
static uint32_t lastReedMs = 0;

static void pollOnOff(uint32_t now) {
  bool t = digitalRead(PIN_TOUCH) == HIGH;
  if (t != touchLast) { touchLast = t; touchChg = now; }
  if (now - touchChg > 40 && t != touchStable) {
    touchStable = t;
    if (t && now - lastToggleMs > 600) { toggleReq = true; lastToggleMs = now; }
  }
  bool r = digitalRead(PIN_REED) == LOW;
  if (r != reedLast) { reedLast = r; reedChg = now; }
  if (now - reedChg > 60 && r != reedStable) {
    reedStable = r;
#if REED_AUTO
    if (now - lastReedMs > 300) { reedReq = r ? -1 : 1; lastReedMs = now; }
#else
    if (now - lastToggleMs > 600) { toggleReq = true; lastToggleMs = now; }
#endif
  }
}

// =====================================================================
//  Buzzer
// =====================================================================
static const uint16_t BP_ON[]      = {70};
static const uint16_t BP_OFF[]     = {55, 70, 55};
static const uint16_t BP_REACHED[] = {300};
static const uint16_t BP_DENIED[]  = {40, 60, 40};
static const uint16_t BP_FAULT[]   = {220, 140, 220, 140, 220};
static const uint16_t BP_TICK[]    = {25};
static struct { const uint16_t *p; uint8_t n, i; uint32_t t; } beepS = {nullptr, 0, 0, 0};
#define BEEP(arr) beepStart(arr, sizeof(arr) / sizeof(arr[0]))
static void beepStart(const uint16_t *p, uint8_t n) {
  if (buzzMute && p != BP_FAULT) return;
  beepS.p = p; beepS.n = n; beepS.i = 0; beepS.t = millis();
  digitalWrite(PIN_BUZZER, HIGH);
}
static void beepUpdate(uint32_t now) {
  if (!beepS.p) return;
  if (now - beepS.t >= beepS.p[beepS.i]) {
    beepS.i++; beepS.t = now;
    if (beepS.i >= beepS.n) { digitalWrite(PIN_BUZZER, LOW); beepS.p = nullptr; }
    else digitalWrite(PIN_BUZZER, (beepS.i % 2) == 0);
  }
}

// =====================================================================
//  Heating controller  (loop / core 1)
// =====================================================================
enum Mode : uint8_t { M_SLEEP, M_HEAT, M_COOL, M_FAULT };
static Mode mode = M_COOL;
static bool bootDecided = false;
static bool peakActive = false, peakLocked = false, reachedArmed = true, faultAck = false;
static uint32_t peakRunMs = 0, coolOkSince = 0, wakeUntil = 0, reachedUntil = 0;
static uint32_t lastSeq = 0, lastSampleMs = 0, adjustUntil = 0;
static float lastDuty = 0, holdEst = 30.0f;
static uint32_t chToastUntil = 0;
static uint8_t  autoWarnSec = 0;
static uint32_t lastWarnBeepMs = 0;

struct Pid {
  float integ = 0, lastMeas = NAN, dFilt = 0;
  void reset() { integ = 0; lastMeas = NAN; dFilt = 0; }
  float step(float sp, float meas, float dt, bool integrate, float outMax) {
    float e = sp - meas, d = 0;
    if (!isnan(lastMeas) && dt > 0) {
      float raw = -(meas - lastMeas) / dt;
      dFilt += 0.3f * (raw - dFilt);
      d = dFilt;
    }
    lastMeas = meas;
    float p = Kp * e;
    float u = p + integ + Kd * d;
    if (integrate && !(u >= outMax && e > 0) && !(u <= 0 && e < 0)) {
      integ += Ki * e * dt;
      integ = clampf(integ, 0, outMax);
    }
    return clampf(p + integ + Kd * d, 0, outMax);
  }
} pid;

static void setCpu(uint32_t mhz) { if (getCpuFrequencyMhz() != mhz) setCpuFrequencyMhz(mhz); }

static uint32_t lastActivityMs = 0;
static uint8_t blLevel = 255;
static void setBacklight(uint8_t v) { blLevel = v; PWM_WRITE(PIN_TFT_BL, CH_BL, v); }
static void activity(uint32_t now) { lastActivityMs = now; }

static void applyChannel(int c, uint32_t now, bool toast) {
  curCh = clampi(c, 0, NUM_CH - 1);
  setpointC = chSet[curCh]; fanCmdPct = chFan[curCh];
  g_setpoint = setpointC;
  reachedArmed = true; peakLocked = false;
  markDirty(now); adjustUntil = now + 1300; activity(now);
  if (toast) { chToastUntil = now + 1500; BEEP(BP_TICK); }
}

static void startHeating(uint32_t now) {
  mode = M_HEAT;
  pid.reset(); peakActive = false; peakLocked = false; peakRunMs = 0;
  reachedArmed = true; lastDuty = 0;
  wakeUntil = now + 1200; reachedUntil = 0;
  lastSampleMs = 0;
  setCpu(240); activity(now);
  BEEP(BP_ON);
}
static void startCooling(uint32_t now) {
  mode = M_COOL; coolOkSince = 0; lastDuty = 0; peakActive = false;
  activity(now);
  prefs.putUInt("runm", runMin);
  BEEP(BP_OFF);
}

static void controlUpdate(uint32_t now) {
  SensorSnap s = getSensor();
  uint8_t fault = g_fault;

  if (!bootDecided) {
    if (s.valid) { bootDecided = true; mode = (s.raw > COOL_DONE_C) ? M_COOL : M_SLEEP; }
    else if (now > 3000) { bootDecided = true; mode = M_COOL; }
    toggleReq = false; reedReq = 0;
  }

  if (fault && mode != M_FAULT) {
    mode = M_FAULT; faultAck = false; peakActive = false; lastDuty = 0;
    setCpu(240); activity(now); BEEP(BP_FAULT);
  }

  if (toggleReq || reedReq) {
    const bool tq = toggleReq; const int8_t rq = reedReq;
    toggleReq = false; reedReq = 0;
    activity(now);
    if (mode == M_FAULT) { faultAck = true; BEEP(BP_DENIED); }
    else if (bootDecided) {
      const bool wantOn = tq ? (mode != M_HEAT) : (rq > 0);
      if (wantOn && mode != M_HEAT) startHeating(now);
      else if (!wantOn && mode == M_HEAT) startCooling(now);
    }
  }

  autoWarnSec = 0;
  if (mode == M_HEAT && autoOffMin > 0) {
    uint32_t lim = (uint32_t)autoOffMin * 60000UL, idle = now - lastActivityMs;
    if (idle >= lim) startCooling(now);
    else if (lim - idle <= AUTO_OFF_WARN_MS) {
      autoWarnSec = (uint8_t)((lim - idle) / 1000 + 1);
      if (now - lastWarnBeepMs >= 5000) { lastWarnBeepMs = now; BEEP(BP_DENIED); }
    }
  }

  float reqH = 0, reqF = 0;
  switch (mode) {
    case M_SLEEP:
      reqF = 0;
      break;
    case M_COOL:
      reqF = 100;
      if (s.valid && s.raw <= COOL_DONE_C) {
        if (!coolOkSince) coolOkSince = now;
        else if (now - coolOkSince >= 2000) { mode = M_SLEEP; activity(now); }
      } else coolOkSince = 0;
      break;
    case M_FAULT:
      reqF = 100;
      if (!fault) { mode = M_COOL; coolOkSince = 0; }
      else if (faultAck && s.valid && s.raw <= COOL_DONE_C) g_clearFault = true;
      break;
    case M_HEAT: {
      reqF = mapFanDisplayToActual(fanCmdPct);
      if (s.valid && s.seq != lastSeq) {
        float dt = clampf((lastSampleMs ? (s.ms - lastSampleMs) : 230) / 1000.0f, 0.05f, 1.0f);
        lastSeq = s.seq; lastSampleMs = s.ms;
        float err = setpointC - s.real;

        if (!peakActive && !peakLocked && err > PEAK_ENTER_ERR_C) peakActive = true;
        if (peakActive) {
          peakRunMs += (uint32_t)(dt * 1000);
          if (peakRunMs > PEAK_MAX_RUN_MS) { peakActive = false; peakLocked = true; }
        }
        if (err <= PEAK_EXIT_ERR_C) {
          if (peakActive) {
            pid.integ = clampf(holdEst - Kp * err, 0, NORMAL_MAX_DUTY);
          }
          peakActive = false; peakLocked = false; peakRunMs = 0;
        }

        if (peakActive) {
          float pd = pid.step(setpointC, s.real, dt, false, PEAK_MAX_DUTY);
          float taper = PEAK_MAX_DUTY * clampf(err / PEAK_TAPER_C, 0, 1);
          lastDuty = clampf(max(pd, taper), 0, PEAK_MAX_DUTY);
        } else {
          lastDuty = pid.step(setpointC, s.real, dt, fabsf(err) < 25.0f, NORMAL_MAX_DUTY);
          if (fabsf(err) < 4.0f) holdEst += 0.02f * (lastDuty - holdEst);
        }
        if (err < -2.0f) lastDuty = 0;

        if (reachedArmed && err <= 2.0f) {
          reachedArmed = false; reachedUntil = now + 2500; BEEP(BP_REACHED);
        } else if (!reachedArmed && err > 15.0f) reachedArmed = true;
      }
      reqH = s.valid ? lastDuty : 0;
      break;
    }
  }
  g_reqHeater = reqH; g_reqFan = reqF; g_reqMs = now;
}

static void runtimeTick(uint32_t now) {
  static uint32_t last = 0;
  if (mode == M_HEAT && g_outHeater > 0) { if (last) runAccMs += now - last; last = now; }
  else last = 0;
  if (runAccMs >= 60000) {
    runAccMs -= 60000; runMin++;
    if (runMin % 10 == 0) prefs.putUInt("runm", runMin);
  }
}

// =====================================================================
//  DISPLAY  (160x128 landscape canvas, flicker-free)
// =====================================================================
#define SCR_W 160
#define SCR_H 128

Adafruit_ST7735 tft(PIN_TFT_CS, PIN_TFT_DC, PIN_TFT_RST);
GFXcanvas16 *cv = nullptr;
static const uint16_t WHITE = 0xFFFF;
static uint16_t eyeC = 0xFFFF, fxC = 0xFFFF;   // current eye / effect colors

// ---------------------------------------------------------------------
//  Text helpers
// ---------------------------------------------------------------------
static void textAt(const char *s, int x, int y, uint16_t col, uint8_t size = 1) {
  cv->setFont(NULL); cv->setTextSize(size); cv->setTextColor(col); cv->setCursor(x, y); cv->print(s);
}
static void textCenter(const char *s, int cx, int y, uint16_t col, uint8_t size = 1) {
  int16_t x1, y1; uint16_t w, h;
  cv->setFont(NULL); cv->setTextSize(size);
  cv->getTextBounds(s, 0, 0, &x1, &y1, &w, &h);
  cv->setTextColor(col); cv->setCursor(cx - w / 2 - x1, y); cv->print(s);
}

static uint16_t chColor(int i) {
  switch (i) {
    case 0:  return rgb565(80, 200, 255);
    case 1:  return rgb565(110, 230, 120);
    case 2:  return rgb565(255, 200, 60);
    default: return rgb565(255, 110, 90);
  }
}

// ---------------------------------------------------------------------
//  NORMAL UI (used whenever the machine is not sleeping)
// ---------------------------------------------------------------------
static void drawBar(int x, int y, int w, int h, float frac, uint16_t fill, uint16_t track) {
  cv->fillRoundRect(x, y, w, h, h / 2, track);
  int f = (int)(w * clampf(frac, 0, 1));
  if (f >= h) cv->fillRoundRect(x, y, f, h, h / 2, fill);
  else if (f > 1) cv->fillRoundRect(x, y, h, h, h / 2, fill);
}

// big value: 3 digits of size-3 font + small unit (bold look by double printing)
static void bigValue(int cx, int ytop, const char *num, const char *unit, bool deg, uint16_t col) {
  int tw = (int)strlen(num) * 18, uw = (int)strlen(unit) * 12, ex = deg ? 5 : 0;
  int x = cx - (tw + 2 + ex + uw) / 2;
  cv->setFont(NULL); cv->setTextColor(col);
  cv->setTextSize(3);
  cv->setCursor(x, ytop);     cv->print(num);
  cv->setCursor(x + 1, ytop); cv->print(num);
  int ux = x + tw + 2;
  cv->setTextSize(2);
  if (deg) { cv->drawCircle(ux + 2, ytop + 3, 2, col); ux += 5; }
  int uy = deg ? ytop : ytop + 8;
  cv->setCursor(ux, uy);     cv->print(unit);
  cv->setCursor(ux + 1, uy); cv->print(unit);
}

static void drawFanBig(int cx, int cy, int r, bool spin, uint32_t now, uint16_t col) {
  float a = spin ? now * 0.012f : 0.0f;
  for (int i = 0; i < 3; i++) {
    float t = a + i * 2.0944f;
    int bx = cx + (int)(r * 0.55f * cosf(t)), by = cy + (int)(r * 0.55f * sinf(t));
    cv->fillCircle(bx, by, (int)(r * 0.42f), col);
    int tx = cx + (int)(r * 0.95f * cosf(t + 0.35f)), ty = cy + (int)(r * 0.95f * sinf(t + 0.35f));
    cv->fillCircle(tx, ty, (int)(r * 0.22f), col);
  }
}

static void drawThermo(int cx, float frac) {
  uint16_t line = rgb565(225, 232, 255), red = rgb565(255, 60, 70);
  cv->fillRoundRect(cx - 5, 5, 10, 29, 5, line);
  cv->fillRoundRect(cx - 3, 7, 6, 25, 3, rgb565(9, 15, 34));
  int fh = 4 + (int)(21 * clampf(frac, 0, 1));
  cv->fillRoundRect(cx - 2, 31 - fh + 2, 4, fh, 2, red);
  cv->fillCircle(cx, 36, 7, line);
  cv->fillCircle(cx, 36, 5, red);
  for (int i = 0; i < 4; i++) cv->drawFastHLine(cx + 9, 9 + i * 5, (i & 1) ? 3 : 5, red);
}

static void drawWaves(int x, int y, uint16_t col, bool anim, uint32_t now) {
  float ph = anim ? now * 0.008f : 0.0f;
  for (int i = 0; i < 3; i++) {
    int px = 0, py = 0;
    for (int yy = 0; yy <= 18; yy += 2) {
      int xx = x + 3 + i * 7 + (int)(2.6f * sinf(yy * 0.55f + ph + i * 0.8f));
      if (yy) { cv->drawLine(px, py, xx, y + yy, col); cv->drawLine(px + 1, py, xx + 1, y + yy, col); }
      px = xx; py = y + yy;
    }
  }
}

static void drawStatus(const char *txt, uint16_t col, bool anim, uint32_t now) {
  int16_t x1, y1; uint16_t tw, th;
  cv->setFont(&FreeSansBold9pt7b);
  cv->getTextBounds(txt, 0, 0, &x1, &y1, &tw, &th);
  bool icon = tw < 118;
  int x = (SCR_W - (int)tw - (icon ? 30 : 0)) / 2;
  if (icon) { cv->setFont(NULL); drawWaves(x, 101, col, anim, now); cv->setFont(&FreeSansBold9pt7b); x += 30; }
  cv->setTextColor(col); cv->setCursor(x - x1, 118); cv->print(txt);
  cv->setFont(NULL);
}

static void drawMainUI(const SensorSnap &s, uint32_t now) {
  char b[24];
  uint16_t panel = rgb565(9, 15, 34), edge = rgb565(22, 40, 85);
  cv->fillScreen(rgb565(2, 5, 12));
  cv->fillRoundRect(2, 2, 76, 91, 6, panel);   cv->drawRoundRect(2, 2, 76, 91, 6, edge);
  cv->fillRoundRect(82, 2, 76, 91, 6, panel);  cv->drawRoundRect(82, 2, 76, 91, 6, edge);
  cv->drawFastVLine(79, 12, 72, rgb565(14, 55, 105));
  cv->drawFastVLine(80, 6, 83, rgb565(40, 150, 235));
  cv->drawFastVLine(81, 12, 72, rgb565(14, 55, 105));
  cv->drawFastHLine(6, 96, 148, rgb565(40, 110, 200));

  // ---- left: fan ----
  bool adjusting = now < adjustUntil;
  cv->fillRoundRect(27, 6, 26, 26, 6, rgb565(35, 120, 255));
  drawFanBig(40, 19, 10, g_outFan > 1, now, WHITE);
  snprintf(b, sizeof b, "%d", fanCmdPct);
  bigValue(40, 40, b, "%", false, WHITE);
  drawBar(8, 76, 64, 10, fanCmdPct / 100.0f, rgb565(50, 150, 255), rgb565(20, 45, 120));

  // ---- right: temperature ----
  int live = s.valid ? (int)lroundf(s.real) : 0;
  float tf = s.valid ? clampf((s.real - 20.0f) / (float)(SET_MAX_C - 20), 0, 1) : 0;
  drawThermo(120, tf);
  snprintf(b, sizeof b, "CH%d", curCh + 1);
  cv->fillRoundRect(134, 5, 22, 11, 3, chColor(curCh));
  textCenter(b, 145, 7, 0x0000);
  if (adjusting || !s.valid) snprintf(b, sizeof b, "%d", setpointC);
  else snprintf(b, sizeof b, "%d", live);
  bigValue(120, 40, b, "C", true, s.valid ? WHITE : rgb565(255, 70, 70));
  if (s.valid) {
    if (adjusting) snprintf(b, sizeof b, "NOW %dC", live); else snprintf(b, sizeof b, "SET %dC", setpointC);
    textCenter(b, 120, 66, rgb565(150, 165, 200));
  }
  float frac = (s.valid && setpointC > 0) ? clampf(s.real / (float)setpointC, 0, 1) : 0;
  drawBar(86, 76, 68, 10, frac, rgb565(255, 55, 50), rgb565(75, 35, 130));

  // ---- bottom: status ----
  const char *txt = ""; uint16_t col = rgb565(40, 230, 70); bool anim = false;
  static char stBuf[20];
  if (mode == M_FAULT) { txt = faultName(g_fault); col = rgb565(255, 70, 70); anim = true; }
  else if (autoWarnSec) {
    snprintf(stBuf, sizeof stBuf, "Auto-off in %ds", autoWarnSec); txt = stBuf;
    col = ((now / 500) & 1) ? rgb565(255, 200, 60) : WHITE;
  }
  else if (now < chToastUntil) { snprintf(stBuf, sizeof stBuf, "Channel %d", curCh + 1); txt = stBuf; col = chColor(curCh); }
  else if (mode == M_COOL) { txt = "Cooling"; col = rgb565(90, 180, 255); }
  else if (mode == M_SLEEP) { txt = "Standby"; col = rgb565(170, 150, 255); }
  else if (!s.valid) { txt = "Sensor Error"; col = rgb565(255, 70, 70); }
  else if (now < wakeUntil) { txt = "Starting..."; col = WHITE; anim = true; }
  else if (now < reachedUntil || fabsf(setpointC - s.real) <= 5.0f) { txt = "Hot Air Ready"; col = rgb565(40, 230, 70); anim = true; }
  else if (peakActive) { txt = "Peak Power"; col = rgb565(255, 130, 30); anim = true; }
  else { txt = "Heating..."; col = rgb565(255, 160, 40); anim = true; }
  drawStatus(txt, col, anim, now);
}

// ---------------------------------------------------------------------
//  SETTINGS MENU
// ---------------------------------------------------------------------
static bool calUi = false;
static int  calSel = 0;     // 0 Offset,1 Fan min,2 Airflow,3 Auto-off,4 Buzzer,5 Eye color,6 FX color
#define CAL_ITEMS 7

static void drawSettings(const SensorSnap &s) {
  cv->fillScreen(0x0000);
  textCenter("SETTINGS", 80, 2, rgb565(255, 210, 60));
  cv->drawFastHLine(0, 12, SCR_W, 0x39E7);
  char l[CAL_ITEMS][26];
  snprintf(l[0], 26, "Offset     %+d C", (int)g_offset);
  snprintf(l[1], 26, "Fan min    %d %%", (int)g_fanMinPct);
  snprintf(l[2], 26, "Airflow cal  %s", g_calOn ? "ON" : "OFF");
  if (autoOffMin) snprintf(l[3], 26, "Auto-off   %d min", autoOffMin);
  else snprintf(l[3], 26, "Auto-off   OFF");
  snprintf(l[4], 26, "Buzzer     %s", buzzMute ? "MUTE" : "ON");
  snprintf(l[5], 26, "Eye color  %s", PAL_NAME[eyeColIdx]);
  snprintf(l[6], 26, "FX color   %s", PAL_NAME[fxColIdx]);
  for (int i = 0; i < CAL_ITEMS; i++) {
    int y = 17 + i * 12;
    if (i == calSel) cv->fillRect(0, y - 2, SCR_W, 12, rgb565(40, 50, 90));
    textAt(l[i], 6, y, i == calSel ? WHITE : rgb565(170, 175, 200));
    if (i == 5) cv->fillRoundRect(142, y - 1, 14, 9, 2, PAL[eyeColIdx]);
    if (i == 6) cv->fillRoundRect(142, y - 1, 14, 9, 2, PAL[fxColIdx]);
  }
  textCenter("FAN btn: next   TEMP btn: save", 80, 104, rgb565(120, 125, 150));
  char r[32];
  snprintf(r, sizeof r, "Raw %.1fC   Use %lu.%luh", isnan(s.raw) ? 0.0f : s.raw,
           (unsigned long)(runMin / 60), (unsigned long)((runMin % 60) / 6));
  textCenter(r, 80, 116, rgb565(120, 200, 255));
}

// ---------------------------------------------------------------------
//  SLEEP SCREEN: black background + robot eyes (only used in SLEEP)
// ---------------------------------------------------------------------
enum Mood : uint8_t {
  MOOD_SLEEP, MOOD_SLEEPY, MOOD_DEEP, MOOD_DREAM, MOOD_YAWN,
  MOOD_OPEN, MOOD_CURIOUS, MOOD_SURPRISE, MOOD_HAPPY, MOOD_CUTE,
  MOOD_LOOK, MOOD_THINK, MOOD_RELAX, MOOD_SNIFF,
  MOOD_COUNT };

// asym: -1..1, height difference between the left and right eye
struct EyeP { float w, h, r, lidFlat, lidSlope, lidBot, happy, asym; };

// order must match enum Mood
static const EyeP MD[MOOD_COUNT] = {
  /* SLEEP    */ {40,  5, 2.5f, 0,    0,     0, 0,    0},
  /* SLEEPY   */ {40, 30, 11,   0.45f,0,     0, 0,    0},
  /* DEEP     */ {40,  3, 1.5f, 0,    0,     0, 0,    0},
  /* DREAM    */ {40,  6, 3,    0,    0,     0, 0,    0},
  /* YAWN     */ {40,  5, 2.5f, 0,    0,     0, 0,    0},
  /* OPEN     */ {40, 46, 14,   0,    0,     0, 0,    0},
  /* CURIOUS  */ {40, 50, 15,   0,    0,     0, 0,    0.8f},
  /* SURPRISE */ {34, 62, 17,   0,    0,     0, 0,    0},
  /* HAPPY    */ {40, 38, 14,   0,    0,     0, 0.85f,0},
  /* CUTE     */ {40, 42, 15,   0,    0,     0, 0.90f,0},
  /* LOOK     */ {40, 48, 14,   0,    0,     0, 0,    0},
  /* THINK    */ {40, 36, 13,   0.20f,0.20f, 0, 0,   -0.6f},
  /* RELAX    */ {40, 30, 14,   0.10f,0,     0, 0.55f,0},
  /* SNIFF    */ {40, 44, 14,   0,    0,     0, 0,    0}
};

struct Eyes {
  EyeP cur{40, 5, 2.5f, 0, 0, 0, 0, 0}, tgt{40, 5, 2.5f, 0, 0, 0, 0, 0};
  float lookX = 0, lookY = 0, tLookX = 0, tLookY = 0, blink = 0, bob = 0;
  uint32_t nextBlink = 1500, blinkEnd = 0, nextLook = 800, nextDouble = 0;
  bool blinking = false;
  Mood mood = MOOD_SLEEP;
} eyes;

static inline void approach(float &c, float t, float k) { c += (t - c) * k; }

static void eyesUpdate(float dt, uint32_t now, Mood m) {
  eyes.mood = m;
  eyes.tgt = MD[m];

  float tau = 0.085f;
  if (m == MOOD_SLEEP || m == MOOD_DEEP || m == MOOD_DREAM || m == MOOD_YAWN) tau = 0.22f;
  else if (m == MOOD_SLEEPY) tau = 0.20f;
  else if (m == MOOD_SURPRISE) tau = 0.05f;
  float k = 1.0f - expf(-dt / tau);
  approach(eyes.cur.w, eyes.tgt.w, k);   approach(eyes.cur.h, eyes.tgt.h, k);
  approach(eyes.cur.r, eyes.tgt.r, k);   approach(eyes.cur.lidFlat, eyes.tgt.lidFlat, k);
  approach(eyes.cur.lidSlope, eyes.tgt.lidSlope, k);
  approach(eyes.cur.lidBot, eyes.tgt.lidBot, k);
  approach(eyes.cur.happy, eyes.tgt.happy, k);
  approach(eyes.cur.asym, eyes.tgt.asym, k);

  // ---- looking around ----
  bool still = (m == MOOD_SLEEP || m == MOOD_DEEP || m == MOOD_YAWN);
  float klTau = 0.07f;
  if (still) { eyes.tLookX = 0; eyes.tLookY = 0; }
  else if (m == MOOD_DREAM) {
    klTau = 0.06f;
    if (now >= eyes.nextLook) {
      eyes.tLookX = random(-70, 71) / 100.0f; eyes.tLookY = random(-40, 41) / 100.0f;
      eyes.nextLook = now + 220 + random(0, 900);
    }
  }
  else if (m == MOOD_SLEEPY) { klTau = 0.2f; eyes.tLookX = 0; eyes.tLookY = 0.6f; }
  else if (m == MOOD_LOOK)   { eyes.tLookX = ((now / 1100) & 1) ? 1.0f : -1.0f; eyes.tLookY = 0; }
  else if (m == MOOD_THINK)  { eyes.tLookX = ((now / 2400) & 1) ? -0.8f : 0.8f; eyes.tLookY = -0.8f; }
  else if (m == MOOD_SNIFF)  { eyes.tLookX = 0.25f * sinf(now * 0.012f); eyes.tLookY = 0.3f; }
  else if (now >= eyes.nextLook) {
    eyes.tLookX = random(-100, 101) / 100.0f; eyes.tLookY = random(-70, 71) / 100.0f;
    uint32_t span = 1700;
    eyes.nextLook = now + span + random(0, span);
  }
  float kl = 1.0f - expf(-dt / klTau);
  approach(eyes.lookX, eyes.tLookX, kl);
  approach(eyes.lookY, eyes.tLookY, kl);

  // ---- blinking ----
  bool noBlink = still || (m == MOOD_DREAM);
  if (noBlink) { eyes.blink = 0; eyes.blinking = false; }
  else {
    bool slow = (m == MOOD_SLEEPY);
    if (!eyes.blinking && now >= eyes.nextBlink) {
      eyes.blinking = true; eyes.blinkEnd = now + (slow ? 230 : 110);
      eyes.nextBlink = now + (slow ? 1400 + random(0, 1800) : 2200 + random(0, 3500));
      if (!slow && random(0, 4) == 0) eyes.nextDouble = now + 260;
    }
    if (eyes.nextDouble && now >= eyes.nextDouble) { eyes.blinking = true; eyes.blinkEnd = now + 110; eyes.nextDouble = 0; }
    if (eyes.blinking && now >= eyes.blinkEnd) eyes.blinking = false;
    float tc = slow ? (eyes.blinking ? 0.07f : 0.10f) : (eyes.blinking ? 0.025f : 0.045f);
    approach(eyes.blink, eyes.blinking ? 1.0f : 0.0f, 1.0f - expf(-dt / tc));
  }

  // ---- breathing / bobbing ----
  float sp = 0.004f, amp = 1.0f;
  switch (m) {
    case MOOD_SLEEP:  sp = 0.0016f; amp = 1.6f; break;
    case MOOD_DEEP:   sp = 0.0012f; amp = 2.0f; break;
    case MOOD_SLEEPY: sp = 0.0022f; amp = 2.4f; break;
    case MOOD_DREAM:  sp = 0.0018f; amp = 1.4f; break;
    case MOOD_YAWN:   sp = 0.0015f; amp = 1.5f; break;
    case MOOD_CUTE:   sp = 0.008f;  amp = 1.6f; break;
    case MOOD_HAPPY:  sp = 0.006f;  amp = 1.3f; break;
    default: break;
  }
  eyes.bob = sinf(now * sp * 6.2832f) * amp;
}

static void fillSpan(float x0, float x1, int y) {
  int a = (int)lroundf(x0), b = (int)lroundf(x1);
  if (b > a) cv->drawFastHLine(a, y, b - a, eyeC);
}

// Draws one eye row by row. hm = height multiplier of this eye (asym).
static void drawEye(float cx, float cy, float u /* +1 left eye, -1 right eye */, float hm) {
  const EyeP &p = eyes.cur;
  float effH = max(3.0f, p.h * hm * (1.0f - eyes.blink * 0.92f));
  float w = p.w, r = min(p.r, min(effH * 0.5f, w * 0.5f));
  float top = cy - effH * 0.5f, bottom = top + effH;
  float left = cx - w * 0.5f;

  float B = effH * p.lidSlope * u / (w * 0.5f);
  float A = top + effH * p.lidFlat - B * cx;
  float R = w * 0.62f;
  float ccy = bottom + R - p.happy * effH * 0.62f;

  for (int y = (int)floorf(top); y <= (int)ceilf(bottom); y++) {
    float yc = y + 0.5f;
    if (yc < top || yc > bottom) continue;
    float dT = yc - top, dB = bottom - yc, inset = 0;
    if (dT < r)      { float q = r - dT; inset = r - sqrtf(max(0.0f, r * r - q * q)); }
    else if (dB < r) { float q = r - dB; inset = r - sqrtf(max(0.0f, r * r - q * q)); }
    float x0 = left + inset, x1 = left + w - inset;

    if (p.lidFlat > 0.001f || fabsf(p.lidSlope) > 0.001f) {
      if (fabsf(B) < 1e-4f) { if (A > yc) continue; }
      else {
        float xb = (yc - A) / B;
        if (B > 0) x1 = min(x1, xb); else x0 = max(x0, xb);
      }
    }
    if (p.lidBot > 0.001f && yc > bottom - effH * p.lidBot) continue;

    if (p.happy > 0.01f) {
      float dy = yc - ccy;
      if (fabsf(dy) < R) {
        float hw = sqrtf(R * R - dy * dy);
        fillSpan(x0, min(x1, cx - hw), y);
        fillSpan(max(x0, cx + hw), x1, y);
        continue;
      }
    }
    fillSpan(x0, x1, y);
  }
  // small glint on open eyes
  if (p.lidFlat < 0.05f && p.happy < 0.2f && effH > 22 && eyes.blink < 0.3f) {
    int gr = effH > 40 ? 3 : 2;
    uint16_t gc = (eyeC == WHITE) ? rgb565(170, 205, 255) : WHITE;
    cv->fillCircle((int)(cx + w * 0.16f), (int)(top + effH * 0.30f), gr, gc);
  }
}

// ---- small drawing helpers for mouths / decorations ----
static void drawFanIcon(int cx, int cy, bool spin, uint32_t now, uint16_t col) {
  float a = spin ? now * 0.012f : 0.0f;
  for (int i = 0; i < 3; i++) {
    float t = a + i * 2.0944f;
    cv->drawLine(cx, cy, cx + (int)(5 * cosf(t)), cy + (int)(5 * sinf(t)), col);
    cv->drawLine(cx + (int)(5 * cosf(t)), cy + (int)(5 * sinf(t)),
                 cx + (int)(4 * cosf(t + 0.8f)), cy + (int)(4 * sinf(t + 0.8f)), col);
  }
  cv->fillCircle(cx, cy, 1, col);
}
static void smile(int cx, int my, int hw, float depth, uint16_t col) {
  int px = cx - hw, py = my;
  for (int x = -hw; x <= hw; x++) {
    int y = my - 2 + (int)(depth * (1.0f - (float)(x * x) / (float)(hw * hw)));
    if (x > -hw) cv->drawLine(px, py, cx + x, y, col);
    px = cx + x; py = y;
  }
}
static void sparkle(int x, int y, int s, uint16_t c) {
  cv->drawFastHLine(x - s, y, 2 * s + 1, c); cv->drawFastVLine(x, y - s, 2 * s + 1, c);
}
static void heart(int x, int y, int r, uint16_t c) {
  cv->fillCircle(x - r, y, r, c); cv->fillCircle(x + r, y, r, c);
  cv->fillTriangle(x - 2 * r, y + 1, x + 2 * r, y + 1, x, y + 3 * r, c);
}
static void zzz(uint32_t now, int n, float period) {
  for (int k = 0; k < n; k++) {
    float ph = fmodf(now / 1000.0f + k * (period / 3.0f), period) / period;
    int x = 112 + k * 10 + (int)(3 * sinf(ph * 9));
    int y = 90 - (int)(ph * 70);
    cv->drawChar(x, y, 'Z', fxC, fxC, 1 + (k > 1));
  }
}

static void drawMouth(Mood m, uint32_t now) {
  int cx = 80, my = 96;
  switch (m) {
    case MOOD_HAPPY:    smile(cx, my, 9, 5.0f, fxC); break;
    case MOOD_RELAX:    smile(cx, my, 8, 2.5f, fxC); break;
    case MOOD_SURPRISE: cv->drawCircle(cx, my + 1, 4, fxC); cv->drawCircle(cx, my + 1, 3, fxC); break;
    case MOOD_CUTE: {                                   // cat-style "w" mouth
      cv->drawLine(cx - 6, my - 1, cx - 3, my + 2, fxC); cv->drawLine(cx - 3, my + 2, cx, my - 1, fxC);
      cv->drawLine(cx, my - 1, cx + 3, my + 2, fxC);     cv->drawLine(cx + 3, my + 2, cx + 6, my - 1, fxC);
      break;
    }
    case MOOD_YAWN: {
      float ph = 0.5f + 0.5f * sinf(now * 0.004f);
      int rr = 2 + (int)(6 * ph);
      cv->fillCircle(cx, my + 2, rr, fxC);
      if (rr > 3) cv->fillCircle(cx, my + 2, rr - 2, 0x0000);
      break;
    }
    case MOOD_SNIFF: {                                  // little nose twitching
      int tw = (int)(1.5f * sinf(now * 0.03f));
      cv->fillRoundRect(cx - 4 + tw, my - 3, 8, 6, 3, fxC);
      break;
    }
    default: break;                                     // no mouth in normal sleep animations
  }
}

static void drawDecor(Mood m, uint32_t now) {
  switch (m) {
    case MOOD_SLEEP:  zzz(now, 3, 2.25f); break;
    case MOOD_DEEP:   zzz(now, 3, 3.2f);  break;
    case MOOD_SLEEPY: zzz(now, 1, 3.0f);  break;
    case MOOD_DREAM: {
      uint16_t c = rgb565(210, 215, 255);
      cv->fillCircle(112, 84, 1, c); cv->fillCircle(118, 74, 2, c); cv->fillCircle(125, 62, 3, c);
      cv->drawCircle(136, 36, 14, c);
      int kind = (now / 1600) % 3;                     // dream content: heart -> star -> fan
      if (kind == 0) heart(136, 33, 3, rgb565(255, 120, 160));
      else if (kind == 1) sparkle(136, 36, 5, rgb565(255, 230, 90));
      else drawFanIcon(136, 36, true, now, rgb565(120, 200, 255));
      break;
    }
    case MOOD_HAPPY: {
      static const int8_t sx[4] = {16, 144, 30, 130}, sy[4] = {20, 22, 46, 44};
      for (int i = 0; i < 4; i++) {
        if (((now / 160) + i) % 3 == 0) continue;
        sparkle(sx[i], sy[i], 3, rgb565(255, 230, 90));
      }
      break;
    }
    case MOOD_SURPRISE:
      cv->fillRoundRect(134, 8, 5, 11, 2, fxC); cv->fillRoundRect(134, 21, 5, 5, 2, fxC);
      cv->drawLine(16, 10, 24, 16, fxC); cv->drawLine(10, 22, 20, 24, fxC);
      break;
    case MOOD_THINK:
      for (int i = 0; i < 3; i++) cv->fillCircle(112 + i * 9, 12, ((now / 250) % 3 == (uint32_t)i) ? 3 : 2, fxC);
      break;
    case MOOD_CURIOUS:
      cv->drawChar(134, 8 + (((now / 200) & 1) ? 1 : 0), '?', fxC, fxC, 2);
      break;
    case MOOD_RELAX:
      if ((now / 700) & 1) sparkle(134, 14, 3, fxC);
      break;
    case MOOD_CUTE: {
      cv->fillRoundRect(22, 82, 15, 7, 3, rgb565(255, 90, 140));
      cv->fillRoundRect(123, 82, 15, 7, 3, rgb565(255, 90, 140));
      static const int8_t hx[3] = {136, 24, 128};
      for (int i = 0; i < 3; i++) {
        float ph = fmodf(now / 1000.0f + i * 0.6f, 1.8f) / 1.8f;
        heart(hx[i], 110 - (int)(ph * 80), 2 + (i == 0), rgb565(255, 235, 245));
      }
      break;
    }
    default: break;
  }
}

// ---- scene director: random Sleep animation sequences ----
struct Phase { uint8_t m; uint16_t ms; };
struct Scene { const Phase *p; uint8_t n; };
#define SCN(a) {a, (uint8_t)(sizeof(a) / sizeof(a[0]))}

static const Phase SL0[]  = {{MOOD_SLEEPY,1400},{MOOD_SLEEP,1000},{MOOD_DEEP,6500}};                // slowly falling asleep
static const Phase SL1[]  = {{MOOD_SLEEP,2500},{MOOD_SLEEPY,600},{MOOD_SLEEP,2200}};                // light sleep
static const Phase SL2[]  = {{MOOD_SLEEP,900},{MOOD_DREAM,7000},{MOOD_SLEEP,1200}};                 // dreaming
static const Phase SL3[]  = {{MOOD_SLEEPY,500},{MOOD_CURIOUS,1700},{MOOD_SLEEPY,800},{MOOD_SLEEP,1200}}; // sudden peek
static const Phase SL4[]  = {{MOOD_SLEEPY,600},{MOOD_OPEN,800},{MOOD_LOOK,1800},{MOOD_SLEEPY,1000},{MOOD_SLEEP,1500}}; // wakes, looks around
static const Phase SL5[]  = {{MOOD_SLEEPY,700},{MOOD_SNIFF,2400},{MOOD_SLEEPY,800},{MOOD_SLEEP,1500}};  // sniffs the air
static const Phase SL6[]  = {{MOOD_SLEEP,1500},{MOOD_CUTE,1400},{MOOD_SLEEPY,800},{MOOD_SLEEP,2000}};   // cute reaction
static const Phase SL7[]  = {{MOOD_SLEEPY,900},{MOOD_YAWN,2200},{MOOD_SLEEP,1200},{MOOD_DEEP,3500}};   // yawn
static const Phase SL8[]  = {{MOOD_DEEP,9000}};                                                         // deep sleep
static const Phase SL9[]  = {{MOOD_DEEP,2500},{MOOD_SURPRISE,700},{MOOD_SLEEPY,900},{MOOD_SLEEP,1500}}; // startled
static const Phase SL10[] = {{MOOD_SLEEP,1200},{MOOD_HAPPY,1500},{MOOD_RELAX,1000},{MOOD_SLEEPY,700},{MOOD_SLEEP,1500}}; // giggles
static const Phase SL11[] = {{MOOD_SLEEPY,600},{MOOD_THINK,2200},{MOOD_SLEEPY,800},{MOOD_SLEEP,1500}}; // thinking
static const Scene SLEEP_SC[] = {SCN(SL0),SCN(SL1),SCN(SL2),SCN(SL3),SCN(SL4),SCN(SL5),SCN(SL6),SCN(SL7),SCN(SL8),SCN(SL9),SCN(SL10),SCN(SL11)};
static const uint8_t SLEEP_N = sizeof(SLEEP_SC) / sizeof(SLEEP_SC[0]);

struct Director { int8_t scene, last, forced; uint8_t ph; uint32_t phEnd, gapEnd; bool active, inGap; };
static Director dirSleep = {-1, -1, 0, 0, 0, 0, false, false};
static void dirReset(Director &d, int8_t forced) {
  d.scene = -1; d.forced = forced; d.ph = 0; d.phEnd = 0; d.gapEnd = 0; d.active = false; d.inGap = false;
}
static Mood runDirector(Director &d, const Scene *sc, uint8_t n, uint32_t now, Mood rest,
                        uint16_t gMin, uint16_t gMax) {
  if (!d.active) {
    if (d.inGap && (int32_t)(d.gapEnd - now) > 0) return rest;
    d.inGap = false;
    int8_t pick;
    if (d.forced >= 0) { pick = d.forced; d.forced = -1; }
    else { do { pick = (int8_t)random(0, n); } while (pick == d.last && n > 1); }
    d.scene = pick; d.last = pick; d.ph = 0; d.active = true;
    d.phEnd = now + (uint32_t)sc[pick].p[0].ms * random(80, 126) / 100;
  }
  if (now >= d.phEnd) {
    d.ph++;
    if (d.ph >= sc[d.scene].n) { d.active = false; d.inGap = true; d.gapEnd = now + random(gMin, gMax); return rest; }
    d.phEnd = now + (uint32_t)sc[d.scene].p[d.ph].ms * random(80, 126) / 100;
  }
  return (Mood)sc[d.scene].p[d.ph].m;
}

static void drawSleepScreen(uint32_t now, float dt) {
  uint32_t idle = now - lastActivityMs;
  static Mode prevMode = M_COOL;
  if (mode != prevMode) { prevMode = mode; dirReset(dirSleep, 0); }

  Mood mood;
  if (idle < 3000)       mood = MOOD_RELAX;        // just touched: awake and calm
  else if (idle < 10000) mood = MOOD_SLEEPY;       // drowsy (before the backlight dims)
  else mood = runDirector(dirSleep, SLEEP_SC, SLEEP_N, now, MOOD_SLEEP, 600, 2000);
  if (idle < 10000) dirReset(dirSleep, 0);

  eyeC = PAL[eyeColIdx]; fxC = PAL[fxColIdx];
  eyesUpdate(dt, now, mood);
  cv->fillScreen(0x0000);                           // pure black background

  int look = (int)lroundf(eyes.lookX * 8.0f), lookV = (int)lroundf(eyes.lookY * 6.0f);
  float cy = 56 + lookV + eyes.bob;
  float hm = 1.0f + eyes.cur.asym * 0.25f;
  float half = eyes.cur.h * max(hm, 2.0f - hm) * 0.5f;
  cy = clampf(cy, 4 + half, 86.0f - half);          // keep tall eyes clear of the mouth
  drawEye(80 - 30 + look, cy, +1.0f, hm);
  drawEye(80 + 30 + look, cy, -1.0f, 2.0f - hm);
  drawMouth(mood, now);
  drawDecor(mood, now);
}

// ---------------------------------------------------------------------
//  Frame
// ---------------------------------------------------------------------
static uint32_t lastFrameMs = 0;
static void uiFrame(uint32_t now) {
  float dt = clampf((now - lastFrameMs) / 1000.0f, 0.001f, 0.1f);
  lastFrameMs = now;
  SensorSnap s = getSensor();
  // smoothed display temperature (less jumping); control uses the unsmoothed value
  static float dispT = NAN; static uint32_t dispSeq = 0;
  if (s.valid) {
    if (s.seq != dispSeq) { dispSeq = s.seq; dispT = isnan(dispT) ? s.real : dispT * 0.7f + s.real * 0.3f; }
  } else dispT = NAN;
  SensorSnap sd = s; if (s.valid) sd.real = dispT;

  if (calUi) drawSettings(s);
  else {
    bool eyesMode = (mode == M_SLEEP);
#if EYES_DURING_COOL
    eyesMode = eyesMode || (mode == M_COOL);
#endif
    // while the user turns an encoder / changes channel the normal UI is shown, even in sleep
    if (now < adjustUntil || now < chToastUntil) eyesMode = false;
    if (eyesMode) drawSleepScreen(now, dt);
    else drawMainUI(sd, now);
  }
  tft.drawRGBBitmap(0, 0, cv->getBuffer(), SCR_W, SCR_H);
}

// =====================================================================
//  User input handling (encoders, channels, settings menu)
// =====================================================================
static uint32_t comboStartMs = 0;
static bool comboSeen = false;
static void handleEncoders(uint32_t now) {
  encPollSwitch(encT, now); encPollSwitch(encF, now);
  int32_t dT = encTake(encT), dF = encTake(encF);

  if (encT.swStable && encF.swStable) {
    comboSeen = true;
    if (!comboStartMs) comboStartMs = now;
    if (!calUi && now - comboStartMs >= 2000) { calUi = true; calSel = 0; BEEP(BP_ON); activity(now); }
  } else comboStartMs = 0;

  bool tShort = encT.swShortEvent, fShort = encF.swShortEvent;
  encT.swShortEvent = encF.swShortEvent = false;
  encT.swPressedEvent = encF.swPressedEvent = false;
  if (comboSeen) {
    tShort = fShort = false;
    if (!encT.swStable && !encF.swStable) comboSeen = false;
  }

  if (calUi) {
    int d = (int)(dT + dF);
    if (d) {
      activity(now);
      switch (calSel) {
        case 0: g_offset = clampi((int)g_offset + d, -100, 100); break;
        case 1: g_fanMinPct = clampi((int)g_fanMinPct + d, 10, 100); break;
        case 2: g_calOn = (d > 0); break;
        case 3: autoOffMin = clampi(autoOffMin + d * 5, 0, 120); break;
        case 4: buzzMute = (d < 0); break;
        case 5: eyeColIdx = ((eyeColIdx + d) % PAL_N + PAL_N) % PAL_N; break;
        case 6: fxColIdx  = ((fxColIdx + d) % PAL_N + PAL_N) % PAL_N; break;
      }
      markDirty(now);
    }
    if (fShort) { calSel = (calSel + 1) % CAL_ITEMS; activity(now); }
    if (tShort) { calUi = false; saveSettings(); BEEP(BP_REACHED); activity(now); }
    return;
  }

  if (tShort) applyChannel((curCh + 1) % NUM_CH, now, true);
  else if (fShort) applyChannel((curCh + NUM_CH - 1) % NUM_CH, now, true);

  if (dT) {
    int st = encSteps(encT, dT, now, 4);
    setpointC = clampi(setpointC + st * SET_STEP_C, SET_MIN_C, SET_MAX_C);
    g_setpoint = setpointC; syncChannel(); markDirty(now); adjustUntil = now + 1300; activity(now);
  }
  if (dF) {
    int st = encSteps(encF, dF, now, 2);
    fanCmdPct = clampi(fanCmdPct + st * FAN_STEP_PCT, FAN_MIN_PCT, FAN_MAX_PCT);
    syncChannel(); markDirty(now); adjustUntil = now + 1300; activity(now);
  }
}

// =====================================================================
//  Serial console (debug / tuning)
// =====================================================================
static char sbuf[64]; static uint8_t sidx = 0;
static void serialCmd(char *l) {
  float a, b, c; int n, fi, ti, v, cn, ct, cf;
  if (!strcmp(l, "help")) {
    Serial.println(F("set N | fan N | offset N | fanmin N | cal 0/1 | calrow F T V | caltbl | calreset | pid kp ki kd | on | off | save"));
    Serial.println(F("ch N(1-4) | chset N T F | chlist | chreset | autooff MIN(0=off) | mute 0/1 | eyecol 0-7 | fxcol 0-7"));
  }
  else if (sscanf(l, "set %d", &n) == 1)    { setpointC = clampi(n, SET_MIN_C, SET_MAX_C); g_setpoint = setpointC; syncChannel(); markDirty(millis()); }
  else if (sscanf(l, "fan %d", &n) == 1)    { fanCmdPct = clampi(n, FAN_MIN_PCT, FAN_MAX_PCT); syncChannel(); markDirty(millis()); }
  else if (sscanf(l, "offset %d", &n) == 1) { g_offset = clampi(n, -100, 100); markDirty(millis()); }
  else if (sscanf(l, "fanmin %d", &n) == 1) { g_fanMinPct = clampi(n, 10, 100); markDirty(millis()); }
  else if (sscanf(l, "calrow %d %d %d", &fi, &ti, &v) == 3) {
    if (fi >= 0 && fi < 3 && ti >= 0 && ti < 9 && v >= 0 && v <= 900) { calRealTbl[fi][ti] = (int16_t)v; markDirty(millis()); }
    else Serial.println(F("range: fan 0-2, temp 0-8, value 0-900"));
  }
  else if (!strcmp(l, "caltbl")) { for (int i = 0; i < 3; i++) for (int j = 0; j < 9; j++) Serial.printf("%d%c", calRealTbl[i][j], j == 8 ? '\n' : ' '); }
  else if (!strcmp(l, "calreset")) { memcpy(calRealTbl, calRealDefault, sizeof(calRealTbl)); markDirty(millis()); }
  else if (sscanf(l, "cal %d", &n) == 1)    { g_calOn = n != 0; markDirty(millis()); }
  else if (sscanf(l, "pid %f %f %f", &a, &b, &c) == 3) { Kp = a; Ki = b; Kd = c; pid.reset(); markDirty(millis()); }
  else if (!strcmp(l, "chlist")) {
    for (int i = 0; i < NUM_CH; i++) Serial.printf("CH%d%s: %dC  fan %d%%\n", i + 1, i == curCh ? "*" : " ", chSet[i], chFan[i]);
  }
  else if (!strcmp(l, "chreset")) {
    for (int i = 0; i < NUM_CH; i++) { chSet[i] = CH_DEF_SET[i]; chFan[i] = CH_DEF_FAN[i]; }
    applyChannel(curCh, millis(), false);
  }
  else if (sscanf(l, "chset %d %d %d", &cn, &ct, &cf) == 3) {
    if (cn >= 1 && cn <= NUM_CH) {
      chSet[cn - 1] = clampi(ct, SET_MIN_C, SET_MAX_C);
      chFan[cn - 1] = clampi(cf, FAN_MIN_PCT, FAN_MAX_PCT);
      if (cn - 1 == curCh) applyChannel(curCh, millis(), false); else markDirty(millis());
    } else Serial.println(F("range: ch 1-4"));
  }
  else if (sscanf(l, "ch %d", &n) == 1) {
    if (n >= 1 && n <= NUM_CH) applyChannel(n - 1, millis(), true);
    else Serial.println(F("range: ch 1-4"));
  }
  else if (sscanf(l, "autooff %d", &n) == 1) { autoOffMin = clampi(n, 0, 120); markDirty(millis()); }
  else if (sscanf(l, "mute %d", &n) == 1)    { buzzMute = n != 0; markDirty(millis()); }
  else if (sscanf(l, "eyecol %d", &n) == 1)  { eyeColIdx = clampi(n, 0, PAL_N - 1); markDirty(millis()); }
  else if (sscanf(l, "fxcol %d", &n) == 1)   { fxColIdx = clampi(n, 0, PAL_N - 1); markDirty(millis()); }
  else if (!strcmp(l, "on"))  { if (mode != M_HEAT) toggleReq = true; }
  else if (!strcmp(l, "off")) { if (mode == M_HEAT) toggleReq = true; }
  else if (!strcmp(l, "save")) saveSettings();
  else Serial.println(F("? (type help)"));
}
static void serialPoll() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { if (sidx) { sbuf[sidx] = 0; serialCmd(sbuf); sidx = 0; } }
    else if (sidx < sizeof(sbuf) - 1) sbuf[sidx++] = ch;
  }
}
static uint32_t lastPrintMs = 0;
static void serialStatus(uint32_t now) {
  if (now - lastPrintMs < 1000) return;
  lastPrintMs = now;
  SensorSnap s = getSensor();
  static const char *mn[] = {"SLEEP", "HEAT", "COOL", "FAULT"};
  Serial.printf("mode=%s%s ch=%d raw=%.1f real=%.1f set=%d heater=%.0f%% fan=%.0f%% fault=%s cpu=%luMHz\n",
                mn[mode], (mode == M_HEAT && peakActive) ? "/PEAK" : "", curCh + 1, s.raw, s.real, setpointC,
                (float)g_outHeater, (float)g_outFan, faultName(g_fault)[0] ? faultName(g_fault) : "-",
                (unsigned long)getCpuFrequencyMhz());
}

// =====================================================================
//  setup / loop
// =====================================================================
void setup() {
  pinMode(PIN_HEATER, OUTPUT); digitalWrite(PIN_HEATER, LOW);
  pinMode(PIN_BUZZER, OUTPUT); digitalWrite(PIN_BUZZER, LOW);
  Serial.begin(115200);

  pinMode(PIN_TC_CS, OUTPUT); digitalWrite(PIN_TC_CS, HIGH);
  pinMode(PIN_TC_SCK, OUTPUT); digitalWrite(PIN_TC_SCK, LOW);
  pinMode(PIN_TC_SO, INPUT);
  pinMode(PIN_TOUCH, INPUT);
  pinMode(PIN_REED, INPUT_PULLUP);
  touchLast = touchStable = (digitalRead(PIN_TOUCH) == HIGH);
  reedLast = reedStable = (digitalRead(PIN_REED) == LOW);

  loadSettings();

#if HEATER_DRIVE_PWM
  PWM_SETUP(PIN_HEATER, CH_HEATER, HEATER_PWM_HZ, 10); PWM_WRITE(PIN_HEATER, CH_HEATER, 0);
#endif
  PWM_SETUP(PIN_FAN, CH_FAN, FAN_PWM_HZ, 10);          PWM_WRITE(PIN_FAN, CH_FAN, 0);
  PWM_SETUP(PIN_TFT_BL, CH_BL, 5000, 8);               PWM_WRITE(PIN_TFT_BL, CH_BL, 255);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t wc = {.timeout_ms = 3000, .idle_core_mask = 0, .trigger_panic = true};
  if (esp_task_wdt_reconfigure(&wc) != ESP_OK) esp_task_wdt_init(&wc);
#else
  esp_task_wdt_init(3, true);
#endif
  esp_task_wdt_add(NULL);

  xTaskCreatePinnedToCore(safetyTask, "safety", 6144, NULL, 5, NULL, 0);

  tft.initR(TFT_TAB);
  tft.setRotation(TFT_ROTATION);
  tft.invertDisplay(TFT_INVERT);
  tft.setSPISpeed(TFT_SPI_HZ);
  tft.fillScreen(0x0000);
  cv = new GFXcanvas16(SCR_W, SCR_H);
  if (!cv || !cv->getBuffer()) { Serial.println(F("canvas alloc failed")); delay(500); ESP.restart(); }

  encBegin(encT); encBegin(encF);
  randomSeed(esp_random());
  activity(millis());
  Serial.println(F("SMD Blower ESP32 v5 ready. type 'help'"));
}

void loop() {
  uint32_t now = millis();
  esp_task_wdt_reset();

  serialPoll();
  beepUpdate(now);
  pollOnOff(now);
  handleEncoders(now);
  controlUpdate(now);
  runtimeTick(now);

  if (settingsDirty && now - settingsDirtyMs > 2500 && !calUi) saveSettings();

  // ---- sleep: power saving (CPU 80 MHz, backlight dim -> off) ----
  bool sleeping = (mode == M_SLEEP);
  if (sleeping) {
    setCpu(80);
    uint32_t idle = now - lastActivityMs;
    if (idle > 60000) { if (blLevel) setBacklight(0); }
    else if (idle > 10000) { if (blLevel != 35) setBacklight(35); }
    else if (blLevel != 255) setBacklight(255);
  } else {
    setCpu(240);
    if (blLevel != 255) setBacklight(255);
  }

  uint32_t period = !sleeping ? 33 : (blLevel == 255 ? 50 : (blLevel ? 100 : 250));
  if (!(sleeping && blLevel == 0 && now - lastFrameMs < 1000) && now - lastFrameMs >= period) uiFrame(now);

  serialStatus(now);
  delay(1);
}
