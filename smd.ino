/*
 * SMD Hot-Air Blower Controller  --  ESP32-WROOM-32 (38-pin DevKit)
 * ---------------------------------------------------------------
 * Hardware : 2x KY-040 encoder (Temp + Fan), ST7735 1.8" 128x160 TFT,
 *            TTP223 touch, magnetic (reed) switch, MAX6675 + K-type,
 *            SSR/MOSFET heater, PWM fan, active buzzer (optional)
 * Libraries: Adafruit GFX Library, Adafruit ST7735 and ST7789 Library
 *            (ESP32 Arduino core 2.x or 3.x - both supported)
 *
 * v2 পরিবর্তন: burst-fire heater (BT136+MOC3021), motor kick-start, overshoot/dt/PID বাগ ফিক্স,
 *             reed auto ON/OFF, সেন্সর 0°C গার্ড, calibration table NVS + serial এ এডিটযোগ্য।
 *
 * v3 নতুন:
 *   1) CHANNEL PRESET: ৪টি চ্যানেল (CH1..CH4), প্রতিটিতে আলাদা Temp + Fan সেভ থাকে (NVS)।
 *        Temp encoder বাটন (ছোট চাপ) = পরের চ্যানেল
 *        Fan  encoder বাটন (ছোট চাপ) = আগের চ্যানেল
 *      চ্যানেল বদলালেই সেই চ্যানেলের Temp/Fan অটো সেট হয়। এনকোডার ঘোরালে বর্তমান
 *      চ্যানেলেই নতুন মান অটো-সেভ হয়। শেষ ব্যবহৃত চ্যানেল রিবুটের পরেও মনে থাকে।
 *   2) AUTO-OFF টাইমার: কোনো ইনপুট না এলে (ডিফল্ট ২০ মিনিট) গান নিজে ঠান্ডা মোডে যায়;
 *      শেষ ৩০ সেকেন্ড টপ বারে কাউন্টডাউন + বিপ। (০ = বন্ধ)
 *   3) BUZZER MUTE (FAULT বিপ সবসময় বাজবে)।
 *   4) হিটার ব্যবহারের মোট সময় (ঘণ্টা) কাউন্টার - মেইনটেনেন্সের জন্য।
 *   5) চ্যানেল বদলের সময় স্ক্রিনে বড় "CHANNEL" ওভারলে, ইনফো এরিয়ায় CHx ব্যাজ।
 *   6) Calibration মেনু এখন আইটেম-সিলেক্ট স্টাইল: Offset / Fan min / Airflow cal /
 *      Auto-off / Buzzer। Serial এ নতুন কমান্ড: ch, chset, chlist, chreset, autooff, mute।
 *
 * Calibration মেনু: দুই encoder বাটন একসাথে ২ সেকেন্ড চেপে ধরুন।
 *      Fan বাটন (ছোট চাপ) = পরের আইটেম, যেকোনো encoder ঘোরালে মান বদলায়,
 *      Temp বাটন (ছোট চাপ) = সেভ করে বের হওয়া।
 *
 * Wiring নোট:
 *   Heater : GPIO26 -> 1k -> NPN বেস (BC547/2N2222) + বেস-GND 10k;
 *            5V -> 220R -> MOC3021 পিন1, MOC পিন2 -> NPN কালেক্টর, এমিটার GND.
 *            MOC পিন6 -> 330R -> BT136 MT2, MOC পিন4 -> গেট, গেট-MT1 এ 10k.
 *   Fan    : 12V DC মোটর: GPIO27 -> 100R -> logic-level N-MOSFET গেট (গেট-GND 10k),
 *            মোটরের দুই প্রান্তে ফ্লাইব্যাক ডায়োড (SS14/1N5819) + 100nF, 12V রেইলে 470uF.
 *   KY-040 ও TTP223 কে 3.3V এ পাওয়ার দিন (5V না)।
 *
 * Architecture (সেফটি আলাদা রাখা হয়েছে):
 *   Core 0  safetyTask : একমাত্র এই task থার্মোকাপল পড়ে এবং Heater + Fan
 *                        আউটপুট চালায়। Control কোড শুধু "অনুরোধ" পাঠাতে পারে।
 *                        Over-temp, sensor fault, no-heat-rise, stale-command
 *                        সব এখানে latch হয়। Control hang করলে heater বন্ধ।
 *   Core 1 loop()      : Encoder, Touch/Reed, state machine, PID, TFT UI.
 *   Hardware task-WDT  : কোনো task আটকে গেলে ESP32 reset (SSR এ 10k pulldown দিন).
 *
 * Modes: SLEEP -> (ON) -> HEAT[PEAK|NORMAL] -> (OFF) -> COOL -> SLEEP ; FAULT
 */

#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <Fonts/FreeSansBold12pt7b.h>
#include <Preferences.h>
#include <math.h>
#include "esp_task_wdt.h"

// =====================================================================
//  PIN MAP
// =====================================================================
// TFT (VSPI): SCK=18  MOSI(SDA)=23  (hardware SPI)
#define PIN_TFT_CS     5
#define PIN_TFT_DC     16
#define PIN_TFT_RST    17
#define PIN_TFT_BL     4
// MAX6675 (bit-bang)
#define PIN_TC_SCK     22
#define PIN_TC_CS      21
#define PIN_TC_SO      19
// Encoders (KY-040 module has on-board pull-ups)
#define PIN_ENT_CLK    32   // Temperature encoder
#define PIN_ENT_DT     33
#define PIN_ENT_SW     25
#define PIN_ENF_CLK    34   // Fan encoder (input-only pins, ok with module pull-ups)
#define PIN_ENF_DT     35
#define PIN_ENF_SW     36
// ON/OFF inputs
#define PIN_TOUCH      39   // TTP223 OUT (active HIGH)
#define PIN_REED       14   // magnetic switch -> GND (INPUT_PULLUP)
// Outputs
#define PIN_HEATER     26   // NPN বেস (1k) -> MOC3021 -> BT136 ; বেসে 10k pulldown
#define PIN_FAN        27   // 12V DC motor: MOSFET gate (PWM)
#define PIN_BUZZER     13   // active buzzer (optional)

// =====================================================================
//  CONFIG
// =====================================================================
#define TFT_TAB          INITR_BLACKTAB   // ছবি সরে গেলে INITR_GREENTAB / INITR_REDTAB
#define TFT_INVERT       false            // রঙ উল্টা দেখালে true
#define TFT_SPI_HZ       27000000UL

// BT136+MOC3021 (random-phase triac) এর জন্য অবশ্যই 0 (burst-fire)
#define HEATER_DRIVE_PWM 0      // 1 = fast PWM (DC SSR/MOSFET, মূল কোডের analogWrite এর মতো)
                                // 0 = burst-fire window (AC zero-cross SSR এর জন্য)
#define HEATER_PWM_HZ    490
#define HEATER_WINDOW_MS 500
#define FAN_PWM_HZ       25000
#define FAN_KICK_MS      300    // মোটর থামা অবস্থা থেকে কম duty তে চালু করতে ১০০% কিক
#define FAN_KICK_BELOW   70.0f  // requested fan এর চেয়ে কম হলে কিক দেওয়া হবে
#define REED_AUTO        1      // 1 = গান হোল্ডারে রাখলে OFF, তুললে ON ; 0 = দুই দিকেই toggle

#define ENC_TEMP_INVERT  false  // ঘোরানোর দিক উল্টা হলে true
#define ENC_FAN_INVERT   false

#define NUM_CH           4      // চ্যানেল প্রিসেট সংখ্যা
#define AUTO_OFF_DEFAULT_MIN 20 // ইনপুট না এলে এত মিনিট পর অটো-অফ (০ = বন্ধ)
#define AUTO_OFF_WARN_MS 30000  // শেষ এত ms এ কাউন্টডাউন/বিপ
#define SHORT_PRESS_MS   700    // এর চেয়ে ছোট চাপ = "ছোট চাপ"

// Setpoint / fan
const int SET_MIN_C = 100, SET_MAX_C = 500, SET_STEP_C = 5;
const int FAN_MIN_PCT = 10, FAN_MAX_PCT = 100, FAN_STEP_PCT = 5;
const int FAN_DISPLAY_MIN = 10;          // 10% display -> fanActualMin% actual

// চ্যানেলের ডিফল্ট প্রিসেট (প্রথম বুটে; পরে নিজের মতো বদলান)
const int CH_DEF_SET[NUM_CH] = {180, 250, 320, 380};
const int CH_DEF_FAN[NUM_CH] = { 40,  50,  60,  70};

// Heating power (heater duty %)
const float PEAK_MAX_DUTY      = 100.0f; // Peak এ সর্বোচ্চ (হার্ড ক্যাপ, safety task ও মানে)
const float NORMAL_MAX_DUTY    = 90.0f;  // Normal mode এর সর্বোচ্চ
const float PEAK_ENTER_ERR_C   = 25.0f;  // set - temp এর চেয়ে বেশি হলে Peak
const float PEAK_EXIT_ERR_C    = 3.0f;   // এর নিচে নামলে Normal
const float PEAK_TAPER_C       = 35.0f;  // set এর ৩৫°C নিচ থেকে Peak power ধীরে কমে
const uint32_t PEAK_MAX_RUN_MS = 150000; // একটানা Peak সর্বোচ্চ ১৫০ সেকেন্ড

// Cooling
const float COOL_DONE_C        = 45.0f;  // sensor temp এর নিচে নামলে Sleep

// Safety (Independent layer)
const float SENSOR_CUTOFF_C    = 700.0f; // sensor-domain hard cut (raw+offset)
const float REAL_CUTOFF_C      = 540.0f; // estimated real temp hard cut
const float OVERSHOOT_INHIBIT_C= 30.0f;  // set এর এত উপরে গেলে heater জোর করে বন্ধ
const float OVERSHOOT_FAULT_C  = 80.0f;  // এত উপরে + heater চালু ছিল => FAULT latch
const uint32_t TC_READ_MS      = 230;    // MAX6675 conversion ~0.2s
const uint32_t TC_FAIL_MS      = 1000;   // এত সময় valid reading না এলে FAULT
const uint32_t CTRL_STALE_MS   = 600;    // control এর কমান্ড এত পুরনো হলে heater=0
const uint32_t NO_RISE_WIN_MS  = 30000;
const float    NO_RISE_MIN_C   = 3.0f;
const float    NO_RISE_BELOW_C = 150.0f; // শুধু কম তাপমাত্রায় (sensor খুলে/শর্ট হলে ধরার জন্য)
const float    HOT_FAN_ON_C    = 55.0f;  // control যাই বলুক, এর উপরে fan জোর করে চালু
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
//  Airflow calibration  (মূল কোড থেকে নেওয়া)
// =====================================================================
const int16_t calFanPts[]  = {30, 60, 90};
const int16_t calSensPts[] = {100, 150, 200, 250, 300, 350, 400, 450, 500};
const int16_t calRealDefault[3][9] = {
  {81, 116, 156, 193, 235, 273, 315, 349, 383},
  {85, 119, 150, 189, 225, 260, 310, 343, 384},
  {85, 127, 160, 190, 229, 261, 300, 333, 367}};
// runtime table: NVS এ সেভ হয়, serial 'calrow' দিয়ে বদলানো যায় (নতুন হিটার/ফ্যানের জন্য)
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
  if ((v & 0x8000) || (v & 0x0004)) return false;   // dummy bit / open thermocouple
  if ((v >> 3) == 0) return false;                   // SO ফ্লোটিং/শর্ট => 0 পড়ে, এটা valid না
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

    // ---- sample sensor ----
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

    if (g_setpoint != prevSet) { prevSet = g_setpoint; setChgMs = now; }   // setpoint বদলের সময় মনে রাখি

    // ---- evaluate faults ----
    if (g_fault == F_NONE) {
      if (!s.valid) {
        if (now - startMs > TC_FAIL_MS + 500) safetyLatch(F_SENSOR);
      } else {
        if (s.sensor >= SENSOR_CUTOFF_C) safetyLatch(F_OVER_SENSOR);
        else if (s.real >= REAL_CUTOFF_C) safetyLatch(F_OVER_REAL);
        else if (s.real > g_setpoint + OVERSHOOT_FAULT_C && (now - lastHeaterOnMs) < 3000 &&
                 (now - setChgMs) > 5000)   // setpoint কমালে false FAULT নয় (inhibit তো আছেই)
          safetyLatch(F_OVERSHOOT);
        // heater চালু অথচ তাপমাত্রা বাড়ছে না => sensor আলগা/শর্ট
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

    // ---- compose outputs ----
    float heater = clampf(g_reqHeater, 0, PEAK_MAX_DUTY);
    float fan = clampf(g_reqFan, 0, 100);
    if (now - g_reqMs > CTRL_STALE_MS) heater = 0;                       // control hang
    if (g_fault != F_NONE || !s.valid) { heater = 0; fan = 100; }        // fault/sensor loss
    else if (s.real > g_setpoint + OVERSHOOT_INHIBIT_C) heater = 0;      // overshoot inhibit

    if (s.valid) {                                                        // hot => fan must run
      if (s.raw >= HOT_FAN_ON_C) forceFan = true;
      else if (s.raw <= HOT_FAN_OFF_C) forceFan = false;
    } else forceFan = true;
    if (forceFan && fan < 100) fan = (fan > 0) ? fan : 100;
    if (heater > 0 && fan < g_fanMinPct) fan = g_fanMinPct;              // fan ছাড়া heater নয়

    g_outHeater = heater; g_outFan = fan;
    if (heater > 0) lastHeaterOnMs = now;

#if HEATER_DRIVE_PWM
    PWM_WRITE(PIN_HEATER, CH_HEATER, (uint32_t)(heater * 1023.0f / 100.0f + 0.5f));
#else
    digitalWrite(PIN_HEATER, (now % HEATER_WINDOW_MS) < (uint32_t)(heater * HEATER_WINDOW_MS / 100.0f));
#endif
    // মোটর kick-start: থেমে থাকা অবস্থা থেকে কম duty তে স্টার্ট নিতে চায় না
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
float Kp = 2.0f, Ki = 0.12f, Kd = 6.0f;     // heater duty % per °C  (নিজের হার্ডওয়্যারে টিউন করুন)
bool  settingsDirty = false;
uint32_t settingsDirtyMs = 0;

// ---- v3: channel presets + extras ----
int      chSet[NUM_CH], chFan[NUM_CH];      // প্রতি চ্যানেলের Temp / Fan
int      curCh = 0;                          // বর্তমান চ্যানেল (0..NUM_CH-1)
int      autoOffMin = AUTO_OFF_DEFAULT_MIN;  // 0 = বন্ধ
bool     buzzMute = false;
uint32_t runMin = 0, runAccMs = 0;           // হিটার চালু থাকার মোট মিনিট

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
  settingsDirty = false;
}
static void loadSettings() {
  prefs.begin("blower", false);
  setpointC = constrain(prefs.getInt("set", 200), SET_MIN_C, SET_MAX_C);
  fanCmdPct = constrain(prefs.getInt("fan", 50), FAN_MIN_PCT, FAN_MAX_PCT);
  g_offset = constrain(prefs.getInt("off", 0), -100, 100);
  g_fanMinPct = constrain(prefs.getInt("fmin", 30), 10, 100);
  g_calOn = prefs.getBool("cal", true);
  Kp = prefs.getFloat("kp", Kp); Ki = prefs.getFloat("ki", Ki); Kd = prefs.getFloat("kd", Kd);
  if (prefs.getBytesLength("tbl") == sizeof(calRealTbl)) {
    int16_t tmp[3][9];
    prefs.getBytes("tbl", tmp, sizeof(tmp));
    bool ok = true;
    for (int i = 0; i < 3; i++) for (int j = 0; j < 9; j++) if (tmp[i][j] < 0 || tmp[i][j] > 900) ok = false;
    if (ok) memcpy(calRealTbl, tmp, sizeof(tmp));
  }

  // ---- v3: channels ----
  char k[8];
  for (int i = 0; i < NUM_CH; i++) {
    snprintf(k, sizeof k, "c%dt", i); chSet[i] = constrain(prefs.getInt(k, CH_DEF_SET[i]), SET_MIN_C, SET_MAX_C);
    snprintf(k, sizeof k, "c%df", i); chFan[i] = constrain(prefs.getInt(k, CH_DEF_FAN[i]), FAN_MIN_PCT, FAN_MAX_PCT);
  }
  if (!prefs.isKey("ch")) {              // পুরনো ফার্মওয়্যার থেকে আপগ্রেড: আগের সেটিং CH1 এ যাবে
    chSet[0] = setpointC; chFan[0] = fanCmdPct; curCh = 0;
  } else curCh = constrain(prefs.getInt("ch", 0), 0, NUM_CH - 1);
  setpointC = chSet[curCh]; fanCmdPct = chFan[curCh];
  autoOffMin = constrain(prefs.getInt("aoff", AUTO_OFF_DEFAULT_MIN), 0, 120);
  buzzMute = prefs.getBool("mute", false);
  runMin = prefs.getUInt("runm", 0);
  g_setpoint = setpointC;
}

// বর্তমান চ্যানেলে লাইভ Temp/Fan মান লিখে রাখা (এনকোডার ঘোরালে অটো-সেভ)
static void syncChannel() { chSet[curCh] = setpointC; chFan[curCh] = fanCmdPct; }

// =====================================================================
//  Rotary encoders (KY-040)  - interrupt, full-step state table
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
  // switch
  bool swStable, swLast;
  uint32_t swChangeMs, swPressMs;
  bool swPressedEvent;
  uint32_t lastDetentMs;
  bool swShortEvent;                 // v3: ছোট চাপ ছাড়ার সময় true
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
// ঘোরানোর গতি অনুযায়ী step গুণ হয়ে যায় (acceleration)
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
    else if (now - e.swPressMs < SHORT_PRESS_MS) e.swShortEvent = true;   // ছোট চাপ সম্পূর্ণ হলো
  }
}

// =====================================================================
//  ON/OFF inputs  (Touch + Magnetic switch)
// =====================================================================
static bool touchLast = false, touchStable = false, reedLast = false, reedStable = false;
static uint32_t touchChg = 0, reedChg = 0, lastToggleMs = 0;
static bool toggleReq = false;
static int8_t reedReq = 0;            // +1 = ON অনুরোধ, -1 = OFF অনুরোধ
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
    // magnet কাছে (গান হোল্ডারে) => OFF ; গান তুললে => ON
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
  if (buzzMute && p != BP_FAULT) return;          // mute থাকলেও FAULT বিপ বাজবে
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
static uint32_t chToastUntil = 0;                 // চ্যানেল ওভারলে কতক্ষণ দেখাবে
static uint8_t  autoWarnSec = 0;                  // >0 হলে অটো-অফ কাউন্টডাউন চলছে
static uint32_t lastWarnBeepMs = 0;

struct Pid {
  float integ = 0, lastMeas = NAN, dFilt = 0;
  void reset() { integ = 0; lastMeas = NAN; dFilt = 0; }
  float step(float sp, float meas, float dt, bool integrate, float outMax) {
    float e = sp - meas, d = 0;
    if (!isnan(lastMeas) && dt > 0) {
      float raw = -(meas - lastMeas) / dt;     // derivative on measurement (no kick)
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

// backlight
static uint32_t lastActivityMs = 0;
static uint8_t blLevel = 255;
static void setBacklight(uint8_t v) { blLevel = v; PWM_WRITE(PIN_TFT_BL, CH_BL, v); }
static void activity(uint32_t now) { lastActivityMs = now; }

// চ্যানেল বদল: সেই চ্যানেলের সংরক্ষিত Temp + Fan অটো লোড হয়
static void applyChannel(int c, uint32_t now, bool toast) {
  curCh = constrain(c, 0, NUM_CH - 1);
  setpointC = chSet[curCh]; fanCmdPct = chFan[curCh];
  g_setpoint = setpointC;
  reachedArmed = true; peakLocked = false;       // নতুন টার্গেটে READY বিপ আবার আসবে
  markDirty(now); adjustUntil = now + 1300; activity(now);
  if (toast) { chToastUntil = now + 1500; BEEP(BP_TICK); }
}

static void startHeating(uint32_t now) {
  mode = M_HEAT;
  pid.reset(); peakActive = false; peakLocked = false; peakRunMs = 0;
  reachedArmed = true; lastDuty = 0;
  wakeUntil = now + 1200; reachedUntil = 0;
  lastSampleMs = 0;                       // dt যেন পুরনো সেশনের সময় না ধরে
  setCpu(240); activity(now);
  BEEP(BP_ON);
}
static void startCooling(uint32_t now) {
  mode = M_COOL; coolOkSince = 0; lastDuty = 0; peakActive = false;
  activity(now);
  prefs.putUInt("runm", runMin);          // ব্যবহারের সময় সেভ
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

  if (fault && mode != M_FAULT) {            // safety task latch করেছে
    mode = M_FAULT; faultAck = false; peakActive = false; lastDuty = 0;
    setCpu(240); activity(now); BEEP(BP_FAULT);
  }

  if (toggleReq || reedReq) {
    const bool tq = toggleReq; const int8_t rq = reedReq;
    toggleReq = false; reedReq = 0;
    activity(now);
    if (mode == M_FAULT) { faultAck = true; BEEP(BP_DENIED); }
    else if (bootDecided) {
      const bool wantOn = tq ? (mode != M_HEAT) : (rq > 0);   // touch/serial = toggle, reed = অবস্থা
      if (wantOn && mode != M_HEAT) startHeating(now);        // SLEEP বা COOL থেকে ON
      else if (!wantOn && mode == M_HEAT) startCooling(now);
    }
  }

  // ---- v3: auto-off (কোনো ইনপুট না এলে) ----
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

        // ---- Peak / Normal selection (hysteresis + time budget) ----
        if (!peakActive && !peakLocked && err > PEAK_ENTER_ERR_C) peakActive = true;
        if (peakActive) {
          peakRunMs += (uint32_t)(dt * 1000);
          if (peakRunMs > PEAK_MAX_RUN_MS) { peakActive = false; peakLocked = true; }
        }
        if (err <= PEAK_EXIT_ERR_C) {
          if (peakActive) {                       // Peak শেষ: hold duty থেকে integral seed (bumpless)
            pid.integ = clampf(holdEst - Kp * err, 0, NORMAL_MAX_DUTY);
          }
          peakActive = false; peakLocked = false; peakRunMs = 0;
        }

        // ---- duty ----
        if (peakActive) {
          float pd = pid.step(setpointC, s.real, dt, false, PEAK_MAX_DUTY);
          float taper = PEAK_MAX_DUTY * clampf(err / PEAK_TAPER_C, 0, 1);
          lastDuty = clampf(max(pd, taper), 0, PEAK_MAX_DUTY);
        } else {
          lastDuty = pid.step(setpointC, s.real, dt, fabsf(err) < 25.0f, NORMAL_MAX_DUTY);
          if (fabsf(err) < 4.0f) holdEst += 0.02f * (lastDuty - holdEst);
        }
        if (err < -2.0f) lastDuty = 0;

        // ---- setpoint reached notification ----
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

// হিটার চালু থাকার মোট সময় গোনা (মেইনটেনেন্স কাউন্টার)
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
//  EYES + UI   (128x160 canvas, 30 FPS, flicker-free)
// =====================================================================
#define SCR_W 128
#define SCR_H 160
#define FACE_Y0 15
#define FACE_Y1 93
#define FACE_CY 51

Adafruit_ST7735 tft(PIN_TFT_CS, PIN_TFT_DC, PIN_TFT_RST);
GFXcanvas16 *cv = nullptr;
static const uint16_t WHITE = 0xFFFF;

enum Mood : uint8_t { MOOD_SLEEP, MOOD_WAKE, MOOD_NORMAL, MOOD_PEAK, MOOD_REACHED, MOOD_COOL, MOOD_FAULT };

struct EyeP { float w, h, r, lidFlat, lidSlope, lidBot, happy; };
//EYE_ENGINE_BEGIN
struct Eyes {
  EyeP cur{36, 42, 13, 0, 0, 0, 0}, tgt{36, 42, 13, 0, 0, 0, 0};
  float lookX = 0, lookY = 0, tLookX = 0, tLookY = 0, blink = 0, bob = 0;
  uint32_t nextBlink = 1500, blinkEnd = 0, nextLook = 800, nextDouble = 0;
  bool blinking = false;
  Mood mood = MOOD_SLEEP;
  float bg[2][3] = {{10, 14, 40}, {30, 24, 70}};
} eyes;

static inline void approach(float &c, float t, float k) { c += (t - c) * k; }

static void moodTargets(Mood m, EyeP &t, float bgT[2][3]) {
  static const float C[7][2][3] = {
    {{8, 10, 36},   {34, 24, 80}},     // SLEEP   night purple
    {{0, 120, 190}, {40, 210, 200}},   // WAKE    bright aqua
    {{0, 90, 150},  {0, 175, 165}},    // NORMAL  teal
    {{170, 30, 0},  {255, 150, 10}},   // PEAK    fire
    {{20, 150, 90}, {130, 225, 120}},  // REACHED happy green
    {{10, 60, 170}, {90, 175, 235}},   // COOL    ice blue
    {{110, 0, 0},   {215, 25, 25}}};   // FAULT   red
  for (int i = 0; i < 2; i++) for (int j = 0; j < 3; j++) bgT[i][j] = C[m][i][j];
  switch (m) {
    case MOOD_SLEEP:   t = {36, 5, 2.5f, 0, 0, 0, 0}; break;
    case MOOD_WAKE:    t = {40, 52, 15, 0, 0, 0, 0}; break;
    case MOOD_NORMAL:  t = {36, 42, 13, 0, 0, 0, 0}; break;
    case MOOD_PEAK:    t = {38, 42, 12, 0.07f, 0.26f, 0, 0}; break;
    case MOOD_REACHED: t = {38, 38, 12, 0, 0, 0, 0.95f}; break;
    case MOOD_COOL:    t = {36, 38, 12, 0.30f, -0.10f, 0, 0}; break;
    case MOOD_FAULT:   t = {40, 40, 6, 0, 0, 0, 0}; break;
  }
}

static void eyesUpdate(float dt, uint32_t now, Mood m, bool lookDown) {
  eyes.mood = m;
  float bgT[2][3];
  moodTargets(m, eyes.tgt, bgT);
  float k = 1.0f - expf(-dt / 0.085f);          // exponential easing (frame-rate independent)
  float kb = 1.0f - expf(-dt / 0.35f);
  approach(eyes.cur.w, eyes.tgt.w, k);   approach(eyes.cur.h, eyes.tgt.h, k);
  approach(eyes.cur.r, eyes.tgt.r, k);   approach(eyes.cur.lidFlat, eyes.tgt.lidFlat, k);
  approach(eyes.cur.lidSlope, eyes.tgt.lidSlope, k);
  approach(eyes.cur.lidBot, eyes.tgt.lidBot, k);
  approach(eyes.cur.happy, eyes.tgt.happy, k);
  for (int i = 0; i < 2; i++) for (int j = 0; j < 3; j++) approach(eyes.bg[i][j], bgT[i][j], kb);

  // ---- looking around ----
  if (m == MOOD_SLEEP || m == MOOD_FAULT) { eyes.tLookX = 0; eyes.tLookY = 0; }
  else if (m == MOOD_WAKE) { eyes.tLookX = 0; eyes.tLookY = -0.8f; }
  else if (lookDown) { eyes.tLookX = 0; eyes.tLookY = 1.0f; }
  else if (now >= eyes.nextLook) {
    float rx = (random(-100, 101)) / 100.0f, ry = (random(-70, 71)) / 100.0f;
    if (m == MOOD_COOL) { ry = 0.5f; rx *= 0.7f; }
    if (m == MOOD_PEAK) { rx *= 1.0f; ry *= 0.4f; }
    eyes.tLookX = rx; eyes.tLookY = ry;
    uint32_t span = (m == MOOD_PEAK) ? 700 : (m == MOOD_COOL ? 2500 : 1700);
    eyes.nextLook = now + span + random(0, span);
  }
  float kl = 1.0f - expf(-dt / (lookDown ? 0.06f : 0.07f));
  approach(eyes.lookX, eyes.tLookX, kl);
  approach(eyes.lookY, eyes.tLookY, kl);

  // ---- blinking ----
  if (m == MOOD_SLEEP || m == MOOD_FAULT) { eyes.blink = 0; eyes.blinking = false; }
  else {
    if (!eyes.blinking && now >= eyes.nextBlink) {
      eyes.blinking = true; eyes.blinkEnd = now + 110;
      eyes.nextBlink = now + 2200 + random(0, 3500);
      if (random(0, 4) == 0) eyes.nextDouble = now + 260;     // মাঝেমধ্যে double blink
    }
    if (eyes.nextDouble && now >= eyes.nextDouble) { eyes.blinking = true; eyes.blinkEnd = now + 110; eyes.nextDouble = 0; }
    if (eyes.blinking && now >= eyes.blinkEnd) eyes.blinking = false;
    approach(eyes.blink, eyes.blinking ? 1.0f : 0.0f, 1.0f - expf(-dt / (eyes.blinking ? 0.025f : 0.045f)));
  }

  // ---- bobbing / breathing ----
  float sp = (m == MOOD_SLEEP) ? 0.0016f : (m == MOOD_PEAK ? 0.012f : 0.004f);
  eyes.bob = sinf(now * sp * 6.2832f) * ((m == MOOD_SLEEP) ? 1.6f : (m == MOOD_PEAK ? 1.4f : 1.0f));
}

static void fillSpan(float x0, float x1, int y) {
  int a = (int)lroundf(x0), b = (int)lroundf(x1);
  if (b > a) cv->drawFastHLine(a, y, b - a, WHITE);
}

// একটি চোখ row-by-row আঁকা: rounded rect - eyelid - happy arc  (gradient background অক্ষত থাকে)
static void drawEye(float cx, float cy, float u /* +1 left eye, -1 right eye */) {
  const EyeP &p = eyes.cur;
  float effH = max(3.0f, p.h * (1.0f - eyes.blink * 0.92f));
  float w = p.w, r = min(p.r, min(effH * 0.5f, w * 0.5f));
  float top = cy - effH * 0.5f, bottom = top + effH;
  float left = cx - w * 0.5f;

  // eyelid boundary:  ylid(x) = A + B*x
  float B = effH * p.lidSlope * u / (w * 0.5f);
  float A = top + effH * p.lidFlat - B * cx;
  // happy arc circle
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
}
//EYE_ENGINE_END

// X-eyes (fault)
static void drawXEye(int cx, int cy, int s) {
  for (int o = -1; o <= 1; o++) {
    cv->drawLine(cx - s + o, cy - s, cx + s + o, cy + s, WHITE);
    cv->drawLine(cx - s + o, cy + s, cx + s + o, cy - s, WHITE);
  }
}

static void drawBackground() {
  for (int y = 0; y < SCR_H; y++) cv->drawFastHLine(0, y, SCR_W, 0x0841);
  float h = FACE_Y1 - FACE_Y0;
  for (int y = FACE_Y0; y <= FACE_Y1; y++) {
    float t = (y - FACE_Y0) / h;
    uint16_t c = rgb565(eyes.bg[0][0] + (eyes.bg[1][0] - eyes.bg[0][0]) * t,
                        eyes.bg[0][1] + (eyes.bg[1][1] - eyes.bg[0][1]) * t,
                        eyes.bg[0][2] + (eyes.bg[1][2] - eyes.bg[0][2]) * t);
    cv->drawFastHLine(0, y, SCR_W, c);
  }
  cv->drawFastHLine(0, FACE_Y0 - 1, SCR_W, 0x39E7);
  cv->drawFastHLine(0, FACE_Y1 + 1, SCR_W, 0x39E7);
}

static void drawMouth(Mood m, uint32_t now) {
  int cx = 64, my = 84;
  uint16_t col = rgb565(240, 245, 255);
  switch (m) {
    case MOOD_NORMAL: case MOOD_REACHED: case MOOD_WAKE: {
      float depth = (m == MOOD_REACHED) ? 6.0f : (m == MOOD_WAKE ? 0.0f : 3.5f);
      if (m == MOOD_WAKE) { cv->drawCircle(cx, my, 3, col); break; }
      int px = cx - 9, py = my;
      for (int x = -9; x <= 9; x++) {
        int y = my - 2 + (int)(depth * (1.0f - (x / 9.0f) * (x / 9.0f)));
        if (x > -9) cv->drawLine(px, py, cx + x, y, col);
        px = cx + x; py = y;
      }
      break;
    }
    case MOOD_PEAK:  cv->drawFastHLine(cx - 7, my, 14, col); cv->drawFastHLine(cx - 7, my + 1, 14, col); break;
    case MOOD_COOL: {
      int px = cx - 8, py = my;
      for (int x = -8; x <= 8; x++) {
        int y = my + (int)(1.6f * sinf(x * 0.9f + now * 0.004f));
        if (x > -8) cv->drawLine(px, py, cx + x, y, col);
        px = cx + x; py = y;
      }
      break;
    }
    case MOOD_FAULT: cv->drawFastHLine(cx - 8, my + 1, 16, col); break;
    default: break;
  }
}

static void drawDecor(Mood m, uint32_t now) {
  if (m == MOOD_SLEEP) {
    for (int k = 0; k < 3; k++) {
      float ph = fmodf(now / 1000.0f + k * 0.75f, 2.25f) / 2.25f;
      int x = 86 + k * 10 + (int)(3 * sinf(ph * 9));
      int y = 76 - (int)(ph * 52);
      uint16_t c = rgb565(190 - (int)(ph * 80), 190 - (int)(ph * 70), 255);
      cv->drawChar(x, y, 'Z', c, c, 1 + (k > 1));
    }
  } else if (m == MOOD_COOL) {
    int yo = (now / 45) % 36;
    int x = 104, y = FACE_Y0 + 8 + yo;
    uint16_t c = rgb565(170, 235, 255);
    cv->fillCircle(x, y + 3, 3, c);
    cv->fillTriangle(x, y - 4, x - 3, y + 2, x + 3, y + 2, c);
    for (int i = 0; i < 2; i++) {                    // snow dots
      int sx = 12 + i * 100, sy = FACE_Y0 + 6 + ((now / 70 + i * 30) % 60);
      cv->drawPixel(sx, sy, WHITE); cv->drawPixel(sx + 1, sy, WHITE);
    }
  } else if (m == MOOD_PEAK) {
    for (int i = 0; i < 2; i++) {
      int fx = i ? 112 : 16, fy = FACE_Y1 - 3;
      int hgt = 10 + (int)(5 * sinf(now * 0.02f + i * 2)) + random(0, 3);
      cv->fillTriangle(fx - 6, fy, fx + 6, fy, fx, fy - hgt, rgb565(255, 90, 0));
      cv->fillTriangle(fx - 3, fy, fx + 3, fy, fx, fy - hgt + 5, rgb565(255, 220, 40));
    }
  } else if (m == MOOD_REACHED) {
    uint16_t pink = rgb565(255, 135, 170);
    cv->fillRoundRect(14, 72, 15, 7, 3, pink);
    cv->fillRoundRect(99, 72, 15, 7, 3, pink);
    static const int8_t sx[4] = {14, 108, 30, 96}, sy[4] = {24, 26, 40, 38};
    for (int i = 0; i < 4; i++) {
      if (((now / 160) + i) % 3 == 0) continue;
      int x = sx[i], y = FACE_Y0 + sy[i] - 12;
      cv->drawLine(x - 3, y, x + 3, y, WHITE); cv->drawLine(x, y - 3, x, y + 3, WHITE);
    }
  } else if (m == MOOD_FAULT) {
    uint16_t c = WHITE;
    cv->fillRoundRect(60, FACE_Y0 + 4, 8, 14, 2, c);   // "!" mark
    cv->fillRoundRect(60, FACE_Y0 + 21, 8, 6, 2, c);
  }
}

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

static void textAt(const char *s, int x, int y, uint16_t col, uint8_t size = 1) {
  cv->setFont(NULL); cv->setTextSize(size); cv->setTextColor(col); cv->setCursor(x, y); cv->print(s);
}
static void textCenter(const char *s, int cx, int y, uint16_t col, uint8_t size = 1) {
  int16_t x1, y1; uint16_t w, h;
  cv->setFont(NULL); cv->setTextSize(size);
  cv->getTextBounds(s, 0, 0, &x1, &y1, &w, &h);
  cv->setTextColor(col); cv->setCursor(cx - w / 2 - x1, y); cv->print(s);
}

static void drawBar(int x, int y, int w, int h, float frac, uint16_t col) {
  cv->drawRoundRect(x, y, w, h, 2, 0x4A69);
  int f = (int)((w - 2) * clampf(frac, 0, 1));
  if (f > 0) cv->fillRoundRect(x + 1, y + 1, f, h - 2, 1, col);
}
static uint16_t heatColor(float f) {             // green -> yellow -> red
  f = clampf(f, 0, 1);
  return f < 0.5f ? rgb565((int)(f * 2 * 255), 220, 40) : rgb565(255, (int)((1 - (f - 0.5f) * 2) * 220), 30);
}
static uint16_t chColor(int i) {                 // প্রতি চ্যানেলের আলাদা রঙ
  switch (i) {
    case 0:  return rgb565(80, 200, 255);
    case 1:  return rgb565(110, 230, 120);
    case 2:  return rgb565(255, 200, 60);
    default: return rgb565(255, 110, 90);
  }
}

// calibration UI state
static bool calUi = false;
static int  calSel = 0;                          // 0 Offset,1 Fan min,2 Airflow,3 Auto-off,4 Buzzer
#define CAL_ITEMS 5

static void drawTopBar(uint32_t now, bool on, const char *status, uint16_t stCol, bool fanSpin) {
  cv->fillRect(0, 0, SCR_W, 14, 0x0841);
  cv->fillCircle(7, 7, 3, on ? rgb565(60, 230, 90) : rgb565(110, 110, 120));
  textAt(on ? "ON" : "OFF", 14, 3, on ? rgb565(60, 230, 90) : rgb565(150, 150, 160));
  textCenter(status, 76, 3, stCol);
  drawFanIcon(119, 7, fanSpin, now, rgb565(120, 200, 255));
}

static void drawInfo(const SensorSnap &s, Mode m, uint32_t now) {
  char b[24];
  if (calUi) {
    textCenter("CALIBRATION", 64, 96, rgb565(255, 210, 60), 1);
    char l[CAL_ITEMS][22];
    snprintf(l[0], 22, "Offset  %+d C", (int)g_offset);
    snprintf(l[1], 22, "Fan min %d %%", (int)g_fanMinPct);
    snprintf(l[2], 22, "Airflow cal: %s", g_calOn ? "ON" : "OFF");
    if (autoOffMin) snprintf(l[3], 22, "Auto-off %d min", autoOffMin);
    else snprintf(l[3], 22, "Auto-off OFF");
    snprintf(l[4], 22, "Buzzer: %s", buzzMute ? "MUTE" : "ON");
    for (int i = 0; i < CAL_ITEMS; i++) {
      int y = 105 + i * 9;
      if (i == calSel) cv->fillRect(0, y - 1, SCR_W, 9, rgb565(40, 50, 90));
      textAt(l[i], 6, y, i == calSel ? WHITE : rgb565(170, 175, 200));
    }
    char r[28];
    snprintf(r, sizeof r, "Raw %.1fC  Use %lu.%luh", isnan(s.raw) ? 0.0f : s.raw,
             (unsigned long)(runMin / 60), (unsigned long)((runMin % 60) / 6));
    textAt(r, 6, 151, rgb565(120, 200, 255));
    return;
  }
  // current temp (big)
  cv->setFont(&FreeSansBold12pt7b);
  uint16_t tc = rgb565(120, 210, 255);
  if (s.valid) {
    float dsp = s.real;
    if (fabsf(setpointC - dsp) <= 5 && m == M_HEAT) tc = rgb565(70, 240, 110);
    else if (dsp > 150) tc = rgb565(255, 150, 40);
    else if (dsp > 60) tc = rgb565(255, 220, 80);
    snprintf(b, sizeof b, "%d", (int)lroundf(dsp));
  } else { tc = rgb565(255, 70, 70); snprintf(b, sizeof b, "---"); }
  cv->setTextColor(tc); cv->setCursor(3, 120); cv->print(b);
  int16_t x1, y1; uint16_t tw, th; cv->getTextBounds(b, 3, 120, &x1, &y1, &tw, &th);
  cv->setFont(NULL);
  cv->drawCircle(3 + tw + 5, 104, 1, tc); textAt("C", 3 + tw + 9, 101, tc);
  // set temp
  textAt("SET", 82, 99, rgb565(150, 160, 190));
  snprintf(b, sizeof b, "%d", setpointC);
  textAt(b, 82, 109, WHITE, 2);
  cv->drawCircle(82 + (int)strlen(b) * 12 + 3, 110, 1, WHITE);
  // channel badge
  snprintf(b, sizeof b, "CH%d", curCh + 1);
  cv->fillRoundRect(103, 98, 24, 10, 3, chColor(curCh));
  textCenter(b, 115, 99, 0x0000);

  // fan bar
  textAt("FAN", 2, 128, rgb565(120, 200, 255));
  drawBar(30, 127, 66, 9, fanCmdPct / 100.0f, rgb565(60, 170, 255));
  snprintf(b, sizeof b, "%3d%%", fanCmdPct); textAt(b, 100, 128, WHITE);
  // heater bar
  float hd = g_outHeater;
  textAt("HEAT", 2, 139, rgb565(255, 170, 70));
  drawBar(30, 138, 66, 9, hd / 100.0f, heatColor(hd / 100.0f));
  snprintf(b, sizeof b, "%3d%%", (int)lroundf(hd)); textAt(b, 100, 139, WHITE);

  // mode chips
  if (m == M_FAULT) {
    cv->fillRoundRect(1, 150, 126, 10, 3, rgb565(200, 20, 20));
    textCenter(faultName(g_fault), 64, 152, WHITE);
    return;
  }
  struct Chip { const char *t; bool act; uint16_t col; } chips[4] = {
    {"PEAK", m == M_HEAT && peakActive, rgb565(255, 120, 20)},
    {"NORM", m == M_HEAT && !peakActive, rgb565(60, 220, 120)},
    {"COOL", m == M_COOL, rgb565(80, 170, 255)},
    {"SLP",  m == M_SLEEP, rgb565(160, 130, 255)}};
  for (int i = 0; i < 4; i++) {
    int x = 1 + i * 32;
    if (chips[i].act) { cv->fillRoundRect(x, 150, 30, 10, 3, chips[i].col); textCenter(chips[i].t, x + 15, 152, 0x0000); }
    else { cv->drawRoundRect(x, 150, 30, 10, 3, 0x39E7); textCenter(chips[i].t, x + 15, 152, 0x6B4D); }
  }
}

// চ্যানেল বদলের সময় বড় ওভারলে
static void drawChToast(uint32_t now) {
  if ((int32_t)(chToastUntil - now) <= 0) return;
  uint16_t col = chColor(curCh);
  char b[16];
  cv->fillRoundRect(14, 24, 100, 56, 6, 0x0000);
  cv->drawRoundRect(14, 24, 100, 56, 6, col);
  textCenter("CHANNEL", 64, 29, rgb565(150, 160, 190));
  snprintf(b, sizeof b, "CH%d", curCh + 1);
  textCenter(b, 64, 39, col, 3);
  snprintf(b, sizeof b, "%dC  %d%%", setpointC, fanCmdPct);
  textCenter(b, 64, 67, WHITE);
}

static uint32_t lastFrameMs = 0;
static void uiFrame(uint32_t now) {
  float dt = clampf((now - lastFrameMs) / 1000.0f, 0.001f, 0.1f);
  lastFrameMs = now;
  SensorSnap s = getSensor();
  // ডিসপ্লের তাপমাত্রা স্মুথ (লাফালাফি কমাতে); কন্ট্রোলে raw-ish real ই যায়
  static float dispT = NAN; static uint32_t dispSeq = 0;
  if (s.valid) {
    if (s.seq != dispSeq) { dispSeq = s.seq; dispT = isnan(dispT) ? s.real : dispT * 0.7f + s.real * 0.3f; }
  } else dispT = NAN;
  SensorSnap sd = s; if (s.valid) sd.real = dispT;

  Mood mood;
  const char *status; uint16_t stCol; bool on = (mode == M_HEAT);
  static char stBuf[16];
  switch (mode) {
    case M_FAULT: mood = MOOD_FAULT; status = "FAULT"; stCol = rgb565(255, 90, 90); break;
    case M_SLEEP: mood = MOOD_SLEEP; status = "SLEEP"; stCol = rgb565(170, 150, 255); break;
    case M_COOL:  mood = MOOD_COOL;  status = "COOLING"; stCol = rgb565(110, 190, 255); break;
    default:
      if (now < wakeUntil) { mood = MOOD_WAKE; status = "WAKING"; stCol = WHITE; }
      else if (now < reachedUntil) { mood = MOOD_REACHED; status = "READY"; stCol = rgb565(120, 255, 140); }
      else if (peakActive) { mood = MOOD_PEAK; status = "PEAK POWER"; stCol = rgb565(255, 150, 40); }
      else { mood = MOOD_NORMAL; status = g_outHeater > 1 ? "HEATING" : "HOLD"; stCol = rgb565(110, 240, 190); }
      if (autoWarnSec) {                                   // অটো-অফ কাউন্টডাউন
        snprintf(stBuf, sizeof stBuf, "OFF IN %ds", autoWarnSec);
        status = stBuf; stCol = ((now / 500) & 1) ? rgb565(255, 200, 60) : WHITE;
      }
  }
  if (mode == M_FAULT && ((now / 400) & 1)) { eyes.bg[0][0] = 190; }   // alarm flash

  eyesUpdate(dt, now, mood, now < adjustUntil && mode != M_SLEEP);
  drawBackground();

  int look = (int)lroundf(eyes.lookX * 7.0f), lookV = (int)lroundf(eyes.lookY * 5.0f);
  float cy = FACE_CY + lookV + eyes.bob;
  if (mood == MOOD_FAULT) { drawXEye(64 - 24, (int)FACE_CY, 12); drawXEye(64 + 24, (int)FACE_CY, 12); }
  else {
    drawEye(64 - 24 + look, cy, +1.0f);
    drawEye(64 + 24 + look, cy, -1.0f);
  }
  drawMouth(mood, now);
  drawDecor(mood, now);
  if (mood == MOOD_FAULT) textCenter(faultName(g_fault), 64, 80, WHITE);
  drawChToast(now);
  drawTopBar(now, on, status, stCol, g_outFan > 1);
  drawInfo(sd, mode, now);

  tft.drawRGBBitmap(0, 0, cv->getBuffer(), SCR_W, SCR_H);
}

// =====================================================================
//  User input handling (encoders, channels, calibration menu)
// =====================================================================
static uint32_t comboStartMs = 0;
static bool comboSeen = false;
static void handleEncoders(uint32_t now) {
  encPollSwitch(encT, now); encPollSwitch(encF, now);
  int32_t dT = encTake(encT), dF = encTake(encF);

  // দুটি encoder button ২ সেকেন্ড চেপে ধরলে calibration মেনু
  if (encT.swStable && encF.swStable) {
    comboSeen = true;
    if (!comboStartMs) comboStartMs = now;
    if (!calUi && now - comboStartMs >= 2000) { calUi = true; calSel = 0; BEEP(BP_ON); activity(now); }
  } else comboStartMs = 0;

  bool tShort = encT.swShortEvent, fShort = encF.swShortEvent;
  encT.swShortEvent = encF.swShortEvent = false;
  encT.swPressedEvent = encF.swPressedEvent = false;
  if (comboSeen) {                                  // combo চলাকালীন/ছাড়ার সময় ছোট-চাপ গণ্য নয়
    tShort = fShort = false;
    if (!encT.swStable && !encF.swStable) comboSeen = false;
  }

  if (calUi) {
    int d = (int)(dT + dF);
    if (d) {
      activity(now);
      switch (calSel) {
        case 0: g_offset = constrain((int)g_offset + d, -100, 100); break;
        case 1: g_fanMinPct = constrain((int)g_fanMinPct + d, 10, 100); break;
        case 2: g_calOn = (d > 0); break;
        case 3: autoOffMin = constrain(autoOffMin + d * 5, 0, 120); break;
        case 4: buzzMute = (d < 0); break;
      }
      markDirty(now);
    }
    if (fShort) { calSel = (calSel + 1) % CAL_ITEMS; activity(now); }
    if (tShort) { calUi = false; saveSettings(); BEEP(BP_REACHED); activity(now); }
    return;
  }

  // ---- চ্যানেল বদল ----
  if (tShort) applyChannel((curCh + 1) % NUM_CH, now, true);
  else if (fShort) applyChannel((curCh + NUM_CH - 1) % NUM_CH, now, true);

  if (dT) {
    setpointC = constrain(setpointC + encSteps(encT, dT, now, 4) * SET_STEP_C, SET_MIN_C, SET_MAX_C);
    g_setpoint = setpointC; syncChannel(); markDirty(now); adjustUntil = now + 1300; activity(now);
  }
  if (dF) {
    fanCmdPct = constrain(fanCmdPct + encSteps(encF, dF, now, 2) * FAN_STEP_PCT, FAN_MIN_PCT, FAN_MAX_PCT);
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
    Serial.println(F("ch N(1-4) | chset N T F | chlist | chreset | autooff MIN(0=off) | mute 0/1"));
  }
  else if (sscanf(l, "set %d", &n) == 1)    { setpointC = constrain(n, SET_MIN_C, SET_MAX_C); g_setpoint = setpointC; syncChannel(); markDirty(millis()); }
  else if (sscanf(l, "fan %d", &n) == 1)    { fanCmdPct = constrain(n, FAN_MIN_PCT, FAN_MAX_PCT); syncChannel(); markDirty(millis()); }
  else if (sscanf(l, "offset %d", &n) == 1) { g_offset = constrain(n, -100, 100); markDirty(millis()); }
  else if (sscanf(l, "fanmin %d", &n) == 1) { g_fanMinPct = constrain(n, 10, 100); markDirty(millis()); }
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
      chSet[cn - 1] = constrain(ct, SET_MIN_C, SET_MAX_C);
      chFan[cn - 1] = constrain(cf, FAN_MIN_PCT, FAN_MAX_PCT);
      if (cn - 1 == curCh) applyChannel(curCh, millis(), false); else markDirty(millis());
    } else Serial.println(F("range: ch 1-4"));
  }
  else if (sscanf(l, "ch %d", &n) == 1) {
    if (n >= 1 && n <= NUM_CH) applyChannel(n - 1, millis(), true);
    else Serial.println(F("range: ch 1-4"));
  }
  else if (sscanf(l, "autooff %d", &n) == 1) { autoOffMin = constrain(n, 0, 120); markDirty(millis()); }
  else if (sscanf(l, "mute %d", &n) == 1)    { buzzMute = n != 0; markDirty(millis()); }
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
  // প্রথমেই Heater বন্ধ
  pinMode(PIN_HEATER, OUTPUT); digitalWrite(PIN_HEATER, LOW);
  pinMode(PIN_BUZZER, OUTPUT); digitalWrite(PIN_BUZZER, LOW);
  Serial.begin(115200);

  pinMode(PIN_TC_CS, OUTPUT); digitalWrite(PIN_TC_CS, HIGH);
  pinMode(PIN_TC_SCK, OUTPUT); digitalWrite(PIN_TC_SCK, LOW);
  pinMode(PIN_TC_SO, INPUT);
  pinMode(PIN_TOUCH, INPUT);
  pinMode(PIN_REED, INPUT_PULLUP);
  touchLast = touchStable = (digitalRead(PIN_TOUCH) == HIGH);   // boot এ toggle হবে না
  reedLast = reedStable = (digitalRead(PIN_REED) == LOW);

  loadSettings();

#if HEATER_DRIVE_PWM
  PWM_SETUP(PIN_HEATER, CH_HEATER, HEATER_PWM_HZ, 10); PWM_WRITE(PIN_HEATER, CH_HEATER, 0);
#endif
  PWM_SETUP(PIN_FAN, CH_FAN, FAN_PWM_HZ, 10);          PWM_WRITE(PIN_FAN, CH_FAN, 0);
  PWM_SETUP(PIN_TFT_BL, CH_BL, 5000, 8);               PWM_WRITE(PIN_TFT_BL, CH_BL, 255);

  // hardware task watchdog (3s)
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t wc = {.timeout_ms = 3000, .idle_core_mask = 0, .trigger_panic = true};
  if (esp_task_wdt_reconfigure(&wc) != ESP_OK) esp_task_wdt_init(&wc);
#else
  esp_task_wdt_init(3, true);
#endif
  esp_task_wdt_add(NULL);

  xTaskCreatePinnedToCore(safetyTask, "safety", 4096, NULL, 5, NULL, 0);

  tft.initR(TFT_TAB);
  tft.setRotation(0);
  tft.invertDisplay(TFT_INVERT);
  tft.setSPISpeed(TFT_SPI_HZ);
  tft.fillScreen(0x0000);
  cv = new GFXcanvas16(SCR_W, SCR_H);
  if (!cv || !cv->getBuffer()) { Serial.println(F("canvas alloc failed")); delay(500); ESP.restart(); }

  encBegin(encT); encBegin(encF);
  randomSeed(esp_random());
  activity(millis());
  Serial.println(F("SMD Blower ESP32 ready. type 'help'"));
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

  // ---- sleep: power saving (CPU 80MHz, backlight dim -> off) ----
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

  uint32_t period = !sleeping ? 33 : (blLevel ? 100 : 250);
  if (!(sleeping && blLevel == 0 && now - lastFrameMs < 1000) && now - lastFrameMs >= period) uiFrame(now);

  serialStatus(now);
  delay(1);
}
