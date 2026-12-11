/*
 * SBR Kelompok 5 - Self-Balancing Robot (kode utama)
 * ESP32 + MPU6050 + L298N + 2 motor encoder.
 * Alur: baca IMU -> complementary filter -> PID sudut (200 Hz) -> PWM motor,
 *       loop luar encoder (50 Hz) untuk kecepatan & kunci posisi.
 * Kendali: WiFi + web (USE_WIFI) atau Bluetooth (USE_BT), pilih salah satu.
 */

#define USE_BT    0
#define USE_WIFI  1
#if USE_BT && USE_WIFI
#error "Pilih salah satu: USE_BT atau USE_WIFI (keduanya bersamaan membuat Bluetooth macet)"
#endif
#if !USE_BT && !USE_WIFI
#error "Aktifkan USE_BT atau USE_WIFI"
#endif

#include <string.h>
#include <Wire.h>
#include <Preferences.h>
#include "esp_timer.h"
#if USE_WIFI
#include <WiFi.h>
#include <WebServer.h>
#endif
#if USE_BT
#include "BluetoothSerial.h"
#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error "Bluetooth Classic tidak aktif. Pilih board ESP32 Dev Module."
#endif
#define BT_NAME "SBR-Kelompok5"
#endif

// ============================ KONFIGURASI PIN ===============================
#define PIN_SDA 21
#define PIN_SCL 13

// ENA & ENB di L298N tersambung permanen ke 5V (selalu aktif).
// PWM dikirim lewat pin IN: maju = PWM di IN1/IN3, mundur = PWM di IN2/IN4.
#define PIN_IN1 25   // motor kiri
#define PIN_IN2 26   // motor kiri
#define PIN_IN3 18   // motor kanan
#define PIN_IN4 19   // motor kanan

// Encoder (VCC encoder dari 3V3, bukan 5V!)
#define PIN_ENC_L_A 32
#define PIN_ENC_L_B 33
#define PIN_ENC_R_A 4
#define PIN_ENC_R_B 5

// ==================== SUMBU TILT IMU (YANG DIHITUNG) ========================
// Sumbu MPU6050 yang sejajar poros roda dipakai untuk menghitung kemiringan.
#define TILT_AXIS             'X'   // 'X' atau 'Y'  (diukur 11 Des: tumpu casing depan/belakang = X -18.6 / +19.0, Y hampir tetap)
#define TILT_SIGN            -1     // (baterai di deck atas: arah sensor dibalik) +1 / -1 : sudut harus NAIK saat robot didorong ke depan
#define FORCE_AXIS_FROM_CODE  1     // 1 = selalu pakai 2 nilai di atas, 0 = boleh diubah dari web
static_assert(TILT_AXIS == 'X' || TILT_AXIS == 'Y', "TILT_AXIS harus 'X' atau 'Y'");

// ========================= WiFi ACCESS POINT ================================
#define AP_SSID "SBR-Kelompok5"
#define AP_PASS "12345678"          // minimal 8 karakter, hanya huruf/angka tanpa spasi
#define AP_CHANNEL 1                // kanal 2.4 GHz (1, 6, atau 11)

// ========================= LOG TUNING (RAM) =================================
#define LOG_EVERY   4               // rekam 1 data tiap 4 tick = 50 Hz
#define LOG_CAP     3000            // kapasitas sampel (3000 = 60 dtk saat AKTIF)
#define LOG_POST    25              // sampel tambahan setelah jatuh (0,5 dtk)

// ======================== PARAMETER TETAP (compile-time) ====================
#define LOOP_US       5000      // periode loop dalam = 5 ms (200 Hz)
#define OUTER_EVERY   4         // loop luar tiap 4 tick = 20 ms (50 Hz)
#define PWM_FREQ      10000     // frekuensi PWM (Hz)
#define PWM_RES       8         // resolusi PWM 8 bit -> 0..255
#define FALL_ANGLE    35.0f     // di luar +-35 derajat dari trim -> motor mati
#define RESUME_ANGLE  3.0f      // aktif lagi jika dalam +-3 derajat dari trim
#define SETPOINT_SLEW 25.0f     // laju perubahan setpoint (deg/s)
#define I_LIMIT       80.0f     // batas anti-windup suku integral (PWM)
#define TILT_MAX      5.0f      // batas sudut condong dari loop encoder (derajat)
#define YAW_MAX       60.0f     // batas koreksi lurus (PWM)
#define CMD_TIMEOUT   600       // ms: perintah gerak dihentikan jika tidak ada sinyal
#define PLOT_ENABLED  (!USE_BT)  // mode Bluetooth: USB dipakai untuk log, jadi plotter mati

// ====================== PARAMETER RUNTIME (bisa disimpan) ===================
// Nilai default; kalau sudah disimpan, nilai dari memori yang dipakai.
float Kp = 21.0f, Ki = 0.3f, Kd = 0.4f;   // hasil analisis log terakhir
float trimAngle = 0.10f;     // hasil "Ukur trim" terakhir. Ukur ulang kalau beban berubah!
float fallAngle = 17.0f;    // di luar +-fall derajat dari trim -> motor mati (casing robot menyentuh lantai di ~19)
float compAlpha = 0.98f;     // bobot gyro di complementary filter
float fwdTilt   = 0.3f;      // condong saat F/B (encoder OFF: satu-satunya; encoder ON: dorongan awal)
float turnPwm   = 40.0f;     // selisih PWM kiri-kanan saat belok

float dzL = 42.0f, dzR = 40.0f;       // deadzone motor (ukur dengan deadzone otomatis di web)
float maxPwm   = 255.0f;   // batas PWM maksimum saat menyeimbangkan
float gainL = 1.0f, gainR = 1.0f;     // pengali kecepatan motor kiri/kanan

float encOn   = 1.0f;        // 0 = loop encoder OFF (nyalakan setelah arah encoder dicek)
float encCpr  = 3300.0f;     // hitungan per putaran roda (UKUR!)
float Kv      = 2.2f;        // derajat per (rev/s)
float Kpos    = 0.25f;       // derajat per putaran roda
float Kyaw    = 0.0f;        // PWM per putaran selisih kiri-kanan (0 = mati)
float vFwd    = 0.3f;        // kecepatan target saat maju/mundur (rev/s)
float driveFF = 0.0f;        // dorongan PWM langsung ke roda saat F/B (0 = mati). Atur: set dff 40

// Arah (semua bisa dibalik dari web)
float angleSign   = (float)TILT_SIGN;  // +1/-1: sudut harus NAIK saat badan didorong ke depan
float controlSign = 1.0f;    // +1/-1: roda harus berputar maju saat condong ke depan
float motorLInv   = 0.0f;    // 0/1: balik arah putar motor kiri
float motorRInv   = 0.0f;    // 0/1: balik arah putar motor kanan
float encLSign    = -1.0f;   // +1/-1: hitungan naik saat robot bergerak MAJU (dicek 11 Des)
float encRSign    = 1.0f;    // +1/-1: hitungan naik saat robot bergerak MAJU (dicek 11 Des)
float pitchX      = (TILT_AXIS == 'X') ? 1.0f : 0.0f;   // 1 = tilt dari sumbu X, 0 = dari sumbu Y

struct Param { const char *key; float *ptr; float lo, hi; };
Param PARAMS[] = {
  {"kp", &Kp, 0, 300},      {"ki", &Ki, 0, 100},       {"kd", &Kd, 0, 50},
  {"trim", &trimAngle, -30, 30}, {"alpha", &compAlpha, 0.9f, 0.999f}, {"fall", &fallAngle, 5, 40},
  {"turn", &turnPwm, 0, 200}, {"ftilt", &fwdTilt, 0, 10},
  {"dzl", &dzL, 0, 250},    {"dzr", &dzR, 0, 250},   {"mpwm", &maxPwm, 40, 255},
  {"gl", &gainL, 0.3f, 1.5f}, {"gr", &gainR, 0.3f, 1.5f},
  {"enc", &encOn, 0, 1},    {"kv", &Kv, 0, 20},        {"kpos", &Kpos, 0, 10},
  {"kyaw", &Kyaw, 0, 100},  {"vfwd", &vFwd, 0, 3}, {"dff", &driveFF, 0, 150},     {"cpr", &encCpr, 100, 20000},
  {"asign", &angleSign, -1, 1}, {"csign", &controlSign, -1, 1},
  {"linv", &motorLInv, 0, 1},   {"rinv", &motorRInv, 0, 1},
  {"elsign", &encLSign, -1, 1}, {"ersign", &encRSign, -1, 1},
  {"axisx", &pitchX, 0, 1}
};
const int NPARAMS = sizeof(PARAMS) / sizeof(PARAMS[0]);

// =========================== KONSTANTA MPU6050 ==============================
#define MPU_ADDR      0x68
#define GYRO_LSB      65.5f      // LSB per deg/s pada range +-500 dps
#define ACCEL_LSB     16384.0f   // LSB per g pada range +-2 g

// PWM channel (ESP32 Arduino core 2.x), 1 channel per pin IN
#define CH_1 0
#define CH_2 1
#define CH_3 2
#define CH_4 3

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  #define PWM_ATTACH(pin, ch) ledcAttach(pin, PWM_FREQ, PWM_RES)
  #define PWM_WRITE(pin, ch, duty) ledcWrite(pin, duty)
#else
  #define PWM_ATTACH(pin, ch) do { ledcSetup(ch, PWM_FREQ, PWM_RES); ledcAttachPin(pin, ch); } while (0)
  #define PWM_WRITE(pin, ch, duty) ledcWrite(ch, duty)
#endif

// ============================== VARIABEL GLOBAL =============================
#if USE_WIFI
WebServer server(80);
#endif
#if USE_BT
BluetoothSerial SerialBT;
QueueHandle_t logQ = nullptr;
volatile bool cmdLatch = false;      // gerak dari huruf F/B/L/R: tetap jalan sampai S / putus
#endif
Preferences prefs;
esp_timer_handle_t ctrlTimer;
volatile bool tickFlag = false;

float gyroBias  = 0.0f;
volatile float dbgAccX = 0, dbgAccY = 0;   // sudut mentah tiap sumbu (hanya untuk tampilan diagnosa)
float angle     = 0.0f;
float spCurrent = 0.0f;
float iTerm     = 0.0f;
float lastOut   = 0.0f;
volatile bool active  = false;
volatile bool armed   = true;        // saklar kontrol keseimbangan dari web
unsigned long lastUs = 0, lastPlotMs = 0;

// perintah remote
volatile int   cmdDrive = 0;         // -1 mundur, 0 diam, +1 maju
volatile float cmdTilt  = 0.0f;
volatile float cmdTurn  = 0.0f;
volatile unsigned long lastCmdMs = 0;

// mode tes motor langsung dari web
volatile unsigned long testUntil = 0;
volatile int testL = 0, testR = 0;

// permintaan dari web yang dikerjakan di loop kontrol
volatile bool pendingRecal = false;
volatile bool zeroReq = false;
volatile int  trimState = 0;         // 0 diam, 1 tunggu 3 dtk, 2 mengukur 2 dtk
unsigned long trimT0 = 0;
float trimSum = 0; int trimN = 0;

// state loop encoder
float vMeas = 0, posRev = 0, diffRev = 0, posRef = 0, diffRef = 0;
float tiltCmd = 0, turnCorr = 0;
int32_t lastCL = 0, lastCR = 0, curCL = 0, curCR = 0;
volatile int encFault = 0;   // 0 = encoder OK, 1 = kiri putus, 2 = kanan putus
int   outerCnt = 0;
float outerDt = 0;

// log tuning di RAM (ring buffer). Nilai disimpan sebagai int16 berskala.
struct LogSample {
  uint32_t ms;
  int16_t ang, sp, acc;          // x100 (derajat)
  int16_t gyr, p, i, d;          // x10
  int16_t out;                   // x1 (PWM)
  int16_t v, pos;                // x100
  int16_t kp;                    // x10
  int16_t ki, kd, trim;          // x100
  uint8_t act;
};
LogSample *logBuf = nullptr;
int logCap = 0;
volatile int logHead = 0, logCount = 0;
volatile bool logFrozen = false;     // true saat sedang diunduh
portMUX_TYPE logMux = portMUX_INITIALIZER_UNLOCKED;
int logCnt = 0, logPost = 0;

// Ubah float ke int16 berskala untuk disimpan di log (dibatasi agar tidak overflow).
static inline int16_t q16(float x, float s) {
  x *= s;
  if (x > 32767.0f) x = 32767.0f;
  if (x < -32767.0f) x = -32767.0f;
  return (int16_t)lroundf(x);
}

// ============================ ENCODER (QUADRATURE) ==========================
volatile int32_t encRawL = 0, encRawR = 0;
volatile uint8_t prevL = 0, prevR = 0;
DRAM_ATTR static const int8_t QEM[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};

// Interrupt encoder kiri: decode quadrature, tambah/kurangi hitungan.
void IRAM_ATTR isrL() {
  uint8_t s = (digitalRead(PIN_ENC_L_A) << 1) | digitalRead(PIN_ENC_L_B);
  encRawL += QEM[(prevL << 2) | s];
  prevL = s;
}
// Interrupt encoder kanan: decode quadrature, tambah/kurangi hitungan.
void IRAM_ATTR isrR() {
  uint8_t s = (digitalRead(PIN_ENC_R_A) << 1) | digitalRead(PIN_ENC_R_B);
  encRawR += QEM[(prevR << 2) | s];
  prevR = s;
}

// Siapkan pin encoder dan pasang interrupt di kedua fase (A & B).
void encoderInit() {
  pinMode(PIN_ENC_L_A, INPUT_PULLUP); pinMode(PIN_ENC_L_B, INPUT_PULLUP);
  pinMode(PIN_ENC_R_A, INPUT_PULLUP); pinMode(PIN_ENC_R_B, INPUT_PULLUP);
  prevL = (digitalRead(PIN_ENC_L_A) << 1) | digitalRead(PIN_ENC_L_B);
  prevR = (digitalRead(PIN_ENC_R_A) << 1) | digitalRead(PIN_ENC_R_B);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_B), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_B), isrR, CHANGE);
}

// Baca hitungan kedua encoder (sudah dikali tanda: naik = roda maju).
void readEncoders(int32_t &l, int32_t &r) {
  noInterrupts();
  l = encRawL; r = encRawR;
  interrupts();
  l = (encLSign < 0) ? -l : l;
  r = (encRSign < 0) ? -r : r;
}

// Nol-kan hitungan encoder dan posisi acuan.
void zeroEncoders() {
  noInterrupts();
  encRawL = 0; encRawR = 0;
  interrupts();
  lastCL = lastCR = curCL = curCR = 0;
  posRef = 0; diffRef = 0; posRev = 0; diffRev = 0; vMeas = 0;
}

// ================================= MOTOR ====================================
// Siapkan PWM di 4 pin IN driver L298N, motor berhenti.
void motorInit() {
  PWM_ATTACH(PIN_IN1, CH_1);
  PWM_ATTACH(PIN_IN2, CH_2);
  PWM_ATTACH(PIN_IN3, CH_3);
  PWM_ATTACH(PIN_IN4, CH_4);
  PWM_WRITE(PIN_IN1, CH_1, 0);
  PWM_WRITE(PIN_IN2, CH_2, 0);
  PWM_WRITE(PIN_IN3, CH_3, 0);
  PWM_WRITE(PIN_IN4, CH_4, 0);
}

// PWM mentah ke satu motor (-255..255, + = maju), tanpa gain/deadzone.
void motorRaw(bool left, int p) {
  p = constrain(p, -255, 255);
  if ((left ? motorLInv : motorRInv) > 0.5f) p = -p;
  bool fwd = (p >= 0);
  int pwm = abs(p);
  if (left) {
    PWM_WRITE(PIN_IN1, CH_1, fwd ? pwm : 0);
    PWM_WRITE(PIN_IN2, CH_2, fwd ? 0 : pwm);
  } else {
    PWM_WRITE(PIN_IN3, CH_3, fwd ? pwm : 0);
    PWM_WRITE(PIN_IN4, CH_4, fwd ? 0 : pwm);
  }
}

// PWM ke motor dengan gain + kompensasi deadzone (dipakai kontrol).
void setMotor(bool left, float v) {
  v *= left ? gainL : gainR;
  v = constrain(v, -255.0f, 255.0f);
  int pwm = 0;
  if (fabsf(v) > 1.0f) {
    int dz = (int)(left ? dzL : dzR);
    pwm = dz + (int)(fabsf(v) * (255 - dz) / 255.0f);   // 0..255 -> DEADZONE..255
    if (pwm > (int)maxPwm) pwm = (int)maxPwm;            // batas kecepatan maksimum
  }
  motorRaw(left, v >= 0 ? pwm : -pwm);
}

// Hentikan kedua motor.
void stopMotors() {
  motorRaw(true, 0);
  motorRaw(false, 0);
}

// ================================== MPU6050 =================================
// Tulis satu register MPU6050 lewat I2C.
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

// Bangunkan MPU6050, atur filter 42 Hz, gyro +-500 dps, accel +-2 g.
void mpuInit() {
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  mpuWrite(0x6B, 0x00);   // PWR_MGMT_1: bangunkan sensor
  delay(100);
  mpuWrite(0x19, 0x00);   // SMPLRT_DIV
  mpuWrite(0x1A, 0x03);   // CONFIG: low-pass filter bawaan ~42 Hz
  mpuWrite(0x1B, 0x08);   // GYRO_CONFIG: +-500 dps
  mpuWrite(0x1C, 0x00);   // ACCEL_CONFIG: +-2 g
}

// Baca accel & gyro, hitung sudut accel dan laju gyro di sumbu tilt.
bool mpuRead(float &accAngle, float &gyroRate) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) != 14) return false;

  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();                         // suhu (diabaikan)
  int16_t gx = (Wire.read() << 8) | Wire.read();
  int16_t gy = (Wire.read() << 8) | Wire.read();
  int16_t gz = (Wire.read() << 8) | Wire.read();
  (void)gz;

  float fax = ax / ACCEL_LSB, fay = ay / ACCEL_LSB, faz = az / ACCEL_LSB;
  dbgAccX = atan2f(fay, faz) * RAD_TO_DEG;      // putaran di sekitar sumbu X sensor
  dbgAccY = atan2f(-fax, faz) * RAD_TO_DEG;     // putaran di sekitar sumbu Y sensor
  if (pitchX > 0.5f) {
    accAngle = atan2f(fay, faz) * RAD_TO_DEG;
    gyroRate = gx / GYRO_LSB;
  } else {
    accAngle = atan2f(-fax, faz) * RAD_TO_DEG;
    gyroRate = gy / GYRO_LSB;
  }
  accAngle *= angleSign;
  gyroRate *= angleSign;
  return true;
}

// Ukur bias gyro saat robot diam (rata-rata 400 sampel).
void calibrateGyro() {
  const int N = 400;
  float sum = 0, a, g;
  for (int i = 0; i < N; i++) {
    if (mpuRead(a, g)) sum += g;
    delay(3);
  }
  gyroBias = sum / N;
}

// =========================== PARAMETER & MEMORI =============================
// Cari parameter berdasarkan nama (kp, ki, trim, ...).
Param *findParam(const char *k) {
  for (int i = 0; i < NPARAMS; i++) if (!strcmp(PARAMS[i].key, k)) return &PARAMS[i];
  return nullptr;
}

// Set nilai parameter (dibatasi min/maks) dan reset state terkait.
void applyParam(Param *p, float v) {
  v = constrain(v, p->lo, p->hi);
  float *q = p->ptr;
  if (q == &angleSign || q == &controlSign || q == &encLSign || q == &encRSign) v = (v < 0) ? -1.0f : 1.0f;
  else if (q == &motorLInv || q == &motorRInv || q == &encOn || q == &pitchX)   v = (v > 0.5f) ? 1.0f : 0.0f;
  *q = v;
  if (q == &pitchX || q == &angleSign) pendingRecal = true;   // bias gyro perlu dihitung ulang
  if (q == &encOn) { tiltCmd = 0; turnCorr = 0; }
  if (q == &Ki) iTerm = 0;
}

// Muat parameter tersimpan dari memori flash (NVS).
void loadParams() {
  prefs.begin("sbr", false);
  for (int i = 0; i < NPARAMS; i++) *PARAMS[i].ptr = prefs.getFloat(PARAMS[i].key, *PARAMS[i].ptr);
  prefs.end();
#if FORCE_AXIS_FROM_CODE
  pitchX    = (TILT_AXIS == 'X') ? 1.0f : 0.0f;   // sumbu & tanda sudut selalu dari #define di atas
  angleSign = (float)TILT_SIGN;
#endif
  // normalisasi nilai yang mungkin rusak
  for (int i = 0; i < NPARAMS; i++) applyParam(&PARAMS[i], *PARAMS[i].ptr);
  pendingRecal = false;
}

// Simpan semua parameter ke memori flash.
bool saveParams() {
  if (active) return false;            // jangan menulis flash saat robot menyeimbang
  prefs.begin("sbr", false);
  for (int i = 0; i < NPARAMS; i++) prefs.putFloat(PARAMS[i].key, *PARAMS[i].ptr);
  prefs.end();
  return true;
}

// Hapus parameter tersimpan (kembali ke default).
void clearSavedParams() {
  prefs.begin("sbr", false);
  prefs.clear();
  prefs.end();
}

#if USE_WIFI
// ================================ WEB UI ====================================
// Halaman web (HTML + CSS + JS) yang dikirim ke HP/laptop.
static const char INDEX_HTML[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="id"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<meta name="theme-color" content="#0d2f85">
<title>SBR Kelompok 5</title>
<style>
:root{--bg:#07142e;--card:#102760;--card2:#18367f;--line:#2a4ca3;--fg:#eaf1ff;--mut:#8fa6d6;--blue:#2f6bff;--yel:#ffc933;--ok:#4ade80;--bad:#ff6b6b}
*{box-sizing:border-box}
html{-webkit-tap-highlight-color:transparent}
body{margin:0;background:var(--bg);color:var(--fg);font:15px system-ui,-apple-system,Segoe UI,Roboto,sans-serif;-webkit-touch-callout:none;padding-bottom:88px}
.wrap{max-width:560px;margin:0 auto;padding:0 12px}

/* ---- header (selalu terlihat) ---- */
header{position:sticky;top:0;z-index:10;background:linear-gradient(180deg,#1648c9,#0d2f85);border-bottom:3px solid var(--yel);box-shadow:0 4px 14px rgba(0,0,0,.35)}
header .wrap{padding-top:10px;padding-bottom:10px}
.brand{display:flex;justify-content:space-between;align-items:center}
.brand b{font-size:16px;color:var(--yel);letter-spacing:.3px}
.brand small{display:block;color:#bcd0ff;font-size:11px}
.stats{display:grid;grid-template-columns:1fr 1.4fr 1fr;gap:8px;margin-top:8px}
.stat{background:rgba(7,20,46,.45);border-radius:10px;padding:6px 8px;min-width:0}
.stat .k{font-size:11px;color:#bcd0ff;margin-bottom:2px}
.stat .v{font-size:19px;font-weight:700;color:#fff;white-space:nowrap}
#ang{color:var(--yel);font-size:22px}
.hint{font-size:12px;color:var(--yel);margin-top:6px}
.hint:empty{display:none}

/* ---- tab & kartu ---- */
.tab{display:none;padding-top:12px}
.tab.on{display:block}
.card{background:var(--card);border:1px solid var(--line);border-radius:14px;padding:14px;margin-bottom:12px}
h3{margin:0 0 10px;font-size:13px;color:var(--yel);text-transform:uppercase;letter-spacing:.7px;display:flex;align-items:center;gap:8px}
h3:before{content:"";width:4px;height:14px;border-radius:2px;background:var(--yel)}
.mut{color:var(--mut);font-size:12px;line-height:1.45}
.chip{display:inline-block;padding:3px 10px;border-radius:99px;font-size:12px;font-weight:700;background:#24428a;color:#cfe0ff}
.chip.ok{background:#0f3b2a;color:var(--ok)}.chip.bad{background:#4a1d27;color:var(--bad)}.chip.warn{background:#4a3a0b;color:var(--yel)}

/* ---- baris input & tombol ---- */
.row{display:flex;align-items:center;gap:6px;padding:7px 0;border-top:1px solid rgba(42,76,163,.45)}
.row:first-of-type{border-top:0}
.row label{flex:1;font-size:13px;line-height:1.3}
.row input[type=number]{width:84px;padding:8px;border-radius:9px;border:1px solid var(--line);background:var(--bg);color:var(--yel);font-size:15px;font-weight:600;text-align:center}
button{font:inherit;color:var(--fg);background:var(--card2);border:1px solid var(--line);border-radius:10px;padding:10px 12px}
button:active{background:var(--blue)}
button.s{width:38px;padding:8px 0;font-size:18px}
button.tg{min-width:58px;background:#0a1d4d;color:var(--yel);font-weight:700}
button.tg.on{background:var(--yel);border-color:var(--yel);color:#1a1300}
button.pri{background:var(--yel);border-color:var(--yel);color:#1a1300;font-weight:700}
button.pri:active{background:#ffe08a}
button.dng{background:#3a1626;border-color:#7a2b45;color:#ffb3b3}
a.lnk{display:block;text-align:center;text-decoration:none;font:inherit;color:#1a1300;font-weight:700;background:var(--yel);border-radius:10px;padding:10px 12px}
.btns{display:grid;grid-template-columns:1fr 1fr;gap:8px}
.btns .full{grid-column:span 2}
.sp{margin-top:10px}
input[type=range]{width:100%;height:30px;accent-color:var(--yel)}

/* ---- tombol arah ---- */
.dpad{display:grid;grid-template-columns:1fr 1fr 1fr;grid-template-areas:". u ." "l c r" ". d .";gap:8px;margin:2px 0 4px}
.pad{height:70px;font-size:26px;touch-action:none;-webkit-user-select:none;user-select:none;background:#1e4fd6;border-color:#3d6bff;color:var(--yel)}
.pad:active{background:#3d7bff}
.pad.stop{background:#d64545;border-color:#ff7b7b;color:#fff}

pre{margin:0;white-space:pre-wrap;font-size:12px;color:#b9c9ee;background:var(--bg);border-radius:10px;padding:10px;max-height:260px;overflow:auto}

/* ---- navigasi bawah & toast ---- */
#nav{position:fixed;left:0;right:0;bottom:0;z-index:10;display:flex;background:#0a1f55;border-top:3px solid var(--yel);padding-bottom:env(safe-area-inset-bottom)}
#nav button{flex:1;background:none;border:0;border-radius:0;color:var(--mut);display:flex;flex-direction:column;align-items:center;gap:3px;font-size:11px;font-weight:600;padding:8px 0}
#nav button.on{color:var(--yel)}
#nav svg{width:22px;height:22px;fill:none;stroke:currentColor;stroke-width:2;stroke-linecap:round;stroke-linejoin:round}
#toast{position:fixed;left:50%;bottom:92px;transform:translateX(-50%);max-width:90%;background:var(--yel);color:#1a1300;font-size:13px;font-weight:600;padding:9px 16px;border-radius:99px;box-shadow:0 4px 14px rgba(0,0,0,.4);opacity:0;pointer-events:none;transition:opacity .2s;z-index:20;text-align:center}
#toast.show{opacity:1}
</style></head><body>

<header><div class="wrap">
<div class="brand"><div><b>SBR Kelompok 5</b><small>Self-Balancing Robot</small></div><span id="conn" class="chip bad">PUTUS</span></div>
<div class="stats">
<div class="stat"><div class="k">Sudut</div><div class="v" id="ang">-</div></div>
<div class="stat"><div class="k">Status</div><div class="v"><span id="state" class="chip">-</span></div></div>
<div class="stat"><div class="k">Kecepatan</div><div class="v" id="vel">-</div></div></div>
<div class="hint" id="tsmsg"></div>
</div></header>

<div class="wrap">

<!-- ================= TAB 1: KENDALI ================= -->
<section class="tab on" id="tab_drive">
<div class="card"><h3>Arah gerak (tahan tombol)</h3>
<div class="dpad">
<button class="pad" data-k="F" style="grid-area:u">&#9650;</button>
<button class="pad" data-k="L" style="grid-area:l">&#9664;</button>
<button class="pad stop" id="stop" style="grid-area:c">&#9632;</button>
<button class="pad" data-k="R" style="grid-area:r">&#9654;</button>
<button class="pad" data-k="B" style="grid-area:d">&#9660;</button></div></div>

<div class="card"><h3>Kecepatan</h3>
<div class="mut">Maju / mundur: <b id="spv">-</b></div><input type="range" id="spd" min="0" max="100" step="5">
<div class="mut sp">Belok: <b id="tnv">-</b></div><input type="range" id="tns" min="0" max="100" step="5"></div>

<div class="card"><h3>Keseimbangan</h3>
<div class="row"><label>Kontrol keseimbangan</label><button class="tg" id="arm">ON</button></div>
<div class="mut">Robot aktif saat ditegakkan dalam &plusmn;3&deg; dari trim. Jatuh &gt;17&deg; = motor mati.</div></div>
</section>

<!-- ================= TAB 2: TUNING ================= -->
<section class="tab" id="tab_tune">
<div id="groups"></div>
<div class="card"><h3>Memori</h3><div class="btns">
<button class="pri full" id="save">Simpan ke memori</button>
<button id="reload">Muat ulang nilai</button>
<button class="dng" id="reset">Reset default</button></div>
<div class="mut sp">Nilai yang diubah di sini langsung dipakai robot, tetapi hilang saat dimatikan kalau belum disimpan. Simpan hanya bisa saat robot tidak sedang menyeimbang.</div></div>
</section>

<!-- ================= TAB 3: SETUP ================= -->
<section class="tab" id="tab_setup">
<div class="card"><h3>Kalibrasi sensor</h3><div class="btns">
<button id="trimcap" class="full">Ukur trim (tahan tegak)</button>
<button id="recal">Kalibrasi gyro (diam)</button>
<button id="zero">Nol-kan encoder</button></div>
<div class="mut sp">Ukur trim: tekan, lalu tahan robot seimbang dan DIAM (3 dtk tunggu + 2 dtk ukur).</div></div>

<div class="card"><h3>Tes motor &amp; deadzone (roda DIANGKAT)</h3>
<div class="mut">PWM kiri: <b id="slv">0</b></div><input type="range" id="sl" min="-255" max="255" value="0">
<div class="mut sp">PWM kanan: <b id="srv">0</b></div><input type="range" id="sr" min="-255" max="255" value="0">
<div class="btns sp"><button id="mstop" class="dng">Stop motor tes</button><button id="adz" class="pri">Deadzone otomatis</button>
<button id="adzx" class="full">Batal deadzone otomatis</button></div>
<div class="mut sp">Urutan: (1) pastikan roda berputar MAJU saat PWM positif; kalau terbalik ketuk "Balik motor" di kartu Arah &amp; mode di bawah. (2) jalankan deadzone otomatis; ia juga mengoreksi tanda encoder. (3) Simpan di tab Tuning.</div></div>

<div id="toggles"></div>
</section>

<!-- ================= TAB 4: DATA ================= -->
<section class="tab" id="tab_data">
<div class="card"><h3>Sensor</h3>
<div class="mut" id="cnt"></div>
<div class="mut" id="raw" style="margin-top:6px;white-space:pre-line"></div></div>

<div class="card"><h3>Log tuning</h3>
<div class="mut" id="logn"></div>
<div class="btns sp"><a class="lnk" href="/log.csv" download="sbr_log.csv">Unduh log</a>
<button class="dng" id="logclr">Hapus log</button></div></div>

<div class="card"><h3>Catatan</h3><pre id="log"></pre></div>
</section>

</div>

<div id="toast"></div>
<nav id="nav">
<button class="on" data-t="drive"><svg viewBox="0 0 24 24"><path d="M9 3h6v6h6v6h-6v6H9v-6H3V9h6z"/></svg>Kendali</button>
<button data-t="tune"><svg viewBox="0 0 24 24"><path d="M4 7h10M18 7h2M4 17h4M12 17h8"/><circle cx="16" cy="7" r="2"/><circle cx="10" cy="17" r="2"/></svg>Tuning</button>
<button data-t="setup"><svg viewBox="0 0 24 24"><circle cx="12" cy="12" r="3"/><path d="M12 2v3M12 19v3M2 12h3M19 12h3M4.9 4.9L7 7M17 17l2.1 2.1M4.9 19.1L7 17M17 7l2.1-2.1"/></svg>Setup</button>
<button data-t="data"><svg viewBox="0 0 24 24"><path d="M5 20V11M12 20V4M19 20v-6M3 21h18"/></svg>Data</button>
</nav>

<script>
(function(){
const $=id=>document.getElementById(id);
const sleep=ms=>new Promise(r=>setTimeout(r,ms));
async function api(p){try{const r=await fetch(p,{cache:'no-store'});return await r.text();}catch(e){return null;}}
async function jget(p){const t=await api(p);if(t===null)return null;try{return JSON.parse(t);}catch(e){return null;}}
const logEl=$('log');let tt=null;
function toast(s){const t=$('toast');t.textContent=s;t.classList.add('show');clearTimeout(tt);tt=setTimeout(function(){t.classList.remove('show');},3500);}
function log(s){logEl.textContent=s+'\n'+logEl.textContent.slice(0,3000);toast(s);}
let P={};
const GROUPS=[
['Seimbang (PID sudut)',[['kp','Kp',1],['ki','Ki',0.1],['kd','Kd',0.1],['trim','Trim / sudut seimbang (°)',0.1],['alpha','Filter gyro alpha (0.98-0.998)',0.001]]],
['Motor',[['dzl','Deadzone kiri',1],['dzr','Deadzone kanan',1],['gl','Gain kiri',0.01],['gr','Gain kanan',0.01],['mpwm','PWM maksimum (batas kecepatan)',10],['turn','Kekuatan belok',5],['ftilt','Condong F/B tanpa encoder (°)',0.5],['dff','Dorongan roda saat maju/mundur (PWM, 0=mati)',5]]],
['Encoder (loop luar)',[['kv','Kv: gain kecepatan',0.1],['kpos','Kpos: kunci posisi',0.05],['kyaw','Kyaw: koreksi lurus',1],['vfwd','Kecepatan maju (rev/s)',0.1],['cpr','CPR (hitungan/putaran roda)',10]]]
];
const TOGS=[['enc','Loop encoder ON/OFF'],['axisx','Sumbu pitch: 1=X, 0=Y'],['asign','Tanda sudut (±1)'],['csign','Tanda kontrol (±1)'],['linv','Balik motor kiri'],['rinv','Balik motor kanan'],['elsign','Tanda encoder kiri'],['ersign','Tanda encoder kanan']];
function fmt(v){return (Math.round(v*1000)/1000).toString();}
function refresh(k){const i=$('in_'+k);if(i&&document.activeElement!==i)i.value=fmt(P[k]);const b=$('tg_'+k);if(b)b.textContent=fmt(P[k]);}
async function setP(k,v){const t=await api('/set?k='+k+'&v='+encodeURIComponent(v));if(t!==null){P[k]=parseFloat(t);refresh(k);syncSpeed();}else{log('gagal kirim '+k);}}
function build(){
 const box=$('groups');
 GROUPS.forEach(function(g){
  const c=document.createElement('div');c.className='card';c.innerHTML='<h3>'+g[0]+'</h3>';
  g[1].forEach(function(it){
   const k=it[0],lab=it[1],st=it[2];
   const r=document.createElement('div');r.className='row';
   r.innerHTML='<label>'+lab+'</label><button class="s" data-d="-1">−</button><input id="in_'+k+'" type="number" step="'+st+'"><button class="s" data-d="1">+</button>';
   const inp=r.querySelector('input');
   r.querySelectorAll('button').forEach(function(b){b.onclick=function(){const v=(parseFloat(inp.value)||0)+parseFloat(b.dataset.d)*st;inp.value=fmt(v);setP(k,inp.value);};});
   inp.onchange=function(){setP(k,inp.value);};
   c.appendChild(r);
  });
  box.appendChild(c);
 });
 const tc=document.createElement('div');tc.className='card';tc.innerHTML='<h3>Arah &amp; mode (ketuk untuk balik)</h3>';
 TOGS.forEach(function(it){
  const k=it[0];
  const r=document.createElement('div');r.className='row';
  r.innerHTML='<label>'+it[1]+'</label><button class="tg" id="tg_'+k+'">?</button>';
  r.querySelector('button').onclick=function(){const v=P[k];const nv=(k==='asign'||k==='csign'||k==='elsign'||k==='ersign')?-v:1-v;setP(k,nv);};
  tc.appendChild(r);
 });
 $('toggles').appendChild(tc);
}
async function loadParams(){const j=await jget('/params');if(j){P=j;Object.keys(P).forEach(refresh);syncSpeed();}}

// ---- slider kecepatan (0-100 %) ----
// Encoder OFF: kecepatan = sudut condong ftilt (0..6 deg). Encoder ON: target vfwd (0..2 rev/s).
const FT_MAX=4,VF_PER_DEG=0.2,TN_MAX=150;
// slider kecepatan: condong saat jalan (ftilt) + batas kecepatan encoder (vfwd = ftilt x 0,2)
function spKey(){return 'ftilt';}
function spMax(){return FT_MAX;}
function spLabel(){return $('spd').value+'%  ('+fmt(P.ftilt)+'° condong'+(P.enc>0.5?', maks '+fmt(P.vfwd)+' rev/s':'')+')';}
function syncSpeed(){
 if(document.activeElement!==$('spd')&&P[spKey()]!==undefined)$('spd').value=Math.round(Math.min(100,P[spKey()]/spMax()*100));
 if(document.activeElement!==$('tns')&&P.turn!==undefined)$('tns').value=Math.round(Math.min(100,P.turn/TN_MAX*100));
 $('spv').textContent=spLabel();$('tnv').textContent=$('tns').value+'%  ('+fmt(P.turn)+' PWM)';
}
$('spd').oninput=function(){const k=spKey();P[k]=+$('spd').value/100*spMax();$('spv').textContent=spLabel();};
$('spd').onchange=async function(){const ft=+$('spd').value/100*FT_MAX;await setP('ftilt',ft.toFixed(2));await setP('vfwd',Math.max(0.1,ft*VF_PER_DEG).toFixed(2));syncSpeed();log('Kecepatan '+$('spd').value+'% (tekan Simpan agar tidak hilang)');};
$('tns').oninput=function(){P.turn=+$('tns').value/100*TN_MAX;$('tnv').textContent=$('tns').value+'%  ('+fmt(P.turn)+' PWM)';};
$('tns').onchange=async function(){await setP('turn',(+$('tns').value/100*TN_MAX).toFixed(0));syncSpeed();log('Belok '+$('tns').value+'% (tekan Simpan agar tidak hilang)');};

let lastTs=0;
async function poll(){
 const s=await jget('/status');
 if(!s){$('conn').textContent='PUTUS';$('conn').className='chip bad';return;}
 $('conn').textContent='TERHUBUNG';$('conn').className='chip ok';
 $('ang').textContent=s.a.toFixed(1)+'°';
 const st=$('state');st.textContent=!s.arm?'KONTROL OFF':(s.act?'AKTIF':'MENUNGGU TEGAK');st.className='chip '+(s.act?'ok':'warn');
 $('vel').textContent=s.v.toFixed(2)+' rev/s';
 $('raw').textContent='Sudut mentah:  X '+s.rx.toFixed(1)+'°   |   Y '+s.ry.toFixed(1)+'°'+'\nSumbu tilt dipakai: '+(s.pa?'X':'Y')+'   tanda sudut: '+(s.sg>0?'+':'-')+(s.fx?'   (dikunci dari kode)':'');
 $('logn').textContent='Log tersimpan: '+(s.ln/50).toFixed(1)+' dtk saat AKTIF (maks '+(s.lc/50).toFixed(0)+' dtk, yang lama tertimpa)';
 $('cnt').textContent='Encoder  L '+s.cl+'  |  R '+s.cr+'   (trim '+s.tr.toFixed(2)+')';
 $('tsmsg').textContent=s.ts===1?'Tahan robot seimbang... (menunggu 3 dtk)':(s.ts===2?'Mengukur... jangan bergerak':'');
 $('arm').textContent=s.arm?'ON':'OFF';$('arm').className='tg'+(s.arm?' on':'');
 if(lastTs===2&&s.ts===0){loadParams();log('Trim terukur: '+s.tr.toFixed(2)+' (ingat Simpan)');}
 lastTs=s.ts;
}

// ---- tombol kendali ----
const held=new Set();let hb=null;
function dirs(){return [(held.has('F')?1:0)-(held.has('B')?1:0),(held.has('L')?1:0)-(held.has('R')?1:0)];}
function sendDrive(){const d=dirs();api('/drive?d='+d[0]+'&t='+d[1]);}
function press(k){held.add(k);sendDrive();if(!hb)hb=setInterval(sendDrive,150);}
function release(k){held.delete(k);sendDrive();if(held.size===0&&hb){clearInterval(hb);hb=null;}}
document.querySelectorAll('.pad[data-k]').forEach(function(b){
 const k=b.dataset.k;
 b.addEventListener('pointerdown',function(e){e.preventDefault();try{b.setPointerCapture(e.pointerId);}catch(x){}press(k);});
 ['pointerup','pointercancel'].forEach(function(ev){b.addEventListener(ev,function(){release(k);});});
 b.addEventListener('contextmenu',function(e){e.preventDefault();});
});
$('stop').onclick=function(){held.clear();if(hb){clearInterval(hb);hb=null;}api('/drive?d=0&t=0');};
$('arm').onclick=function(){api('/arm?v='+($('arm').textContent==='ON'?0:1));};

// ---- tes motor ----
let tl=0,tr=0,tm=null;
function sendMotor(){api('/motor?l='+tl+'&r='+tr);}
function setTest(l,r){tl=l;tr=r;sendMotor();if((l||r)&&!tm){tm=setInterval(sendMotor,300);}if(!l&&!r&&tm){clearInterval(tm);tm=null;}}
function sliders(){$('slv').textContent=$('sl').value;$('srv').textContent=$('sr').value;setTest(+$('sl').value,+$('sr').value);}
$('sl').oninput=sliders;$('sr').oninput=sliders;
$('mstop').onclick=function(){$('sl').value=0;$('sr').value=0;sliders();};

// ---- deadzone otomatis ----
let abort=false;
async function autoDZ(){
 abort=false;
 log('Deadzone otomatis dimulai. Roda harus DIANGKAT. Pastikan roda berputar MAJU untuk PWM positif.');
 const out={};
 for(const dir of [1,-1]){
  for(const m of ['L','R']){
   setTest(0,0);await sleep(600);
   let found=-1,sgn=0;
   for(let p=0;p<=255&&!abort;p++){
    const s0=await jget('/status');if(!s0){log('koneksi putus');setTest(0,0);return;}
    setTest(m==='L'?dir*p:0,m==='R'?dir*p:0);
    await sleep(280);
    const s1=await jget('/status');if(!s1){log('koneksi putus');setTest(0,0);return;}
    const d=(m==='L')?(s1.cl-s0.cl):(s1.cr-s0.cr);
    if(Math.abs(d)>=8){found=p;sgn=(d*dir>0)?1:-1;break;}
   }
   setTest(0,0);
   if(abort){log('Dibatalkan.');return;}
   const nm=(m==='L')?'KIRI':'KANAN',dn=(dir>0)?'maju':'mundur';
   if(found<0){log(nm+' '+dn+': TIDAK bergerak sampai PWM 255 -> cek hardware');}
   else{
    out[m+dir]=found;
    log(nm+' '+dn+': mulai bergerak di PWM '+found+(sgn>0?'  (encoder OK)':'  (encoder TERBALIK -> tanda dibalik)'));
    if(sgn<0){const k=(m==='L')?'elsign':'ersign';await setP(k,-P[k]);}
   }
   await sleep(700);
  }
 }
 if(out.L1!==undefined)await setP('dzl',out.L1+3);
 if(out.R1!==undefined)await setP('dzr',out.R1+3);
 log('Selesai. Deadzone diisi dari hasil MAJU + 3. Tekan "Simpan ke memori".');
}
$('adz').onclick=autoDZ;
$('adzx').onclick=function(){abort=true;setTest(0,0);};

// ---- aksi ----
$('save').onclick=async function(){const t=await api('/save');log(t==='ok'?'Tersimpan ke memori.':(t==='busy'?'Gagal: robot sedang aktif menyeimbang. Rebahkan/matikan kontrol lalu simpan.':'Gagal terhubung.'));};
$('reset').onclick=async function(){if(confirm('Hapus semua nilai tersimpan dan kembali ke default kode? Robot akan restart.')){await api('/reset');log('Reset. Robot restart, sambungkan ulang WiFi.');}};
$('trimcap').onclick=function(){api('/trimcap');log('Tahan robot seimbang dan diam...');};
$('recal').onclick=function(){api('/recal');log('Kalibrasi gyro: jangan gerakkan robot 2 detik.');};
$('zero').onclick=function(){api('/zero');log('Encoder di-nol-kan.');};
$('reload').onclick=function(){loadParams();log('Nilai dimuat ulang.');};
$('logclr').onclick=function(){if(confirm('Hapus log tuning yang tersimpan?')){api('/logclear');log('Log dihapus.');}};

// ---- navigasi tab ----
function show(t){
 document.querySelectorAll('.tab').forEach(function(x){x.classList.toggle('on',x.id==='tab_'+t);});
 document.querySelectorAll('#nav button').forEach(function(b){b.classList.toggle('on',b.dataset.t===t);});
 window.scrollTo(0,0);
}
document.querySelectorAll('#nav button').forEach(function(b){b.onclick=function(){show(b.dataset.t);};});

build();loadParams();setInterval(poll,350);poll();
})();
</script>
</body></html>)HTML";

// =============================== HANDLER WEB ================================
// Kirim halaman web.
void hRoot()   { server.send_P(200, "text/html", INDEX_HTML); }

// API /status: sudut, status aktif, kecepatan, dll (JSON).
void hStatus() {
  int32_t l, r;
  readEncoders(l, r);
  char b[420];
  snprintf(b, sizeof(b),
           "{\"a\":%.2f,\"act\":%d,\"arm\":%d,\"v\":%.2f,\"pos\":%.2f,\"cl\":%ld,\"cr\":%ld,"
           "\"sp\":%.2f,\"ts\":%d,\"tr\":%.2f,\"out\":%.0f,\"rx\":%.1f,\"ry\":%.1f,\"pa\":%d,\"sg\":%d,\"fx\":%d,\"ln\":%d,\"lc\":%d}",
           angle, active ? 1 : 0, armed ? 1 : 0, vMeas, posRev, (long)l, (long)r,
           spCurrent, (int)trimState, trimAngle, lastOut, (float)dbgAccX, (float)dbgAccY,
           pitchX > 0.5f ? 1 : 0, angleSign > 0 ? 1 : -1, FORCE_AXIS_FROM_CODE,
           (int)logCount, logCap);
  server.send(200, "application/json", b);
}

// API /params: semua nilai parameter (JSON).
void hParams() {
  String j = "{";
  char t[48];
  for (int i = 0; i < NPARAMS; i++) {
    snprintf(t, sizeof(t), "%s\"%s\":%.4f", i ? "," : "", PARAMS[i].key, *PARAMS[i].ptr);
    j += t;
  }
  j += "}";
  server.send(200, "application/json", j);
}

// API /set: ubah satu parameter (langsung dipakai, belum disimpan).
void hSet() {
  Param *p = findParam(server.arg("k").c_str());
  if (!p) { server.send(404, "text/plain", "?"); return; }
  applyParam(p, server.arg("v").toFloat());
  char t[24];
  snprintf(t, sizeof(t), "%.4f", *p->ptr);
  server.send(200, "text/plain", t);
}

// API /drive: perintah gerak maju/mundur/belok dari tombol.
void hDrive() {
  int d = constrain(server.arg("d").toInt(), -1, 1);
  int t = constrain(server.arg("t").toInt(), -1, 1);
  cmdDrive = d;
  cmdTilt  = d * fwdTilt;
  cmdTurn  = t * turnPwm;       // t=+1 -> belok kiri
  lastCmdMs = millis();
  server.send(200, "text/plain", "ok");
}

// API /motor: tes PWM motor langsung (roda diangkat).
void hMotor() {
  testL = constrain(server.arg("l").toInt(), -255, 255);
  testR = constrain(server.arg("r").toInt(), -255, 255);
  testUntil = millis() + 800;
  server.send(200, "text/plain", "ok");
}

// API tombol: /arm ON-OFF, /save simpan, /zero nol-kan encoder, /recal kalibrasi gyro, /trimcap ukur trim, /reset hapus memori.
void hArm()    { armed = (server.arg("v").toInt() != 0); if (!armed) stopMotors(); server.send(200, "text/plain", "ok"); }
void hSave()   { server.send(200, "text/plain", saveParams() ? "ok" : "busy"); }
void hZero()   { zeroReq = true; server.send(200, "text/plain", "ok"); }
void hRecal()  { pendingRecal = true; server.send(200, "text/plain", "ok"); }
void hTrim()   { trimT0 = millis(); trimState = 1; server.send(200, "text/plain", "ok"); }
void hReset()  { clearSavedParams(); server.send(200, "text/plain", "ok"); delay(300); ESP.restart(); }

// Task web server (jalan di core 0, terpisah dari loop kontrol).
void webTask(void *arg) {
  for (;;) {
    server.handleClient();
    vTaskDelay(1);
  }
}

// ============================ LOG TUNING ====================================
// API /log.csv: kirim isi log tuning (perekaman dibekukan sebentar).
void hLog() {
  if (!logBuf) { server.send(500, "text/plain", "log tidak tersedia"); return; }
  portENTER_CRITICAL(&logMux);
  logFrozen = true;
  int head = logHead, cnt = logCount;
  portEXIT_CRITICAL(&logMux);

  server.sendHeader("Content-Disposition", "attachment; filename=\"sbr_log.csv\"");
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/csv", "");
  String buf;
  buf.reserve(2048);
  buf += "0,H,P,kp,ki,kd,trim,dzl,dzr,mpwm,gl,gr,enc,kv,kpos,axis,asign,csign,arm\n";
  buf += "0,H,D,ms,act,ang,sp,acc,gyr,p,i,d,out,v,pos\n";

  int start = (head - cnt + logCap) % logCap;
  int16_t pk = INT16_MIN, pi = 0, pd = 0, pt = 0;
  char line[200];
  for (int k = 0; k < cnt; k++) {
    const LogSample &s = logBuf[(start + k) % logCap];
    float t = s.ms / 1000.0f;
    if (s.kp != pk || s.ki != pi || s.kd != pd || s.trim != pt) {
      pk = s.kp; pi = s.ki; pd = s.kd; pt = s.trim;
      snprintf(line, sizeof(line),
        "%.3f,P,%.1f,%.2f,%.2f,%.2f,%.0f,%.0f,%.0f,%.2f,%.2f,%.0f,%.2f,%.2f,%c,%d,%d,%d\n",
        t, s.kp / 10.0f, s.ki / 100.0f, s.kd / 100.0f, s.trim / 100.0f,
        dzL, dzR, maxPwm, gainL, gainR, encOn, Kv, Kpos,
        pitchX > 0.5f ? 'X' : 'Y', angleSign > 0 ? 1 : -1, controlSign > 0 ? 1 : -1, armed ? 1 : 0);
      buf += line;
    }
    snprintf(line, sizeof(line), "%.3f,D,%lu,%u,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%d,%.2f,%.2f\n",
             t, (unsigned long)s.ms, s.act, s.ang / 100.0f, s.sp / 100.0f, s.acc / 100.0f,
             s.gyr / 10.0f, s.p / 10.0f, s.i / 10.0f, s.d / 10.0f, (int)s.out,
             s.v / 100.0f, s.pos / 100.0f);
    buf += line;
    if (buf.length() > 1800) { server.sendContent(buf); buf = ""; }
  }
  if (buf.length()) server.sendContent(buf);
  server.sendContent("");               // akhir data (chunked)
  logFrozen = false;
}

// API /logclear: kosongkan log tuning.
void hLogClear() {
  portENTER_CRITICAL(&logMux);
  logHead = 0; logCount = 0;
  portEXIT_CRITICAL(&logMux);
  server.send(200, "text/plain", "ok");
}
#endif  // USE_WIFI

// Siapkan memori log (buffer RAM untuk WiFi, antrian untuk Bluetooth).
void logAlloc() {
#if USE_WIFI
  for (int cap = LOG_CAP; cap >= 250 && !logBuf; cap /= 2) {
    logBuf = (LogSample *)malloc(sizeof(LogSample) * cap);
    if (logBuf) logCap = cap;
  }
  Serial.printf("Log tuning: %d sampel (%d dtk)\n", logCap, logCap / 50);
#endif
#if USE_BT
  logQ = xQueueCreate(64, sizeof(LogSample));
#endif
}

// Simpan satu sampel log (dipanggil dari loop kontrol).
void logPush(const LogSample &s) {
#if USE_BT
  if (logQ) xQueueSend(logQ, &s, 0);          // tidak pernah menunggu
#endif
  if (!logBuf) return;
  portENTER_CRITICAL(&logMux);
  if (!logFrozen) {
    logBuf[logHead] = s;
    logHead = (logHead + 1) % logCap;
    if (logCount < logCap) logCount = logCount + 1;
  }
  portEXIT_CRITICAL(&logMux);
}

#if USE_BT
// ============================ BLUETOOTH =====================================
// Task di core 0. Mengirim:
//   D,...  data 50 Hz saat AKTIF (+0,5 dtk setelah jatuh)  -> sama dengan /log.csv
//   P,...  parameter (saat tersambung, saat berubah, dan tiap 2 dtk)
//   S,ms,act,arm,ang,rx,ry,cl,cr,v,ts,test,drv  status tiap 200 ms (juga saat tidak aktif)
//   R,...  balasan perintah
// Menerima (diakhiri Enter): set <key> <nilai> | get | save | reset | arm 0/1 |
//   trim | recal | zero | motor <kiri> <kanan> [ms] | stop | help
//   dan huruf tunggal untuk menyetir dari HP: F B L R (jalan) S (berhenti)
// Semua baris selalu dikirim ke USB (laptop membaca lewat kabel).
// Ke Bluetooth: balasan R selalu; data D/P/S hanya jika diminta ("log 1"),
// supaya layar HP tidak banjir data saat dipakai menyetir.
volatile bool btLog = false;
// Kirim teks ke USB serial.
void usbSend(const char *s)   { Serial.write((const uint8_t *)s, strlen(s)); }
// Kirim teks ke Bluetooth (kalau tersambung).
void btOnly(const char *s)    { if (SerialBT.hasClient()) SerialBT.write((const uint8_t *)s, strlen(s)); }
void btSend(const char *s)    { usbSend(s); if (btLog) btOnly(s); }   // data
// Kirim teks ke USB dan Bluetooth.
void btSendAll(const char *s) { usbSend(s); btOnly(s); }             // balasan

// Balasan perintah Bluetooth berformat printf.
void btReply(const char *fmt, ...) {
  char b[200];
  va_list ap; va_start(ap, fmt);
  int n = vsnprintf(b + 2, sizeof(b) - 3, fmt, ap);
  va_end(ap);
  b[0] = 'R'; b[1] = ',';
  n = (n < 0) ? 0 : min(n, (int)sizeof(b) - 4);
  b[2 + n] = '\n'; b[3 + n] = 0;
  btSendAll(b);
}

// Kirim baris P (parameter aktif) untuk log.
void btParams() {
  char b[220];
  snprintf(b, sizeof(b),
    "P,%.1f,%.2f,%.2f,%.2f,%.0f,%.0f,%.0f,%.2f,%.2f,%.0f,%.2f,%.2f,%c,%d,%d,%d\n",
    Kp, Ki, Kd, trimAngle, dzL, dzR, maxPwm, gainL, gainR, encOn, Kv, Kpos,
    pitchX > 0.5f ? 'X' : 'Y', angleSign > 0 ? 1 : -1, controlSign > 0 ? 1 : -1, armed ? 1 : 0);
  btSend(b);
}

// Balas perintah 'get': semua parameter.
void btGet() {
  String s = "R,get";
  char t[40];
  for (int i = 0; i < NPARAMS; i++) {
    snprintf(t, sizeof(t), ",%s=%.4g", PARAMS[i].key, *PARAMS[i].ptr);
    s += t;
  }
  s += "\n";
  btSendAll(s.c_str());
}

// Set perintah gerak (maju/mundur/belok) dari Bluetooth.
void setDrive(int d, int t, bool latch) {
  cmdDrive = constrain(d, -1, 1);
  cmdTilt  = cmdDrive * fwdTilt;
  cmdTurn  = constrain(t, -1, 1) * turnPwm;   // t=+1 -> belok kiri
  cmdLatch = latch && (d != 0 || t != 0);
  lastCmdMs = millis();
}

// Jalankan satu perintah teks (set, save, arm, trim, motor, F/B/L/R/S, ...).
void btCommand(char *line) {
  // huruf tunggal untuk menyetir (Serial Bluetooth Terminal di HP)
  if (line[0] && !line[1]) {
    switch (toupper(line[0])) {
      case 'F': setDrive( 1, 0, true); btReply("maju"); return;
      case 'B': setDrive(-1, 0, true); btReply("mundur"); return;
      case 'L': setDrive( 0, 1, true); btReply("kiri"); return;
      case 'R': setDrive( 0,-1, true); btReply("kanan"); return;
      case 'S': setDrive( 0, 0, false); btReply("stop"); return;
    }
  }
  char *cmd = strtok(line, " ,=");
  if (!cmd) return;
  char *a1 = strtok(nullptr, " ,=");
  char *a2 = strtok(nullptr, " ,=");
  char *a3 = strtok(nullptr, " ,=");

  if (!strcmp(cmd, "set") && a1 && a2) {
    Param *p = findParam(a1);
    if (!p) { btReply("ERR parameter tidak dikenal: %s", a1); return; }
    applyParam(p, atof(a2));
    btReply("OK %s=%.4g", p->key, *p->ptr);
  } else if (!strcmp(cmd, "get"))   { btGet(); }
  else if (!strcmp(cmd, "save"))    { btReply(saveParams() ? "OK save" : "ERR busy (robot sedang AKTIF)"); }
  else if (!strcmp(cmd, "reset"))   { clearSavedParams(); btReply("OK reset, restart..."); delay(300); ESP.restart(); }
  else if (!strcmp(cmd, "arm") && a1) { armed = atoi(a1) != 0; if (!armed) stopMotors(); btReply("OK arm=%d", armed ? 1 : 0); }
  else if (!strcmp(cmd, "trim"))    { trimT0 = millis(); trimState = 1; btReply("OK trim: tahan tegak & diam 5 dtk"); }
  else if (!strcmp(cmd, "recal"))   { pendingRecal = true; btReply("OK recal: robot diam 2 dtk"); }
  else if (!strcmp(cmd, "zero"))    { zeroReq = true; btReply("OK zero"); }
  else if (!strcmp(cmd, "log") && a1) { btLog = atoi(a1) != 0; btReply("OK log Bluetooth=%d", btLog ? 1 : 0); }
  else if (!strcmp(cmd, "stop"))    { setDrive(0, 0, false); testUntil = 0; btReply("OK stop"); }
  else if (!strcmp(cmd, "motor") && a1 && a2) {
    int ms = a3 ? constrain(atoi(a3), 100, 5000) : 800;
    testL = constrain(atoi(a1), -255, 255);
    testR = constrain(atoi(a2), -255, 255);
    testUntil = millis() + ms;
    btReply("OK motor %d %d selama %d ms", (int)testL, (int)testR, ms);
  } else if (!strcmp(cmd, "drive") && a1 && a2) {
    setDrive(atoi(a1), atoi(a2), false);
    btReply("OK drive");
  } else {
    btReply("perintah: F B L R S | set <key> <nilai> | get | save | arm 0/1 | recal | trim | motor <l> <r> [ms] | log 0/1 | reset");
  }
}

// Kumpulkan karakter dari serial jadi satu baris, lalu jalankan.
void readCmd(Stream &in, char *buf, int &len, int cap) {
  while (in.available()) {
    int c = in.read();
    if (c == '\n' || c == '\r') {
      if (len) { buf[len] = 0; btCommand(buf); len = 0; }
    } else if (len < cap - 1) {
      buf[len++] = (char)c;
    }
  }
}

// Task Bluetooth (core 0): terima perintah, kirim log 50 Hz & status 5 Hz.
void btTask(void *arg) {
  bool wasConn = false;
  unsigned long lastStatMs = 0, lastParMs = 0;
  float pKp = -1, pKi = -1, pKd = -1, pTr = -999;
  char btLine[96]; int btLen = 0;
  char usbLine[96]; int usbLen = 0;
  String out; out.reserve(1024);
  LogSample s;
  for (;;) {
    bool conn = SerialBT.hasClient();
    if (!conn && wasConn) {                       // HP putus -> hentikan gerak & tes motor
      setDrive(0, 0, false);
      testUntil = 0;
      btLog = false;
      usbSend("C,bt-disconnect\n");
    }
    if (conn && !wasConn) {
      usbSend("C,bt-connect\n");
      btReply("halo dari %s. Setir: F B L R, berhenti: S. Ketik help", BT_NAME);
    }
    wasConn = conn;

    // perintah dari HP (Bluetooth) dan dari laptop (kabel USB)
    if (conn) readCmd(SerialBT, btLine, btLen, sizeof(btLine));
    readCmd(Serial, usbLine, usbLen, sizeof(usbLine));

    // data 50 Hz (dikumpulkan lalu dikirim sekaligus)
    out = "";
    while (xQueueReceive(logQ, &s, 0) == pdTRUE) {
      char b[140];
      snprintf(b, sizeof(b), "D,%lu,%u,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%d,%.2f,%.2f\n",
               (unsigned long)s.ms, s.act, s.ang / 100.0f, s.sp / 100.0f, s.acc / 100.0f,
               s.gyr / 10.0f, s.p / 10.0f, s.i / 10.0f, s.d / 10.0f, (int)s.out,
               s.v / 100.0f, s.pos / 100.0f);
      out += b;
      if (out.length() > 800) { btSend(out.c_str()); out = ""; }
    }
    if (out.length()) btSend(out.c_str());

    unsigned long now = millis();
    if (Kp != pKp || Ki != pKi || Kd != pKd || trimAngle != pTr || now - lastParMs >= 2000) {
      pKp = Kp; pKi = Ki; pKd = Kd; pTr = trimAngle; lastParMs = now;
      btParams();
    }
    if (now - lastStatMs >= 200) {
      lastStatMs = now;
      int32_t l, r; readEncoders(l, r);
      char b[160];
      snprintf(b, sizeof(b), "S,%lu,%d,%d,%.2f,%.1f,%.1f,%ld,%ld,%.2f,%d,%d,%d\n",
               now, active ? 1 : 0, armed ? 1 : 0, angle, (float)dbgAccX, (float)dbgAccY,
               (long)l, (long)r, vMeas, (int)trimState, (now < testUntil) ? 1 : 0, (int)cmdDrive);
      btSend(b);
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}
#endif  // USE_BT

// ================================== SETUP ===================================
// Timer 200 Hz: tandai waktunya loop kontrol jalan.
void onCtrlTimer(void *arg) {
  tickFlag = true;
}

// Inisialisasi: parameter, motor, encoder, IMU, WiFi/Bluetooth, timer.
void setup() {
  Serial.begin(115200);

#if USE_WIFI
  // WiFi Access Point dinyalakan PALING AWAL, sebelum sensor/encoder/memori,
  // supaya sama dengan sketsa test_wifi yang sudah terbukti bisa tersambung.
  WiFi.mode(WIFI_AP);
  if (strlen(AP_PASS) >= 8) WiFi.softAP(AP_SSID, AP_PASS, AP_CHANNEL, 0, 4);
  else WiFi.softAP(AP_SSID, NULL, AP_CHANNEL, 0, 4);   // tanpa sandi
  Serial.printf("WiFi: %s  sandi: %s  -> http://%s\n", AP_SSID, AP_PASS, WiFi.softAPIP().toString().c_str());
#endif
#if USE_BT
  SerialBT.begin(BT_NAME);
  Serial.printf("Bluetooth: %s\n", BT_NAME);
#endif

  logAlloc();                        // log tuning (antrean Bluetooth / RAM untuk web)

  motorInit();
  stopMotors();
  encoderInit();
  loadParams();                      // muat nilai tersimpan dari memori
  Serial.printf("Sumbu tilt: %c  tanda sudut: %+d  (FORCE_AXIS_FROM_CODE=%d)\n",
                pitchX > 0.5f ? 'X' : 'Y', (int)angleSign, FORCE_AXIS_FROM_CODE);

  mpuInit();
  Serial.println("Kalibrasi gyro - JANGAN GERAKKAN ROBOT...");
  calibrateGyro();
  Serial.printf("Bias gyro = %.3f deg/s\n", gyroBias);

  float a, g;
  if (mpuRead(a, g)) angle = a;

#if USE_WIFI
  server.on("/", hRoot);
  server.on("/status", hStatus);
  server.on("/params", hParams);
  server.on("/set", hSet);
  server.on("/drive", hDrive);
  server.on("/motor", hMotor);
  server.on("/arm", hArm);
  server.on("/save", hSave);
  server.on("/zero", hZero);
  server.on("/recal", hRecal);
  server.on("/trimcap", hTrim);
  server.on("/reset", hReset);
  server.on("/log.csv", hLog);
  server.on("/logclear", hLogClear);
  server.begin();
  xTaskCreatePinnedToCore(webTask, "web", 8192, NULL, 1, NULL, 0);
#endif
#if USE_BT
  xTaskCreatePinnedToCore(btTask, "bt", 8192, NULL, 1, NULL, 0);
#endif

  // timer periodik 5 ms untuk control loop
  esp_timer_create_args_t args = {};
  args.callback = &onCtrlTimer;
  args.name = "ctrl";
  esp_timer_create(&args, &ctrlTimer);
  esp_timer_start_periodic(ctrlTimer, LOOP_US);

  zeroEncoders();
  lastUs = micros();
  Serial.println("Siap. Tegakkan robot mendekati seimbang untuk mengaktifkan.");
}

// ================================== LOOP ====================================
// Loop kontrol 200 Hz: sensor -> filter -> PID -> motor, plus loop encoder 50 Hz.
void loop() {
  if (!tickFlag) return;       // tunggu tick timer 5 ms
  tickFlag = false;

  // ---- 1. dt nyata ----
  unsigned long now = micros();
  float dt = (now - lastUs) * 1e-6f;
  lastUs = now;
  if (dt <= 0.0f || dt > 0.05f) dt = LOOP_US * 1e-6f;

  // ---- 2. permintaan dari web ----
  if (zeroReq) { zeroReq = false; zeroEncoders(); }
  if (pendingRecal) {
    pendingRecal = false;
    active = false;
    stopMotors();
    calibrateGyro();
    float a, g;
    if (mpuRead(a, g)) angle = a;
    lastUs = micros();
    return;
  }
#if USE_BT
  bool latched = cmdLatch;           // F/B/L/R dari HP: jalan terus sampai S atau Bluetooth putus
#else
  bool latched = false;
#endif
  if (!latched && (cmdDrive != 0 || cmdTurn != 0) && (millis() - lastCmdMs > CMD_TIMEOUT)) {
    cmdDrive = 0; cmdTilt = 0; cmdTurn = 0;       // sinyal hilang -> berhenti
  }

  // ---- 3. mode tes motor (dari web): motor langsung, kontrol keseimbangan mati ----
  bool testing = (millis() < testUntil);
  if (testing) {
    active = false;
    motorRaw(true, testL);
    motorRaw(false, testR);
  }

  // ---- 4. sensor ----
  float accAngle, gyroRate;
  if (!mpuRead(accAngle, gyroRate)) {
    if (!testing) stopMotors();
    return;
  }
  gyroRate -= gyroBias;

  // ---- 5. complementary filter ----
  angle = compAlpha * (angle + gyroRate * dt) + (1.0f - compAlpha) * accAngle;

  // ---- 6. ukur trim (diminta dari web) ----
  if (trimState == 1 && millis() - trimT0 > 3000) { trimState = 2; trimT0 = millis(); trimSum = 0; trimN = 0; }
  else if (trimState == 2) {
    trimSum += angle; trimN++;
    if (millis() - trimT0 > 2000) {
      if (trimN > 0) trimAngle = trimSum / trimN;
      trimState = 0;
    }
  }

  // ---- 7. status aktif / jatuh ----
  float fromTrim = angle - trimAngle;
  if (!armed || testing || trimState != 0) {
    active = false;
  } else if (!active) {
    if (fabsf(fromTrim) < RESUME_ANGLE && fabsf(gyroRate) < 40.0f) {   // hanya mulai kalau robot tidak sedang terayun
      active = true;
      iTerm = 0;
      spCurrent = trimAngle;
      tiltCmd = 0; turnCorr = 0;
    }
  } else if (fabsf(fromTrim) > fallAngle) {
    active = false;
  }

  // ---- 8. LOOP LUAR (encoder) tiap 20 ms ----
  outerDt += dt;
  if (++outerCnt >= OUTER_EVERY) {
    readEncoders(curCL, curCR);
    int32_t dL = curCL - lastCL, dR = curCR - lastCR;
    lastCL = curCL; lastCR = curCR;
    // pengaman kabel encoder longgar: kalau satu encoder diam padahal yang lain
    // berputar, encoder itu dianggap putus dan kecepatan diambil dari yang sehat saja
    static int deadL = 0, deadR = 0;
    static float posAcc = 0;
    if (abs(dL) <= 2 && abs(dR) > 15) deadL = min(deadL + 1, 50); else if (abs(dL) > 5) deadL = 0;
    if (abs(dR) <= 2 && abs(dL) > 15) deadR = min(deadR + 1, 50); else if (abs(dR) > 5) deadR = 0;
    float dAvg;
    if (deadL >= 10 && deadR < 10)      dAvg = (float)dR;
    else if (deadR >= 10 && deadL < 10) dAvg = (float)dL;
    else                                dAvg = 0.5f * (dL + dR);
    encFault = (deadL >= 10) ? 1 : (deadR >= 10) ? 2 : 0;
    posAcc += dAvg;
    float vRaw = dAvg / encCpr / outerDt;                // rev/s
    outerCnt = 0; outerDt = 0;
    vMeas += 0.3f * (vRaw - vMeas);                       // low-pass
    posRev  = posAcc / encCpr;
    diffRev = (curCL - curCR) / encCpr;

    if (!active) {
      posRef = posRev; diffRef = diffRev;
      tiltCmd = 0; turnCorr = 0;
    } else if (encOn > 0.5f) {
      float vTarget = 0;
      if (cmdDrive != 0) { vTarget = cmdDrive * vFwd; posRef = posRev; }
      float t = -Kv * (vMeas - vTarget);                  // terlalu cepat -> condong ke belakang
      if (cmdDrive != 0) t += cmdDrive * fwdTilt;         // dorongan langsung: condong ke arah jalan
      if (cmdDrive == 0) t -= Kpos * (posRev - posRef);   // melenceng -> tarik kembali
      tiltCmd = constrain(t, -TILT_MAX, TILT_MAX);

      if (cmdTurn != 0) diffRef = diffRev;
      turnCorr = (cmdTurn == 0) ? constrain(Kyaw * (diffRev - diffRef), -YAW_MAX, YAW_MAX) : 0;
    } else {
      tiltCmd = cmdTilt;                                  // mode tanpa encoder
      turnCorr = 0;
    }
  }

  // ---- 9. kontrol keseimbangan ----
  float output = 0, pTerm = 0, dTerm = 0;
  if (testing) {
    // motor sudah diatur di atas
  } else if (active) {
    float target = trimAngle + tiltCmd;
    float maxStep = SETPOINT_SLEW * dt;
    spCurrent += constrain(target - spCurrent, -maxStep, maxStep);

    float err = angle - spCurrent;           // positif = condong ke depan
    iTerm += Ki * err * dt;
    iTerm = constrain(iTerm, -I_LIMIT, I_LIMIT);
    pTerm = Kp * err;
    dTerm = Kd * gyroRate;
    output = controlSign * (pTerm + iTerm + dTerm);

    // dorongan langsung saat F/B: roda mulai berputar duluan, badan menyusul.
    // Mengecil saat kecepatan mendekati vfwd, dan naik/turun pelan (tanpa hentakan).
    static float ffCur = 0;
    float ffTarget = 0;
    if (cmdDrive != 0 && driveFF > 0 && vFwd > 0.01f) {
      float frac = 1.0f - (cmdDrive * vMeas) / vFwd;
      ffTarget = cmdDrive * driveFF * constrain(frac, 0.0f, 1.0f);
    }
    float ffStep = 300.0f * dt;                       // maks 300 PWM per detik
    ffCur += constrain(ffTarget - ffCur, -ffStep, ffStep);
    output += controlSign * ffCur;

    output = constrain(output, -255.0f, 255.0f);

    float turn = cmdTurn + turnCorr;
    setMotor(true,  output - turn);
    setMotor(false, output + turn);
  } else {
    stopMotors();
  }
  lastOut = output;

  // ---- 10. log tuning (50 Hz, hanya saat AKTIF + 0,5 dtk setelah jatuh) ----
  if (active) logPost = LOG_POST;
  if (++logCnt >= LOG_EVERY) {
    logCnt = 0;
    if (active || logPost > 0) {
      if (!active) logPost--;
      LogSample s;
      s.ms = millis(); s.act = active ? 1 : 0;
      s.ang = q16(angle, 100); s.sp = q16(spCurrent, 100); s.acc = q16(accAngle, 100);
      s.gyr = q16(gyroRate, 10); s.p = q16(pTerm, 10); s.i = q16(active ? iTerm : 0, 10);
      s.d = q16(dTerm, 10); s.out = q16(output, 1);
      s.v = q16(vMeas, 100); s.pos = q16(posRev, 100);
      s.kp = q16(Kp, 10); s.ki = q16(Ki, 100); s.kd = q16(Kd, 100); s.trim = q16(trimAngle, 100);
      logPush(s);
    }
  }

  // ---- 11. data untuk Serial Plotter (USB) ----
#if PLOT_ENABLED
  unsigned long ms = millis();
  if (ms - lastPlotMs >= 50) {
    lastPlotMs = ms;
    Serial.printf("raw:%.2f,filtered:%.2f,setpoint:%.2f,output:%.0f,speed:%.2f,pos:%.2f\n",
                  accAngle, angle, spCurrent, output, vMeas, posRev);
  }
#endif
}
