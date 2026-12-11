/*
 * SBR Kelompok 5 - Kode TES untuk pengambilan data laporan
 * Sama dengan kode utama (balancing + setir), ditambah:
 *  - BLE (Bluefruit) nama SBR-K5-Test: Plotter, UART, Control Pad
 *  - plot 1/2/3: raw vs filtered | sudut, setpoint, output | jarak, kecepatan, sudut
 *  - tabel hasil otomatis per percobaan (perintah hasil / hapus), dump CSV ke USB
 */

#define USE_BT    1
#define USE_WIFI  0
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
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#define BT_NAME "SBR-K5-Test"


#define NUS_SVC "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_RX  "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"   
#define NUS_TX  "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"   
// BLE UART (Nordic UART Service) agar bisa dipakai Bluefruit; dipakai seperti Serial.
class BleUart : public Stream, public BLEServerCallbacks, public BLECharacteristicCallbacks {
 public:
  // Mulai BLE: buat service UART (RX tulis, TX notify) lalu iklankan.
  void begin(const char *name) {
    BLEDevice::init(name);
    BLEServer *srv = BLEDevice::createServer();
    srv->setCallbacks(this);
    BLEService *svc = srv->createService(NUS_SVC);
    tx = svc->createCharacteristic(NUS_TX, BLECharacteristic::PROPERTY_NOTIFY);
    tx->addDescriptor(new BLE2902());
    BLECharacteristic *rx = svc->createCharacteristic(
        NUS_RX, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
    rx->setCallbacks(this);
    svc->start();
    BLEAdvertising *adv = BLEDevice::getAdvertising();
    adv->addServiceUUID(NUS_SVC);
    adv->setScanResponse(true);
    BLEDevice::startAdvertising();
  }
  bool hasClient() { return connected; }
  int available() override { return (int)((head - tail) & (RXN - 1)); }
  int read() override {
    if (head == tail) return -1;
    uint8_t c = rxBuf[tail]; tail = (tail + 1) & (RXN - 1); return c;
  }
  int peek() override { return (head == tail) ? -1 : rxBuf[tail]; }
  size_t write(uint8_t c) override { return write(&c, 1); }
  // Kirim data ke HP, dipecah per 20 byte (batas paket BLE).
  size_t write(const uint8_t *b, size_t n) override {
    if (!connected || !tx) return 0;
    for (size_t i = 0; i < n; i += 20) {              
      size_t k = (n - i < 20) ? (n - i) : 20;
      tx->setValue((uint8_t *)(b + i), k);
      tx->notify();
      delay(3);
    }
    return n;
  }
  void onConnect(BLEServer *) override { connected = true; }
  void onDisconnect(BLEServer *) override { connected = false; delay(100); BLEDevice::startAdvertising(); }
  // Data masuk dari HP: tombol Control Pad diubah jadi perintah, teks biasa diteruskan.
  void onWrite(BLECharacteristic *c) override {
    auto v = c->getValue();
    const uint8_t *b = (const uint8_t *)v.c_str();
    size_t n = v.length();
    if (n >= 4 && b[0] == '!' && b[1] == 'B') {       // tombol Control Pad Bluefruit
      int btn = b[2] - '0';
      bool down = (b[3] == '1');
      const char *cmd = nullptr;
      switch (btn) {
        case 1: cmd = down ? "plot 1" : nullptr; break;
        case 2: cmd = down ? "plot 2" : nullptr; break;
        case 3: cmd = down ? "plot 3" : nullptr; break;
        case 4: cmd = down ? "hasil" : nullptr; break;
        case 5: cmd = down ? "F" : "S"; break;        // panah atas
        case 6: cmd = down ? "B" : "S"; break;        // panah bawah
        case 7: cmd = down ? "L" : "S"; break;        // panah kiri
        case 8: cmd = down ? "R" : "S"; break;        // panah kanan
      }
      if (cmd) { push((const uint8_t *)cmd, strlen(cmd)); push((const uint8_t *)"\n", 1); }
      return;
    }
    if (n && b[0] == '!') return;                     // paket Bluefruit lain diabaikan
    push(b, n);
  
    if (n && n < 20 && b[n - 1] != '\n' && b[n - 1] != '\r') push((const uint8_t *)"\n", 1);
  }
 private:
  static const int RXN = 256;
  uint8_t rxBuf[RXN];
  volatile int head = 0, tail = 0;
  volatile bool connected = false;
  BLECharacteristic *tx = nullptr;
  // Simpan byte masuk ke buffer cincin.
  void push(const uint8_t *b, size_t n) {
    for (size_t i = 0; i < n; i++) {
      int nx = (head + 1) & (RXN - 1);
      if (nx == tail) return;                         // penuh -> buang
      rxBuf[head] = b[i]; head = nx;
    }
  }
};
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
float wheelDiamMm = 65.0f;    // diameter roda (mm) untuk menghitung jarak. UKUR roda kamu!  set wd 65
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
  {"kyaw", &Kyaw, 0, 100},  {"vfwd", &vFwd, 0, 3}, {"dff", &driveFF, 0, 150}, {"wd", &wheelDiamMm, 20, 300},     {"cpr", &encCpr, 100, 20000},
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
BleUart SerialBT;
QueueHandle_t logQ = nullptr;
volatile bool cmdLatch = false;      // gerak dari huruf F/B/L/R: tetap jalan sampai S / putus

// ---- data tes untuk laporan ----
volatile int  plotMode = 0;          // 0 mati, 1 FILTER, 2 OSILASI, 3 LINTASAN
volatile bool gyroReset = false;     // set sudut gyro-saja = sudut accel saat plot 1 dimulai
float gyroOnly = 0.0f;               // sudut dari integrasi gyro saja (tanpa accel) -> menunjukkan drift
struct PlotSample { uint32_t ms; uint8_t mode; float a, b, c; };
QueueHandle_t plotQ = nullptr;
PlotSample *plotBuf = nullptr;       // simpanan RAM untuk "dump"
int plotCap = 0, plotHead = 0, plotCount = 0;
volatile float trialPos0 = 0;        // posisi roda (putaran) saat plot 3 dimulai (untuk jarak)
// akumulasi tiap percobaan, diisi loop kontrol (200 Hz) selama robot AKTIF
volatile unsigned long attT0 = 0;
volatile float attSumAng = 0, attSumErr2 = 0, attMaxDev = 0, attPos0 = 0;
volatile uint32_t attN = 0;
volatile uint8_t attMove = 0;        // bit: 1 maju, 2 mundur, 4 kiri, 8 kanan
volatile uint8_t attEnd = 0;         // 1 jatuh (sudut > batas), 2 dimatikan / tes motor / ukur trim
struct TrialResult { float dur, angMean, errRms, maxDev, dist; uint8_t move, end; };
#define TRIAL_MAX 60
TrialResult trials[TRIAL_MAX];
int trialCount = 0;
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
<title>SBR Kelompok 5</title>
<style>
:root{--bg:#0f1115;--card:#1a1d24;--fg:#e8eaf0;--mut:#8b93a7;--ac:#4cc2ff;--ok:#3ddc84;--bad:#ff5c5c;--warn:#ffb020}
*{box-sizing:border-box}
body{margin:0 auto;padding:10px;max-width:560px;background:var(--bg);color:var(--fg);font:15px system-ui,-apple-system,Segoe UI,Roboto,sans-serif;-webkit-touch-callout:none}
.top{display:flex;justify-content:space-between;align-items:center;margin-bottom:8px}
.card{background:var(--card);border-radius:12px;padding:12px;margin-bottom:10px}
h3{margin:0 0 8px;font-size:15px;color:var(--ac)}
.mut{color:var(--mut);font-size:12px}
.big{font-size:26px;font-weight:700}
.grid3{display:grid;grid-template-columns:1fr 1fr 1fr;gap:8px;align-items:center}
.chip{display:inline-block;padding:3px 9px;border-radius:99px;font-size:12px;font-weight:600;background:#333}
.chip.ok{background:#12391f;color:var(--ok)}.chip.bad{background:#401818;color:var(--bad)}.chip.warn{background:#3d2d06;color:var(--warn)}
.row{display:flex;align-items:center;gap:6px;margin:6px 0}
.row label{flex:1;font-size:13px}
.row input[type=number]{width:84px;padding:7px;border-radius:8px;border:1px solid #333;background:#0f1115;color:var(--fg);font-size:15px;text-align:center}
button{font:inherit;color:var(--fg);background:#2a2f3a;border:0;border-radius:9px;padding:9px 12px}
button:active{background:#3b4252}
button.s{width:36px;padding:7px 0;font-size:18px}
button.tg{min-width:54px;background:#243447;color:var(--ac);font-weight:700}
button.act{background:#16466b}button.dng{background:#5a1f1f}
a.lnk{display:block;text-align:center;text-decoration:none;color:var(--fg);background:#16466b;border-radius:9px;padding:9px 12px}
.btns{display:grid;grid-template-columns:1fr 1fr;gap:8px}
.dpad{display:grid;grid-template-columns:1fr 1fr 1fr;grid-template-areas:". u ." "l c r" ". d .";gap:8px;margin:6px 0 10px}
.pad{height:62px;font-size:26px;touch-action:none;-webkit-user-select:none;user-select:none;background:#243447}
.pad.stop{background:#5a1f1f}
input[type=range]{width:100%}
pre{margin:0;white-space:pre-wrap;font-size:12px;color:#b9c0d0;max-height:200px;overflow:auto}
</style></head><body>
<div class="top"><div><b>SBR Kelompok 5</b><div class="mut" id="tsmsg"></div></div><span id="conn" class="chip bad">PUTUS</span></div>

<div class="card"><div class="grid3">
<div><div class="mut">Sudut</div><div class="big" id="ang">-</div></div>
<div><div class="mut">Status</div><span id="state" class="chip">-</span></div>
<div><div class="mut">Kecepatan</div><div id="vel">-</div></div></div>
<div class="mut" id="cnt" style="margin-top:6px"></div>
<div class="mut" id="raw" style="margin-top:4px;white-space:pre-line"></div></div>

<div class="card"><h3>Kendali (tahan tombol)</h3>
<div class="dpad">
<button class="pad" data-k="F" style="grid-area:u">&#9650;</button>
<button class="pad" data-k="L" style="grid-area:l">&#9664;</button>
<button class="pad stop" id="stop" style="grid-area:c">&#9632;</button>
<button class="pad" data-k="R" style="grid-area:r">&#9654;</button>
<button class="pad" data-k="B" style="grid-area:d">&#9660;</button></div>
<div class="mut">Kecepatan maju/mundur: <b id="spv">-</b></div><input type="range" id="spd" min="0" max="100" step="5">
<div class="mut">Kecepatan belok: <b id="tnv">-</b></div><input type="range" id="tns" min="0" max="100" step="5">
<div class="row"><label>Kontrol keseimbangan</label><button class="tg" id="arm">ON</button></div>
<div class="mut">Robot aktif saat ditegakkan dalam &plusmn;3&deg; dari trim. Jatuh &gt;35&deg; = motor mati.</div></div>

<div id="groups"></div>

<div class="card"><h3>Memori &amp; kalibrasi</h3><div class="btns">
<button class="act" id="save">Simpan ke memori</button>
<button class="dng" id="reset">Reset default</button>
<button id="trimcap">Ukur trim (tahan tegak)</button>
<button id="recal">Kalibrasi gyro (diam)</button>
<button id="zero">Nol-kan encoder</button>
<button id="reload">Muat ulang nilai</button>
<a class="lnk" href="/log.csv" download="sbr_log.csv">Unduh log</a>
<button class="dng" id="logclr">Hapus log</button></div>
<div class="mut" style="margin-top:6px">Ukur trim: tekan, lalu tahan robot seimbang dan DIAM (3 dtk tunggu + 2 dtk ukur).</div>
<div class="mut" id="logn" style="margin-top:4px"></div></div>

<div class="card"><h3>Tes motor &amp; deadzone (roda DIANGKAT)</h3>
<div class="mut">PWM kiri: <span id="slv">0</span></div><input type="range" id="sl" min="-255" max="255" value="0">
<div class="mut">PWM kanan: <span id="srv">0</span></div><input type="range" id="sr" min="-255" max="255" value="0">
<div class="btns" style="margin-top:8px"><button id="mstop" class="dng">Stop motor tes</button><button id="adz" class="act">Deadzone otomatis</button>
<button id="adzx" style="grid-column:span 2">Batal deadzone otomatis</button></div>
<div class="mut" style="margin-top:6px">Urutan: (1) pastikan roda berputar MAJU saat PWM positif; kalau terbalik ketuk "Balik motor". (2) jalankan deadzone otomatis; ia juga mengoreksi tanda encoder. (3) Simpan.</div></div>

<div class="card"><h3>Log</h3><pre id="log"></pre></div>

<script>
(function(){
const $=id=>document.getElementById(id);
const sleep=ms=>new Promise(r=>setTimeout(r,ms));
async function api(p){try{const r=await fetch(p,{cache:'no-store'});return await r.text();}catch(e){return null;}}
async function jget(p){const t=await api(p);if(t===null)return null;try{return JSON.parse(t);}catch(e){return null;}}
const logEl=$('log');
function log(s){logEl.textContent=s+'\n'+logEl.textContent.slice(0,3000);}
let P={};
const GROUPS=[
['Seimbang (PID sudut)',[['kp','Kp',1],['ki','Ki',0.1],['kd','Kd',0.1],['trim','Trim / sudut seimbang (°)',0.1],['alpha','Filter gyro alpha (0.98-0.998)',0.001]]],
['Motor',[['dzl','Deadzone kiri',1],['dzr','Deadzone kanan',1],['gl','Gain kiri',0.01],['gr','Gain kanan',0.01],['mpwm','PWM maksimum (batas kecepatan)',10],['turn','Kekuatan belok',5],['ftilt','Condong F/B tanpa encoder (°)',0.5]]],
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
 box.appendChild(tc);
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
 $('arm').textContent=s.arm?'ON':'OFF';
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

build();loadParams();setInterval(poll,350);poll();
})();
</script></body></html>)HTML";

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

void hArm()    { armed = (server.arg("v").toInt() != 0); if (!armed) stopMotors(); server.send(200, "text/plain", "ok"); }
// API tombol: /save simpan, /zero nol-kan encoder, /recal kalibrasi gyro, /trimcap ukur trim, /reset hapus memori.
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
// true = data D/P/S juga dikirim ke Bluetooth (perintah log 1).
volatile bool btLog = false;
// Kirim teks ke USB serial.
void usbSend(const char *s)   { Serial.write((const uint8_t *)s, strlen(s)); }
// Kirim teks ke Bluetooth (kalau tersambung).
void btOnly(const char *s)    { if (SerialBT.hasClient()) SerialBT.write((const uint8_t *)s, strlen(s)); }
// Kirim data ke USB (dan Bluetooth jika log aktif).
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

// ---- tabel hasil uji keseimbangan ----
// Keliling roda (m) dari diameter wd.
float wheelCirc() { return 3.14159265f * wheelDiamMm / 1000.0f; }   // keliling roda (m)

// Status percobaan: STABIL >= 30 s, CUKUP >= 10 s, selain itu JATUH.
const char *statusOf(float dur) { return dur >= 30.0f ? "STABIL" : (dur >= 10.0f ? "CUKUP" : "JATUH"); }

// Ubah bit gerak (maju/mundur) jadi teks.
void moveStr(uint8_t m, char *out, size_t n) {
  out[0] = 0;
  if (!m) { strncpy(out, "diam", n); return; }
  const char *nm[] = {"maju", "mundur", "kiri", "kanan"};
  for (int i = 0; i < 4; i++) if (m & (1 << i)) {
    if (out[0]) strncat(out, "+", n - strlen(out) - 1);
    strncat(out, nm[i], n - strlen(out) - 1);
  }
}

// Cetak satu baris HASIL percobaan.
void trialPrint(int i) {
  TrialResult &r = trials[i];
  char mv[32]; moveStr(r.move, mv, sizeof(mv));
  btReply("HASIL,%d,%.1f,%+.2f,%.2f,%.1f,%.2f,%s,%s,%s", i + 1, r.dur, r.angMean, r.errRms, r.maxDev,
          r.dist, mv, r.end == 2 ? "dimatikan" : "jatuh", statusOf(r.dur));
}

// Simpan hasil percobaan yang baru selesai (durasi, error RMS, simpangan, jarak).
void trialRecord() {
  uint32_t n = attN;
  if (n < 40) return;                                   // < 0,2 detik: bukan percobaan
  TrialResult r;
  r.dur = (millis() - attT0) / 1000.0f;
  r.angMean = attSumAng / n;
  r.errRms = sqrtf(attSumErr2 / n);
  r.maxDev = attMaxDev;
  r.dist = (posRev - attPos0) * wheelCirc();
  r.move = attMove;
  r.end = attEnd ? attEnd : 1;
  if (trialCount >= TRIAL_MAX) {                         // penuh: geser, buang yang paling lama
    memmove(trials, trials + 1, sizeof(TrialResult) * (TRIAL_MAX - 1));
    trialCount = TRIAL_MAX - 1;
  }
  trials[trialCount++] = r;
  trialPrint(trialCount - 1);
}

// Cetak tabel semua percobaan + ringkasan (perintah hasil).
void trialTable() {
  btReply("TABEL,no,durasi_s,sudut_rata,error_rms,simpangan_maks,jarak_m,gerak,akhir,status");
  int nS = 0, nC = 0, nJ = 0; float best = 0;
  for (int i = 0; i < trialCount; i++) {
    trialPrint(i);
    float d = trials[i].dur;
    if (d >= 30) nS++; else if (d >= 10) nC++; else nJ++;
    if (d > best) best = d;
    if ((i & 7) == 7) vTaskDelay(pdMS_TO_TICKS(20));
  }
  if (!trialCount) btReply("belum ada percobaan");
  else btReply("RINGKASAN,percobaan=%d,stabil=%d,cukup=%d,jatuh=%d,terlama=%.1f s", trialCount, nS, nC, nJ, best);
}

// Deteksi robot berhenti aktif (jatuh/dimatikan) lalu catat percobaan.
void trialCheck() {
  static bool was = false;
  bool now = active;
  if (was && !now) trialRecord();
  was = now;
}

// ---- simpanan data grafik ----
// Simpan sampel grafik ke buffer RAM (untuk dump CSV).
void plotStore(const PlotSample &p) {
  if (!plotBuf) return;
  plotBuf[plotHead] = p;
  plotHead = (plotHead + 1) % plotCap;
  if (plotCount < plotCap) plotCount++;
}

// Kirim data grafik tersimpan sebagai CSV (perintah dump).
void plotDump(int mode, bool toBle) {
  const char *hdr[] = {"", "accel_raw,gyro_saja,filtered", "sudut,setpoint,output_div10", "jarak_m,kecepatan_ms,sudut"};
  char b[96];
  snprintf(b, sizeof(b), "DUMP_MULAI,%d sampel\nwaktu_s,mode,a,b,c\n", plotCount);
  usbSend(b); if (toBle) btOnly(b);
  int start = (plotHead - plotCount + plotCap) % (plotCap ? plotCap : 1);
  uint32_t t0 = 0; bool first = true;
  for (int i = 0; i < plotCount; i++) {
    PlotSample &p = plotBuf[(start + i) % plotCap];
    if (mode && p.mode != mode) continue;
    if (first) { t0 = p.ms; first = false; }
    snprintf(b, sizeof(b), "%.2f,%d,%.3f,%.3f,%.3f\n", (p.ms - t0) / 1000.0f, p.mode, p.a, p.b, p.c);
    usbSend(b); if (toBle) btOnly(b);
    if ((i & 31) == 31) vTaskDelay(1);
  }
  snprintf(b, sizeof(b), "DUMP_SELESAI (kolom a,b,c: mode1=%s mode2=%s mode3=%s)\n", hdr[1], hdr[2], hdr[3]);
  usbSend(b); if (toBle) btOnly(b);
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
  else if (!strcmp(cmd, "plot") && a1) {
    int m = constrain(atoi(a1), 0, 3);
    if (m == 1) gyroReset = true;
    if (m == 3) trialPos0 = posRev;
    plotMode = m;
    const char *nm[] = {"mati", "FILTER: accel_raw, gyro_saja, filtered", "OSILASI: sudut, setpoint, output/10", "GERAK: jarak_m, kecepatan_m/s, sudut"};
    btReply("OK plot %d = %s", m, nm[m]);
  }
  else if (!strcmp(cmd, "hasil"))   { trialTable(); }
  else if (!strcmp(cmd, "dump"))    { plotDump(a1 ? atoi(a1) : 0, a2 && !strcmp(a2, "ble")); }
  else if (!strcmp(cmd, "hapus"))   { plotHead = 0; plotCount = 0; trialCount = 0; btReply("OK data grafik & tabel hasil dihapus"); }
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
    btReply("perintah: F B L R S | plot 0-3 | hasil | dump [mode] | hapus | set <key> <nilai> | get | save | arm 0/1 | recal | trim | motor <l> <r> [ms] | reset");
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
      btReply("halo dari %s. plot 1/2/3, hasil, hapus. Ketik help", BT_NAME);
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
      if (plotMode) continue;                    // mode grafik: hanya angka grafik yang dikirim
      out += b;
      if (out.length() > 800) { btSend(out.c_str()); out = ""; }
    }
    if (out.length()) btSend(out.c_str());

    // data grafik 20 Hz -> Bluefruit Plotter (BLE) + Serial Plotter (USB) + RAM
    PlotSample ps;
    while (plotQ && xQueueReceive(plotQ, &ps, 0) == pdTRUE) {
      plotStore(ps);
      char pb[64];
      snprintf(pb, sizeof(pb), "%.2f,%.2f,%.2f\n", ps.a, ps.b, ps.c);
      btSendAll(pb);
    }
    trialCheck();

    unsigned long now = millis();
    if (!plotMode && (Kp != pKp || Ki != pKi || Kd != pKd || trimAngle != pTr || now - lastParMs >= 2000)) {
      pKp = Kp; pKi = Ki; pKd = Kd; pTr = trimAngle; lastParMs = now;
      btParams();
    }
    if (!plotMode && now - lastStatMs >= 200) {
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
  plotQ = xQueueCreate(32, sizeof(PlotSample));
  for (int cap = 2400; cap >= 300 && !plotBuf; cap /= 2) {     // 2400 = 2 menit pada 20 Hz
    plotBuf = (PlotSample *)malloc(sizeof(PlotSample) * cap);
    if (plotBuf) plotCap = cap;
  }
  SerialBT.begin(BT_NAME);
  Serial.printf("Bluetooth LE: %s  (simpanan grafik %d sampel)\n", BT_NAME, plotCap);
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

  // sudut dari gyro SAJA (untuk grafik perbandingan, tidak dipakai kontrol)
  if (gyroReset) { gyroReset = false; gyroOnly = accAngle; }
  gyroOnly += gyroRate * dt;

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
    if (active) attEnd = 2;
    active = false;
  } else if (!active) {
    if (fabsf(fromTrim) < RESUME_ANGLE && fabsf(gyroRate) < 40.0f) {   // hanya mulai kalau robot tidak sedang terayun
      active = true;
      attT0 = millis(); attN = 0; attSumAng = 0; attSumErr2 = 0; attMaxDev = 0;
      attMove = 0; attEnd = 0; attPos0 = posRev;
      iTerm = 0;
      spCurrent = trimAngle;
      tiltCmd = 0; turnCorr = 0;
    }
  } else if (fabsf(fromTrim) > fallAngle) {
    attEnd = 1;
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
    // data tabel hasil
    attN = attN + 1;
    attSumAng = attSumAng + angle;
    attSumErr2 = attSumErr2 + err * err;
    if (fabsf(err) > attMaxDev) attMaxDev = fabsf(err);
    if (cmdDrive > 0) attMove = attMove | 1;
    if (cmdDrive < 0) attMove = attMove | 2;
    if (cmdTurn > 0)  attMove = attMove | 4;
    if (cmdTurn < 0)  attMove = attMove | 8;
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

  // ---- 10b. data grafik untuk laporan (20 Hz) ----
  if (plotMode && plotQ) {
    static unsigned long lastPs = 0;
    unsigned long msP = millis();
    if (msP - lastPs >= 50) {
      lastPs = msP;
      PlotSample p;
      p.ms = msP; p.mode = (uint8_t)plotMode;
      if (plotMode == 1)      { p.a = accAngle; p.b = gyroOnly; p.c = angle; }
      else if (plotMode == 2) { p.a = angle; p.b = spCurrent; p.c = output / 10.0f; }
      else { float circ = 3.14159265f * wheelDiamMm / 1000.0f;
             p.a = (posRev - trialPos0) * circ; p.b = vMeas * circ; p.c = angle; }
      xQueueSend(plotQ, &p, 0);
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
