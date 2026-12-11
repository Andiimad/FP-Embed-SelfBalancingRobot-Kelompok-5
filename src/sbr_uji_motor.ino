/*
 * SBR Kelompok 5 - Kode uji motor DC (arah putar & PWM/deadzone)
 * ANGKAT ROBOT dulu (roda menggantung). Serial 115200.
 * Pin motor: kiri IN1 25/IN2 26, kanan IN3 18/IN4 19. Encoder: kiri 32/33, kanan 4/5.
 * Perintah: a = uji arah, w = uji PWM, m L R = PWM manual, s = stop, p = plotter on/off.
 */
#define PIN_IN1 25
#define PIN_IN2 26
#define PIN_IN3 18
#define PIN_IN4 19
#define PIN_ENC_L_A 32
#define PIN_ENC_L_B 33
#define PIN_ENC_R_A 4
#define PIN_ENC_R_B 5

#define PWM_FREQ 10000
#define PWM_RES  8
#define ENC_CPR  3300.0f   // hitungan encoder per 1 putaran roda (x4 quadrature)
#define ENC_L_SIGN -1      // sama dengan kode utama: hitungan naik saat roda MAJU
#define ENC_R_SIGN  1
#define MOVE_RPM   2.0f    // di atas ini roda dianggap berputar

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  #define PWM_ATTACH(pin, ch) ledcAttach(pin, PWM_FREQ, PWM_RES)
  #define PWM_WRITE(pin, ch, duty) ledcWrite(pin, duty)
#else
  #define PWM_ATTACH(pin, ch) do { ledcSetup(ch, PWM_FREQ, PWM_RES); ledcAttachPin(pin, ch); } while (0)
  #define PWM_WRITE(pin, ch, duty) ledcWrite(ch, duty)
#endif

volatile int32_t encL = 0, encR = 0;
volatile uint8_t prevL = 0, prevR = 0;
static const int8_t QEM[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};

// Interrupt encoder kiri (decode quadrature).
void IRAM_ATTR isrL() {
  uint8_t s = (digitalRead(PIN_ENC_L_A) << 1) | digitalRead(PIN_ENC_L_B);
  encL += QEM[(prevL << 2) | s]; prevL = s;
}
// Interrupt encoder kanan (decode quadrature).
void IRAM_ATTR isrR() {
  uint8_t s = (digitalRead(PIN_ENC_R_A) << 1) | digitalRead(PIN_ENC_R_B);
  encR += QEM[(prevR << 2) | s]; prevR = s;
}

int pwmL = 0, pwmR = 0;
bool plot = true;

// Baca hitungan encoder (sudah dikali tanda: naik = maju).
void readEnc(int32_t &l, int32_t &r) {
  noInterrupts(); l = encL; r = encR; interrupts();
  l *= ENC_L_SIGN; r *= ENC_R_SIGN;
}

// PWM ke satu motor: -255..255, positif = maju.
void motor(bool left, int p) {
  p = constrain(p, -255, 255);
  int a = p > 0 ? p : 0, b = p < 0 ? -p : 0;
  if (left) { PWM_WRITE(PIN_IN1, 0, a); PWM_WRITE(PIN_IN2, 1, b); pwmL = p; }
  else      { PWM_WRITE(PIN_IN3, 2, a); PWM_WRITE(PIN_IN4, 3, b); pwmR = p; }
}
// Hentikan kedua motor.
void stopAll() { motor(true, 0); motor(false, 0); }

// Jalankan PWM selama ms, ukur hitungan encoder dan rpm.
void runMeasure(int l, int r, int ms, float &rpmL, float &rpmR, int32_t &dL, int32_t &dR) {
  int32_t l0, r0, l1, r1, lm, rm;
  motor(true, l); motor(false, r);
  readEnc(l0, r0);
  delay(ms / 2);                     // tunggu kecepatan stabil
  readEnc(lm, rm);
  delay(ms / 2);
  readEnc(l1, r1);
  stopAll();
  dL = l1 - l0; dR = r1 - r0;
  float sec = (ms / 2) / 1000.0f;
  rpmL = (l1 - lm) / ENC_CPR / sec * 60.0f;
  rpmR = (r1 - rm) / ENC_CPR / sec * 60.0f;
  delay(600);                        // biarkan roda berhenti
}

// Uji arah: tiap roda maju lalu mundur, cek tanda encoder.
void testDirection() {
  Serial.println("\n== UJI ARAH (PWM 150, 1 detik) ==");
  Serial.println("ARAH,roda,perintah,hitungan_encoder,putaran,rpm,hasil");
  const char *nm[2] = {"kiri", "kanan"};
  int ok = 0;
  for (int w = 0; w < 2; w++) {
    for (int dir = 1; dir >= -1; dir -= 2) {
      float rl, rr; int32_t dl, dr;
      runMeasure(w == 0 ? 150 * dir : 0, w == 1 ? 150 * dir : 0, 1000, rl, rr, dl, dr);
      int32_t d = w == 0 ? dl : dr; float rpm = w == 0 ? rl : rr;
      bool good = (d > 0) == (dir > 0) && labs(d) > 50;
      ok += good;
      Serial.printf("ARAH,%s,%s,%ld,%.2f,%.1f,%s\n", nm[w], dir > 0 ? "maju" : "mundur", (long)d, d / ENC_CPR, rpm,
                    labs(d) <= 50 ? "TIDAK BERPUTAR (cek kabel motor/driver)" : (good ? "Sesuai" : "TERBALIK (tukar kabel motor atau balik tanda encoder)"));
    }
  }
  Serial.printf("RINGKASAN_ARAH,%d dari 4 sesuai\n", ok);
}

// Uji PWM: naikkan 0..255, catat rpm, cari PWM minimum (deadzone).
void testPwm() {
  Serial.println("\n== UJI PWM: sapuan 0..255, tiap langkah 0,8 detik ==");
  Serial.println("PWM_TABEL,pwm,rpm_kiri,rpm_kanan,kiri_berputar,kanan_berputar");
  int dzL = -1, dzR = -1;
  for (int p = 0; p <= 255; p += (p < 100 ? 10 : 25)) {
    float rl, rr; int32_t dl, dr;
    runMeasure(p, p, 800, rl, rr, dl, dr);
    bool mL = rl > MOVE_RPM, mR = rr > MOVE_RPM;
    if (mL && dzL < 0) dzL = p;
    if (mR && dzR < 0) dzR = p;
    Serial.printf("PWM_TABEL,%d,%.1f,%.1f,%s,%s\n", p, rl, rr, mL ? "ya" : "tidak", mR ? "ya" : "tidak");
    if (p == 250) p = 230;           // supaya langkah terakhir = 255
  }
  Serial.printf("RINGKASAN_PWM,deadzone_kiri=%d,deadzone_kanan=%d\n", dzL, dzR);
  Serial.println("-> isi dzl/dzr di kode utama sedikit di bawah nilai ini (contoh deadzone 50 -> dzl 42..48)");
}

// Inisialisasi PWM motor, encoder, dan interrupt.
void setup() {
  Serial.begin(115200);
  PWM_ATTACH(PIN_IN1, 0); PWM_ATTACH(PIN_IN2, 1);
  PWM_ATTACH(PIN_IN3, 2); PWM_ATTACH(PIN_IN4, 3);
  stopAll();
  pinMode(PIN_ENC_L_A, INPUT_PULLUP); pinMode(PIN_ENC_L_B, INPUT_PULLUP);
  pinMode(PIN_ENC_R_A, INPUT_PULLUP); pinMode(PIN_ENC_R_B, INPUT_PULLUP);
  prevL = (digitalRead(PIN_ENC_L_A) << 1) | digitalRead(PIN_ENC_L_B);
  prevR = (digitalRead(PIN_ENC_R_A) << 1) | digitalRead(PIN_ENC_R_B);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_B), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_B), isrR, CHANGE);
  delay(500);
  Serial.println("\nUji motor SBR Kelompok 5. ANGKAT ROBOT dulu!");
  Serial.println("Perintah: a=uji arah, w=uji PWM, m L R=manual, s=stop, p=plotter on/off");
}

// Terima perintah serial dan kirim data plotter 20 Hz.
void loop() {
  if (Serial.available()) {
    String c = Serial.readStringUntil('\n'); c.trim();
    bool wasPlot = plot;
    if (c == "a")      { plot = false; testDirection(); plot = wasPlot; }
    else if (c == "w") { plot = false; testPwm(); plot = wasPlot; }
    else if (c == "s") stopAll();
    else if (c == "p") plot = !plot;
    else if (c.startsWith("m")) {
      int l = 0, r = 0;
      sscanf(c.c_str() + 1, "%d %d", &l, &r);
      motor(true, l); motor(false, r);
    }
  }
  // plotter 20 Hz: PWM & kecepatan (rpm)
  static uint32_t t = 0; static int32_t pl = 0, pr = 0;
  if (millis() - t >= 50) {
    int32_t l, r; readEnc(l, r);
    float dt = (millis() - t) / 1000.0f; t = millis();
    float rl = (l - pl) / ENC_CPR / dt * 60, rr = (r - pr) / ENC_CPR / dt * 60;
    pl = l; pr = r;
    if (plot) Serial.printf("pwm_kiri:%d,pwm_kanan:%d,rpm_kiri:%.1f,rpm_kanan:%.1f\n", pwmL, pwmR, rl, rr);
  }
}
