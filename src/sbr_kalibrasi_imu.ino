/*
 * SBR Kelompok 5 - Kode uji IMU (kalibrasi & cek offset MPU6050)
 * Pin: SDA 21, SCL 13. Serial 115200. Robot harus DIAM saat kalibrasi.
 * Perintah: c = kalibrasi ulang, p = mode plotter, t = nilai mentah, z = nol-kan sudut gyro.
 * Plotter: accel_raw, gyro_saja, filtered (derajat).
 */
#include <Wire.h>

#define PIN_SDA 21
#define PIN_SCL 13
#define MPU_ADDR 0x68
#define GYRO_LSB  65.5f
#define ACCEL_LSB 16384.0f
#define ALPHA     0.98f      // sama dengan kode utama
#define N_CAL     1000
#define LOOP_US   5000       // 200 Hz, sama dengan kode utama

// offset hasil kalibrasi
float offAx, offAy, offAz, offGx, offGy, offGz;
float sdAx, sdAy, sdAz, sdGx, sdGy, sdGz;

float angF = 0, angG = 0;    // sudut filter & sudut gyro saja (sumbu X)
char mode = 'p';
uint32_t tNext, nPrint = 0;

// Tulis satu register MPU6050.
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg); Wire.write(val);
  Wire.endTransmission();
}

// Baca satu register MPU6050 (dipakai cek WHO_AM_I).
uint8_t mpuRead8(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1);
  return Wire.available() ? Wire.read() : 0xFF;
}

// Baca 6 nilai mentah: accel XYZ dan gyro XYZ.
bool mpuRaw(int16_t *v) {   // v[0..2] = accel XYZ, v[3..5] = gyro XYZ
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) != 14) return false;
  for (int i = 0; i < 7; i++) {
    int16_t x = (Wire.read() << 8) | Wire.read();
    if (i < 3) v[i] = x; else if (i > 3) v[i - 1] = x;   // i==3: suhu
  }
  return true;
}

// Ukur offset & noise tiap sumbu (1000 sampel), cetak tabel hasil.
void calibrate() {
  Serial.println("\n== Kalibrasi offset: JANGAN GERAKKAN ROBOT ==");
  double s[6] = {0}, s2[6] = {0};
  int16_t v[6];
  int n = 0;
  for (int k = 0; k < N_CAL; k++) {
    if (mpuRaw(v)) {
      for (int i = 0; i < 6; i++) { s[i] += v[i]; s2[i] += (double)v[i] * v[i]; }
      n++;
    }
    delayMicroseconds(2000);
  }
  if (n == 0) { Serial.println("GAGAL baca sensor!"); return; }
  float m[6], sd[6];
  for (int i = 0; i < 6; i++) { m[i] = s[i] / n; sd[i] = sqrt(max(0.0, s2[i] / n - (double)m[i] * m[i])); }
  offAx = m[0]; offAy = m[1]; offAz = m[2] - ACCEL_LSB;   // Z seharusnya +1 g saat tegak
  offGx = m[3]; offGy = m[4]; offGz = m[5];
  sdAx = sd[0]; sdAy = sd[1]; sdAz = sd[2]; sdGx = sd[3]; sdGy = sd[4]; sdGz = sd[5];

  float angX = atan2f(m[1], m[2]) * RAD_TO_DEG;
  float angY = atan2f(-m[0], m[2]) * RAD_TO_DEG;

  Serial.printf("Sampel valid: %d dari %d\n", n, N_CAL);
  Serial.println("TABEL_OFFSET,sumbu,rata_raw,offset_satuan,noise_satuan");
  Serial.printf("TABEL_OFFSET,accel X,%.1f,%.4f g,%.4f g\n",  m[0], offAx / ACCEL_LSB, sdAx / ACCEL_LSB);
  Serial.printf("TABEL_OFFSET,accel Y,%.1f,%.4f g,%.4f g\n",  m[1], offAy / ACCEL_LSB, sdAy / ACCEL_LSB);
  Serial.printf("TABEL_OFFSET,accel Z,%.1f,%.4f g,%.4f g\n",  m[2], offAz / ACCEL_LSB, sdAz / ACCEL_LSB);
  Serial.printf("TABEL_OFFSET,gyro X,%.1f,%.3f dps,%.3f dps\n", m[3], offGx / GYRO_LSB, sdGx / GYRO_LSB);
  Serial.printf("TABEL_OFFSET,gyro Y,%.1f,%.3f dps,%.3f dps\n", m[4], offGy / GYRO_LSB, sdGy / GYRO_LSB);
  Serial.printf("TABEL_OFFSET,gyro Z,%.1f,%.3f dps,%.3f dps\n", m[5], offGz / GYRO_LSB, sdGz / GYRO_LSB);
  Serial.printf("Sudut accel saat diam: sumbu X = %.2f deg, sumbu Y = %.2f deg\n", angX, angY);
  Serial.printf("-> salin offset gyro X (%.3f dps) ke catatan; kode utama mengukurnya otomatis saat start.\n", offGx / GYRO_LSB);
  Serial.println("Status: " + String((fabsf(offGx / GYRO_LSB) < 5 && sdGx / GYRO_LSB < 0.5) ? "OK (offset & noise wajar)" : "PERIKSA (offset/noise besar)"));

  angF = angG = 0;   // posisi kalibrasi = 0 deg
}

// Inisialisasi I2C & sensor, cek koneksi, lalu kalibrasi.
void setup() {
  Serial.begin(115200);
  delay(500);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  mpuWrite(0x6B, 0x00);   // bangunkan
  delay(100);
  mpuWrite(0x19, 0x00);   // sample rate
  mpuWrite(0x1A, 0x03);   // DLPF ~42 Hz
  mpuWrite(0x1B, 0x08);   // gyro +-500 dps
  mpuWrite(0x1C, 0x00);   // accel +-2 g

  uint8_t who = mpuRead8(0x75);
  Serial.printf("\nWHO_AM_I = 0x%02X -> %s\n", who,
                (who == 0x68 || who == 0x70 || who == 0x72 || who == 0x98) ? "MPU terdeteksi" : "TIDAK terdeteksi, cek kabel SDA 21 / SCL 13");
  delay(1500);
  calibrate();
  Serial.println("Mode plotter: accel_raw, gyro_saja, filtered (derajat)");
  tNext = micros();
}

// 200 Hz: hitung sudut accel, gyro saja, dan filter; kirim ke plotter 50 Hz.
void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'c') calibrate();
    else if (c == 'p' || c == 't') mode = c;
    else if (c == 'z') angG = angF;
  }
  if ((int32_t)(micros() - tNext) < 0) return;
  tNext += LOOP_US;
  const float dt = LOOP_US / 1e6f;

  int16_t v[6];
  if (!mpuRaw(v)) return;
  // offset accel X/Y dikurangi -> posisi saat kalibrasi menjadi 0 deg (sama seperti trim)
  float ax = v[0] - offAx, ay = v[1] - offAy, az = v[2];   // Z tidak dikurangi supaya tetap 1 g
  float gx = (v[3] - offGx) / GYRO_LSB;
  float accAng = atan2f(ay, az) * RAD_TO_DEG;               // sumbu X (sama dengan TILT_AXIS kode utama)
  angG += gx * dt;                                          // gyro saja -> drift
  angF = ALPHA * (angF + gx * dt) + (1 - ALPHA) * accAng;   // complementary filter

  if (++nPrint % 4) return;                                 // kirim 50 Hz
  if (mode == 'p') {
    Serial.printf("accel_raw:%.2f,gyro_saja:%.2f,filtered:%.2f\n", accAng, angG, angF);
  } else {
    Serial.printf("ax=%d ay=%d az=%d | gx=%d gy=%d gz=%d | gyroX=%.2f dps\n",
                  v[0], v[1], v[2], v[3], v[4], v[5], gx);
  }
}
