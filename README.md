# FP-Embed-SelfBalancingRobot-Kelompok-5

## 1. Judul & Identitas Kelompok

**Proyek:** Self-Balancing Robot berbasis ESP32
**Kelompok 5**

| Nama | NRP |
|:-----|:----|
| Athaya Khairani Adi | 5024241007 |
| Riggy Fahmi Abyan | 5024241045 |
| Andi Abdul Malik Imaddudien | 5024241087 |


---

## 2. Latar Belakang & Tujuan

### Latar Belakang

Robot dua roda merupakan penerapan sistem **inverted pendulum** (pendulum terbalik), yaitu sistem yang secara alami tidak stabil. Pusat massa robot berada di atas sumbu roda, sehingga kemiringan sekecil apa pun akan membesar karena gravitasi, dan robot jatuh jika tidak dikoreksi.

Untuk tetap tegak, robot harus terus mengukur sudut kemiringannya dan menggerakkan roda ke arah jatuhnya badan, agar sumbu roda kembali berada di bawah pusat massa. Pada robot ini:
- sensor **MPU6050** membaca percepatan dan kecepatan sudut,
- **ESP32** mengolahnya menjadi sinyal kendali 200 kali per detik,
- driver **L298N** menggerakkan dua motor **JGA25-370** yang dilengkapi encoder.

Tantangan utamanya adalah menjaga keseimbangan saat robot bergerak maju. Untuk berjalan, robot harus sedikit condong ke depan, tetapi kemiringan dan kecepatannya harus tetap terkendali agar tidak jatuh.

### Tujuan

1. Merancang dan membuat robot dua roda yang mampu menyeimbangkan diri.
2. Menerapkan sistem kendali berumpan balik (complementary filter + PID) untuk menjaga sudut kemiringan robot.
3. Mencapai target performa berikut:

| Target performa | Hasil yang dicapai | Status |
|---|---|---|
| Berdiri seimbang di tempat ≥ 30 detik | ≥ 60 detik pada uji web (masih berdiri saat log diunduh); 70,7 detik pada log Bluetooth | Tercapai |
| Belok kiri/kanan dari HP tanpa jatuh | Berputar di tempat dan tetap seimbang | Tercapai |
| Berjalan maju tanpa jatuh (jarak & kecepatan) | Berjalan maju ±5–10 detik lalu jatuh (jarak tidak terukur); saat tetap seimbang, perpindahan maksimal 0,08 m dan kecepatan maksimal 0,10 m/s | Belum tercapai |

---

## 3. Spesifikasi Hardware & Bill of Materials (BOM)

### Spesifikasi komponen

| Komponen | Fungsi | Spesifikasi Utama |
|:---------|:-------|:------------------|
| ESP32 DevKit | Mikrokontroler utama | Dual-core hingga 240 MHz, SRAM 520 KB, Wi-Fi dan Bluetooth, logika 3,3 V |
| MPU6050 | Sensor IMU (gerak & kemiringan) | Akselerometer 3 sumbu dan giroskop 3 sumbu, I2C. Dipakai pada ±2 g dan ±500 °/s |
| Motor JGA25-370 + encoder (2 buah) | Penggerak roda | Motor DC gearbox Ø 25 mm, 12 V, 170 rpm, poros D 4 mm; encoder quadrature 3300 hitungan per putaran roda |
| Driver L298N | Mengatur arah dan kecepatan motor | Dual H-Bridge, suplai motor 5–35 V, arus maks. 2 A per kanal, PWM 10 kHz |
| Step Down LM2596 | Menurunkan tegangan untuk logika | Input 4,5–40 V, output dapat diatur mulai 1,25 V, arus maks. 3 A |
| Baterai 18650 (3 buah, susunan 3S) | Sumber daya | Li-ion 3,7 V 2500 mAh per sel → 11,1 V nominal (12,6 V penuh) |
| Roda | Roda penggerak | Diameter 65 mm (1 putaran = 0,204 m) |
| Casing / sasis | Rangka robot, 2 deck (baterai di deck atas) | Cetak 3D dengan filamen Elegoo |

### Bill of Materials (BOM)

| No | Komponen | Jumlah | Harga |
|:--:|:---------|:------:|------:|
| 1 | Roda + Coupling | 1 pasang | Rp90.000 |
| 2 | Baterai 18650 2500 mAh | 3 | Rp60.000 |
| 3 | Motor Driver L298N | 1 | Rp10.000 |
| 4 | PCB | 1 | Rp17.500 |
| 5 | Battery Holder 3S 18650 | 1 | Rp9.000 |
| 6 | Terminal 3 Pin | 5 | Rp6.200 |
| 7 | Terminal 2 Pin | 4 | Rp5.000 |
| 8 | Saklar | 1 | Rp3.350 |
| 9 | Sekrup | 12 | Rp2.100 |
| | **Total** | | **Rp203.150** |

Harga pada tabel adalah total per baris.

---

## 4. Arsitektur Sistem & Wiring Diagram

### Blok diagram sistem

<p align="center">
<img width="1321" height="648" alt="Diagram Blok" src="https://github.com/user-attachments/assets/3fc3fb40-d30d-4721-98c4-67221f47ebec" /><br>
<em>Diagram Blok</em>
</p>

Alur data:
1. MPU6050 dibaca lewat I2C.
2. Complementary filter menghasilkan sudut kemiringan.
3. PID sudut menghitung PWM.
4. Kompensasi deadzone diterapkan, lalu L298N menggerakkan motor kiri/kanan.
5. Encoder roda memberi umpan balik kecepatan dan posisi ke loop luar.
6. ESP32 juga menjalankan WiFi access point + halaman web untuk kendali dan tuning dari HP.

### Wiring diagram

<p align="center">
<img width="1201" height="709" alt="Wiring Diagram" src="https://github.com/user-attachments/assets/cad36c57-9c14-40ab-9e05-96c26cb8b162" /><br>
<em>Wiring Diagram</em>
</p>

### Tabel pinout

| Perangkat | Pin perangkat | Pin ESP32 | Keterangan |
|---|---|---|---|
| MPU6050 | SDA | GPIO 21 | I2C 400 kHz, alamat 0x68 |
| MPU6050 | SCL | GPIO 13 | |
| MPU6050 | VCC / GND | 3V3 / GND | |
| L298N | IN1 / IN2 | GPIO 25 / GPIO 26 | Motor kiri, PWM 10 kHz 8 bit |
| L298N | IN3 / IN4 | GPIO 18 / GPIO 19 | Motor kanan, PWM 10 kHz 8 bit |
| L298N | ENA / ENB | jumper ke 5V | Selalu aktif; kecepatan diatur lewat PWM di pin IN |
| Encoder kiri | A / B | GPIO 32 / GPIO 33 | Interrupt CHANGE (quadrature ×4) |
| Encoder kanan | A / B | GPIO 4 / GPIO 5 | Interrupt CHANGE (quadrature ×4) |
| Encoder (kiri & kanan) | VCC / GND | 3V3 / GND | Diberi 3,3 V agar sinyal aman untuk ESP32 |

### Power management (pemisah daya logika & motor)

Skema pembagian daya ada pada wiring diagram di atas. Jalur daya motor dan jalur daya logika dipisah. Baterai langsung memberi daya ke driver motor L298N, sedangkan Step Down LM2596 hanya menurunkan tegangan baterai untuk ESP32. MPU6050 kemudian mendapat daya dari pin 3V3 ESP32, yaitu dari regulator internal ESP32. Dengan begitu, lonjakan arus motor saat menyeimbangkan tidak menjatuhkan tegangan ESP32 dan MPU6050.

---

## 5. Implementasi Metode (Inti Teknis)

Kode utama: [`src/sbr_kelompok5_main.ino`](src/sbr_kelompok5_main.ino).

- Loop kontrol berjalan **200 Hz**. Waktunya diatur timer `esp_timer` dan jalan di core 1.
- WiFi/web server berjalan di core 0, supaya komunikasi tidak mengganggu kontrol.

### 5.1 Data Akuisisi & Filtering: Complementary Filter

**Akuisisi.** MPU6050 dibaca langsung lewat register I2C, tanpa library.
- Setelan sensor: ±2 g, ±500 °/s, filter bawaan (DLPF) 42 Hz.
- Sudut accelerometer: `accAngle = atan2(ay, az)`, pada sumbu X yang sejajar poros roda.
- Laju gyro: `gyroRate = gx / 65,5` (°/s).

**Kalibrasi bias gyro.** Setiap robot dinyalakan, kode mengambil rata-rata 400 bacaan gyro saat robot diam (terukur 0,69 °/s). Nilai ini dikurangkan dari setiap bacaan berikutnya.

**Complementary filter.** Rumusnya:

```
angle = α · (angle + gyroRate · dt) + (1 − α) · accAngle        α = 0,981, dt = 5 ms
```

- **Gyro** (bobot 98 %) memberi sudut yang halus dan cepat, tetapi melenceng (drift) bila dipakai sendiri. Hasil uji: 30,8° dalam 70 detik.
- **Accelerometer** (bobot 2 %) tidak drift, tetapi sangat berisik karena getaran motor. Hasil uji: noise 7,1°.
- **Gabungannya** halus dan tidak melenceng. Lihat hasil di bagian 6.1.

Pengaman tambahan:
- Kontrol baru aktif bila sudut dalam ±3° dari titik seimbang **dan** gyro < 40 °/s, jadi robot tidak mulai saat masih terayun.
- Motor mati bila kemiringan > 17° (robot jatuh).

### 5.2 Sistem Kontrol: PID bertingkat (cascade)

```
           ┌──────── Loop luar 50 Hz (encoder) ────────┐     ┌──────── Loop dalam 200 Hz (sudut) ────────┐
v_target → │ condong = −Kv·(v − v_target) − Kpos·Δposisi│ →   │ setpoint = trim + condong                  │ → PWM → motor
           └────────────────────────────────────────────┘     │ PWM = Kp·e + Ki·∫e dt + Kd·gyroRate        │
                                                               └────────────────────────────────────────────┘
```

**Loop dalam (PID sudut, 200 Hz).**
- Error: `e = sudut − setpoint`.
- Output: `PWM = Kp·e + Ki·∫e·dt + Kd·gyroRate`.
- Suku D memakai laju gyro langsung, bukan turunan error, sehingga lebih halus dan tidak melonjak saat setpoint berubah.
- Integral dibatasi ±80 PWM (anti-windup).
- Setpoint berubah paling cepat 25 °/s.

**Kompensasi deadzone.** Motor baru berputar di atas PWM ±40–50 (lihat 6.2). Output PID 1–255 digeser menjadi `dz…255` (dz = 42 kiri, 40 kanan), sehingga koreksi kecil langsung memutar roda.

**Loop luar (encoder, 50 Hz).** Loop ini mengatur sudut condong (maksimal ±5°):
- **Kv:** kalau roda terlalu cepat, robot dibuat condong ke belakang untuk mengerem.
- **Kpos:** saat diam, robot ditarik kembali ke posisi awal, jadi robot tidak berjalan sendiri.
- **Maju/mundur:** kecepatan target `vfwd` ditambah condong awal `ftilt`.
- **Belok:** selisih PWM kiri-kanan.

**Proses tuning.** Parameter diubah langsung (tanpa upload ulang) lewat perintah Bluetooth atau halaman web, lalu disimpan di memori flash. Setiap percobaan direkam di log 50 Hz dan dianalisis. Ringkasan tahapan dari total 476 percobaan:

| Tahap | Setelan / perubahan | Percobaan | Terlama (s) | Hasil |
|---|---|---|---|---|
| 1 | Encoder OFF, Kp 18, Kd 1,0–2,0 | 41 | 258,8 | Bisa berdiri, tapi berjalan sendiri |
| 2 | Loop encoder ON, Kv 0,6–2,5 | 49 | 134,7 | Lebih konsisten |
| 3 | Kp 20–28, Kd 0,6–1,3 | 140 | 151,2 | Bergetar cepat setelah baterai dicas |
| 4 | Kp 23, Ki 0,3, Kd 0,4, Kpos 0,25 | 47 | 164,3 | Stabil (posisi baterai awal) |
| 5 | Baterai dipindah ke deck atas | 180 | 26,7 | Hampir selalu jatuh < 1 s (arah sensor terbalik) |
| 6 | Arah sensor dibalik, deadzone 52→42 | 6 | 93,3 | Stabil kembali, masih bergetar |
| 7 | Kp 21, deadzone 42/40, trim dicari | 11 | 44,3 | Condong ke satu arah |
| 8 | Kp 21, Ki 0,3, Kd 0,4, trim diukur +0,1° | 2 | 70,7 | Stabil, getaran hilang |
| 9 | Uji web: Kp 21–29, trim −0,9…+0,6° | 9 | **≥ 60,2** | **Stabil**: 4 dari 9 rekaman berdiri ≥ 37 s; dengan Kp 29, Ki 0,6, Kd 0,6 tidak pernah jatuh |
| 10 | **Setelan akhir**: Kp 53, Ki 32, Kd 0,5, trim −0,7° | – | – | Disetel setelah rekaman log terakhir (belum ada log) |

**Parameter akhir:**

| Parameter | Nilai | Parameter | Nilai |
|---|---|---|---|
| Kp | 53 | Kv (gain kecepatan) | 2,2 |
| Ki | 32 | Kpos (kunci posisi) | 0,25 |
| Kd | 0,5 | Deadzone kiri / kanan | 42 / 40 PWM |
| **Setpoint (trim)** | **−0,7°** | Alpha filter | 0,981 |
| Batas jatuh | ±17° | Kekuatan belok | 38 PWM |
| Condong maju/mundur | 2,6° | Dorongan roda (`dff`) | 0 (mati) |

**Setpoint sudut keseimbangan.** Trim awalnya diukur +0,1° dengan fitur "Ukur trim": robot ditahan tegak di titik seimbangnya, lalu rata-rata sudutnya disimpan. Setelah itu trim disetel ulang saat uji coba lewat web: mula-mula **+0,6°** (robot berdiri ≥ 57 s), lalu digeser sedikit demi sedikit sambil robot berdiri sampai **−0,7°**, nilai terakhir pada percobaan ke-9 (lihat 6.3c).

### 5.3 Kode program

| File | Isi |
|---|---|
| [`src/sbr_kelompok5_main.ino`](src/sbr_kelompok5_main.ino) | Kode utama: balancing + kendali WiFi (web di `http://192.168.4.1`, WiFi `SBR-Kelompok5`) |
| [`test/sbr_kalibrasi_imu.ino`](test/sbr_kalibrasi_imu.ino) | Uji modul IMU: cek koneksi, ukur offset & noise sensor |
| [`test/sbr_uji_motor.ino`](test/sbr_uji_motor.ino) | Uji modul motor: arah putar, sapuan PWM (deadzone), PWM manual |

---

## 6. Hasil Pengujian & Data Eksperimen

Semua angka di bagian ini diambil dari **log data asli robot**. Robot mengirim data lewat Bluetooth ke laptop selama uji coba 10–11 Desember 2026, 50 sampel per detik.

### 6.1 Data sudut & respon keseimbangan

#### 6.1a Sudut raw vs filtered (complementary filter)

Datanya diambil dari percobaan balancing terpanjang di log Bluetooth (Kp 21, Ki 0,3, Kd 0,4, trim +0,1°; 70,7 s). Tiga sudut dibandingkan:
- **accel raw:** sudut yang dihitung dari accelerometer saja.
- **gyro saja:** integrasi gyro saja.
- **complementary filter:** hasil filter yang dipakai kontrol.

| Besaran | accel raw | gyro saja | complementary filter |
|---|---|---|---|
| Noise (simpangan baku terhadap sudut filter) | 7,10° | – | acuan |
| Drift di akhir percobaan (70,7 s) | tidak drift | **30,8°** | tidak drift |
| Sifat | berisik karena getaran motor | halus, tapi terus melenceng | **halus dan tidak melenceng** |

Accelerometer tidak drift tetapi sangat berisik. Gyro halus tetapi melenceng terus. Complementary filter menggabungkan keduanya (98 % gyro, 2 % accel), sehingga hasilnya halus dan tetap akurat dalam jangka panjang.

#### 6.1b Respon osilasi sudut saat menjaga keseimbangan

Data yang dianalisis: sudut hasil filter, setpoint (sudut target dari loop encoder), dan PWM keluaran PID.

| Parameter | Nilai |
|---|---|
| Lama berdiri | 70,7 s (43,7 s tanpa disentuh) |
| Sudut rata-rata | +0,02° |
| Error RMS (sudut − setpoint) | 1,87° |
| Simpangan maksimum | 13,0° |
| Frekuensi osilasi | 1,85 Hz |
| Output PWM rata-rata (mutlak) | 21 dari 255 |

Robot berosilasi kecil di sekitar titik seimbang dengan frekuensi sekitar 1,85 Hz dan amplitudo umumnya di bawah ±2°. Output PID selalu berlawanan arah dengan kemiringan, sehingga robot terus mengoreksi posisinya dan tetap tegak.

---

### 6.2 Hasil uji modul

Kode uji modul terpisah dari kode utama, tersedia di folder `test/`:
- `sbr_kalibrasi_imu.ino`: cek koneksi MPU6050, ukur offset dan noise accel/gyro.
- `sbr_uji_motor.ino`: uji arah putar tiap roda, sapuan PWM 0–255 untuk mencari deadzone, dan PWM manual.

Data di bawah berasal dari pengujian yang sama yang dilakukan dengan kode utama (perintah `motor`, `recal` dan `trim`).

#### 6.2a Uji IMU (MPU6050)

| Pengujian | Hasil | Status |
|---|---|---|
| Koneksi I2C (alamat 0x68, SDA 21 / SCL 13) | Sensor terbaca terus selama seluruh uji coba | OK |
| Offset (bias) gyro saat diam | 0,690 °/s (batas wajar < 5 °/s), dikoreksi otomatis tiap start | OK |
| Noise sudut hasil filter saat diam (62 s) | 0,026° | OK |
| Drift sudut hasil filter saat diam (62 s) | 0,08° | tidak ada drift |
| Noise accelerometer mentah saat diam | 0,23° (sumbu X), 0,12° (sumbu Y) | OK |
| Offset titik seimbang (trim) | +0,10° (diukur saat robot ditahan tegak 5 s); setelan akhir memakai −0,7° | tersimpan |
| Sumbu kemiringan | Sumbu X (saat robot bersandar, accel X = −18,6°, sedangkan Y hanya −1,8°) | X dipakai |

Tanpa koreksi, offset gyro 0,69 °/s akan membuat sudut melenceng sekitar 41° tiap menit.

#### 6.2b Uji motor DC: arah putar

Pada uji ini robot diangkat, lalu kedua roda diberi PWM yang sama. Nilai positif berarti roda berputar maju (3300 hitungan encoder = 1 putaran roda).

| No | Perintah | Encoder kiri | Encoder kanan | Hasil |
|---|---|---|---|---|
| 1 | maju PWM 130, 1,5 s | −2938 | +2939 | Encoder kiri terbalik, lalu tandanya dibalik (`elsign = −1`) |
| 2 | maju PWM 130, 1,5 s | +2180 | +2179 | Sesuai |
| 3 | maju PWM 150, 0,8 s | +1206 | +1205 | Sesuai |
| 4 | mundur PWM 150, 0,8 s | −1175 | −1176 | Sesuai |
| 5 | maju PWM 90, 0,8 s | +487 | +486 | Sesuai |
| 6 | mundur PWM 90, 0,8 s | −614 | −614 | Sesuai |
| 7 | maju PWM 150, 0,8 s | 0 | +2379 | Encoder kiri tidak terbaca (kabel putus), lalu disambung ulang |
| 8 | mundur PWM 150, 0,8 s | −1 | −372 | Encoder kiri tidak terbaca (kabel putus) |
| 9 | maju PWM 150, 2 s | +4135 | +4134 | Sesuai |
| 10 | maju PWM 110, 1 s | +1010 | +998 | Sesuai |

Setelah tanda encoder kiri diperbaiki dan kabelnya disambung ulang, semua uji arah sesuai. Selisih kecepatan kiri-kanan di bawah 2 %.

#### 6.2c Uji motor DC: PWM dan deadzone

Kecepatan pada tabel adalah rata-rata selama perintah berjalan, termasuk waktu percepatan.

| PWM | rpm kiri | rpm kanan | Roda berputar? |
|---|---|---|---|
| 20 | 0,0 | 0,0 | tidak |
| 30 | 0,0 | 0,0 | tidak |
| 40 | 0,0 | 0,2 | tidak / hampir |
| 50 | 0,8 | 0,5 | mulai berputar |
| 60 | 4,1 | 3,5 | ya |
| 70 | 7,3 | 6,1 | ya |
| 80 | 10,6 | 11,9 | ya |
| 90 | 11,1 | 11,0 | ya |
| 110 | 18,4 | 18,1 | ya |
| 150 | 27,4 | 27,4 | ya |

| Hasil | Kiri | Kanan |
|---|---|---|
| PWM minimum roda mulai berputar (deadzone) | ±50 | ±40–50 |
| Deadzone yang dipakai di kode utama | 42 | 40 |

Di bawah PWM ±40–50 gesekan gearbox lebih besar dari tenaga motor, sehingga roda tidak berputar. Kode utama mengatasinya dengan kompensasi deadzone: PWM kontrol 1–255 digeser menjadi 42–255 (kiri) dan 40–255 (kanan), jadi koreksi kecil dari PID langsung memutar roda. PWM 20–80 diuji satu roda bergantian selama 0,7 s; PWM 90 ke atas diuji dua roda bersamaan.

---

### 6.3 Tabel pengujian performa

Belum ada pengujian di lintasan khusus. Tabel ini memuat hasil uji keseimbangan dasar dan uji gerak yang sudah dilakukan.
- **Jarak tempuh:** perpindahan roda menurut encoder. 1 putaran roda = 0,204 m untuk roda Ø 65 mm.
- **Waktu tempuh:** lama kontrol aktif sampai robot jatuh atau dimatikan.

#### 6.3a Uji gerak (perintah maju/mundur/belok)

| Percobaan ke- | Perintah | Jarak tempuh (m) | Waktu tempuh (s) | Status | Keterangan |
|---|---|---|---|---|---|
| 1 | Maju | ≈ 0,20 | 18,6 | Jatuh | Kp 18, encoder kiri belum diperbaiki |
| 2 | Mundur | ≈ 0,10 | 3,9 | Jatuh | |
| 3 | Maju & mundur | tidak terbaca | 85,1 | Jatuh | Seimbang 85 s lalu jatuh; data encoder kiri bermasalah |
| 4 | Maju, condong 0,3° | ≈ 0,09 | 12,5 | Jatuh | Hampir tidak bergerak |
| 5 | Mundur | ≈ 0,08 | 1,1 | Jatuh | |
| 6 | Maju | ≈ 0,08 | 27,3 | Jatuh | Seimbang lalu jatuh |
| 7 | Maju & mundur, condong 0,8° | ≈ 0,04 | 5,7 | Jatuh | Condong ke depan +7–10° lalu jatuh |
| 8 | Mundur | ≈ 0 | 0,6 | Jatuh | |
| 9 | Maju & mundur | 0,08 | 80,8 | Berhasil | Tetap berdiri selama diberi perintah, tapi hampir tidak berpindah |
| 10 | Mundur | ≈ 0,01 | 26,8 | Jatuh | Seimbang lalu jatuh |
| 11 | Maju (web), condong 2,6° | robot berjalan (tidak diukur) | ± 10 | Jatuh | Uji lewat web WiFi dari HP, pengamatan langsung |
| 12 | Maju (web) | robot berjalan (tidak diukur) | ± 5 | Jatuh | Pengamatan langsung |
| 13 | Belok kiri (web) | berputar di tempat | – | Berhasil | Tetap seimbang selama berbelok |
| 14 | Belok kanan (web) | berputar di tempat | – | Berhasil | Tetap seimbang selama berbelok |

Rekap: 14 percobaan gerak, 3 berhasil dan 11 jatuh. Belok sudah bisa, maju/mundur **belum stabil**.

Pada percobaan ke-9 (perintah maju dan mundur selama 80,8 s), data encoder menunjukkan: robot tetap seimbang, tetapi hanya berpindah maksimal 0,08 m dengan kecepatan maksimal 0,10 m/s.

**Penyebab maju/mundur belum stabil.** Robot bergerak dengan cara mencondongkan setpoint ke arah gerak.
- **Condong kecil (0,3°):** PWM yang dihasilkan hanya 20–40, masih di bawah deadzone motor. Roda hampir tidak berputar.
- **Condong besar (0,8°–2,6°):** badan robot miring lebih dulu sebelum roda sempat mengejar, lalu jatuh dalam 5–10 detik.

Belok berhasil karena hanya memberi selisih PWM antara roda kiri dan kanan tanpa mengubah sudut keseimbangan.

#### 6.3b Uji keseimbangan di tempat (baterai di deck atas)

Kriteria status:
- **Berhasil:** robot berdiri ≥ 30 detik.
- **Jatuh:** robot jatuh sebelum 30 detik.

| Percobaan ke- | Setelan | Jarak tempuh (m) | Waktu tempuh (s) | Error RMS (°) | Status |
|---|---|---|---|---|---|
| 1 | Kp 23, trim 0° | -0,057 | 93,7 | 1,30 | Berhasil |
| 2 | Kp 23, trim +1° | -0,039 | 0,3 | 10,63 | Jatuh |
| 3 | Kp 23, trim +1° | +0,725 | 9,3 | 4,05 | Jatuh |
| 4 | Kp 23, trim +1° | -0,086 | 5,3 | 1,76 | Jatuh |
| 5 | Kp 23, trim 0° | -0,590 | 26,5 | 3,87 | Jatuh |
| 6 | Kp 23, trim 0° | +0,041 | 24,5 | 1,56 | Jatuh |
| 7 | Kp 23, trim 0° | +0,049 | 54,0 | 2,92 | Berhasil |
| 8 | Kp 18, deadzone 32/30 | +0,092 | 6,9 | 3,55 | Jatuh |
| 9 | Kp 18, deadzone 42/40 | +1,050 | 72,5 | 3,72 | Berhasil |
| 10 | Kp 21, trim −1,8° | +0,082 | 9,3 | 3,90 | Jatuh |
| 11 | Kp 21, trim −1,8° | -0,022 | 10,6 | 4,39 | Jatuh |
| 12 | Kp 21, trim −1,8° | -0,008 | 18,2 | 3,73 | Jatuh |
| 13 | Kp 21, trim −0,5° | +0,796 | 7,1 | 8,22 | Jatuh |
| 14 | Kp 21, trim −1,0° | +0,225 | 6,0 | 5,55 | Jatuh |
| 15 | Kp 21, trim −1,0° | +0,950 | 13,0 | 7,28 | Jatuh |
| 16 | Kp 21, trim −1,0° | +0,259 | 4,0 | 5,01 | Jatuh |
| 17 | Kp 21, trim −1,0°, Kv 2,2 | +0,055 | 3,7 | 5,80 | Jatuh |
| 18 | Kp 21, trim −1,0°, Kv 2,2 | +0,572 | 11,5 | 4,13 | Jatuh |
| 19 | Kp 21, trim −1,4°, Kv 2,2 | -0,020 | 41,2 | 3,42 | Berhasil |
| 20 | Kp 21, trim −1,4°, Kv 2,2 | +3,343 | 44,6 | 5,18 | Berhasil |
| 21 | Kp 21, Kd 0,4, trim +0,1° | +0,006 | 53,9 | 2,34 | Berhasil |
| 22 | Kp 21, Kd 0,4, trim +0,1° | +0,096 | 70,7 | 1,87 | Berhasil |

Rekap: 22 percobaan, 7 berhasil dan 15 jatuh. Waktu terlama 93,7 s. Dua percobaan terakhir (Kp 21, Kd 0,4, trim +0,1°) **keduanya berhasil**, dengan error RMS terkecil di antara percobaan setelan Kp 21.

Catatan tabel 3b:
- Percobaan di bawah 0,2 detik tidak dihitung.
- **Jarak tempuh:** posisi roda di akhir dikurangi posisi di awal (+ maju, − mundur). Robot hanya bergeser maju-mundur untuk menjaga keseimbangan; robot tidak diperintah berjalan.
- **Waktu tempuh:** dihitung dari jam robot.


#### 6.3c Uji keseimbangan lewat web (rekaman log web)

Data diambil dari file log yang diunduh di halaman web robot (tab Data → Unduh log). Log web menyimpan **60 detik terakhir** saat robot aktif. Kalau robot masih berdiri saat log diunduh, waktu sebenarnya **lebih lama** dari yang tercatat; itu ditandai dengan "≥".

| Percobaan ke- | Rekaman | Setelan (terekam di log) | Jarak tempuh (m) | Waktu tempuh (s) | Error RMS (°) | Status |
|---|---|---|---|---|---|---|
| 1 | log (3) | Kp 29, Ki 0,3, Kd 0,5, trim 0° | +0,225 | ≥ 60,2 | 2,47 | Berhasil (masih berdiri) |
| 2 | log (4) | Kp 23 → 21, Kd 0,5 → 0,4, trim 0 → +0,1° (diubah saat berdiri) | +0,196 | ≥ 60,2 | 2,30 | Berhasil (masih berdiri) |
| 3 | log (5) | Kp 29, Ki 0,3, Kd 0,5, trim 0° | +0,014 | 0,7 | 8,19 | Jatuh |
| 4 | log (5) | trim 13,7° (salah input) | +0,020 | 1,7 | 4,67 | Jatuh |
| 5 | log (5) | **Kp 21, Ki 0,3, Kd 0,1, trim +0,6°** | +0,325 | **≥ 57,1** | 2,56 | Berhasil (masih berdiri) |
| 6 | log (6) | **Kp 29, Ki 0,6, Kd 0,6, trim +0,6°** | +0,016 | ≥ 7,0 | **1,31** | Masih berdiri saat log diunduh (rekaman terlalu pendek untuk dinilai) |
| 7 | log (7) | Kp 29, Ki 0,6, Kd 0,6, trim +0,6° | -0,006 | 4,6 | 1,24 | Dimatikan, tidak jatuh |
| 8 | log (7) | Kp 29, Ki 0,6, Kd 0,6, trim +0,6° | +0,000 | 4,4 | **0,80** | Dimatikan, tidak jatuh |
| 9 | log (7) | **Kp 29, Ki 0,6, Kd 0,6**, trim diubah +0,6° → −0,9° → −0,7° saat berdiri | -0,145 | **≥ 37,5** | 1,30 | Berhasil (masih berdiri) |

Rekap: 9 percobaan, **4 berhasil**, 2 jatuh, dan 3 berhenti tanpa jatuh (rekaman terlalu pendek untuk dinilai). Keempat percobaan yang berhasil masih berdiri saat log diunduh (≥ 37–60 detik). Kedua percobaan yang jatuh terjadi di awal (0,7 s) dan saat trim salah input (13,7°). Dengan setelan Kp 29, Ki 0,6, Kd 0,6 (percobaan 6–9), robot **tidak pernah jatuh** dan error RMS-nya paling kecil (0,80–1,31°), jadi osilasinya paling halus di antara semua rekaman. Pada percobaan ke-9 trim diubah sambil robot berdiri, dan robot tetap seimbang dengan simpangan maksimal 9,6°.

Catatan tabel 3c:
- Kolom Setelan diisi dari baris parameter yang terekam di log. Setelan akhir (Kp 53, Ki 32, Kd 0,5, trim −0,7°, bagian 5.2) disetel setelah rekaman ini, sehingga belum ada log dengan nilai tersebut.
- **Jarak tempuh:** posisi roda di akhir dikurangi posisi di awal (+ maju, − mundur).

---

## 7. Analisis Kendala & Evaluasi

### Kendala umum selama pembuatan

1. **Komponen rusak:** beberapa komponen, seperti motor driver yang sudah ada, tidak berfungsi sehingga harus dibeli ulang.
2. **Beban tidak seimbang depan-belakang:** titik seimbang sulit ditentukan. Solusinya, titik seimbang diukur langsung dengan fitur "Ukur trim" (+0,1°), lalu disetel ulang lewat web sampai −0,7° saat uji akhir.
3. **Posisi baterai:** baterai yang awalnya di bawah membuat robot lebih mudah jatuh, lalu dipindah ke deck atas.
   - Pusat massa yang lebih tinggi membuat pendulum terbalik jatuh lebih lambat, sehingga motor punya waktu lebih untuk mengoreksi.
   - Akibatnya, arah sensor dan parameter harus disesuaikan ulang (lihat no. 5–6 di tabel berikut).
4. **Robot berat:** motor perlu dorongan lebih besar untuk menyeimbangkan beban, sehingga kalibrasi dan tuning memakan waktu cukup lama.
5. **Perencanaan desain awal kurang matang:** desain berubah beberapa kali untuk penempatan komponen dan jalur kabel.

### Masalah teknis & solusi (dari log data)

| No | Masalah teknis | Cara ditemukan | Solusi yang diterapkan |
|---|---|---|---|
| 1 | **Deadzone motor:** roda tidak berputar di bawah PWM ±40–50 | Uji sapuan PWM (bagian 6.2) | Kompensasi deadzone: PWM digeser menjadi 42–255 (kiri) dan 40–255 (kanan) |
| 2 | **Getaran ±10 kali/detik** dengan baterai di atas | Output motor kecil berganti arah terus | Deadzone 52/50 → 42/40 agar koreksi kecil tidak menghentak; Kp 23 → 21 |
| 3 | **Getaran mekanis mengganggu IMU** | Sudut accelerometer berisik ±7° saat motor bekerja | Complementary filter α 0,981 + filter bawaan MPU6050 42 Hz |
| 4 | **Drift gyro** | Sudut "gyro saja" melenceng 30,8° dalam 70 s | Kalibrasi bias gyro tiap start + koreksi accelerometer di filter |
| 5 | **Titik berat (CoG) berubah** setelah baterai dipindah ke deck atas, robot jatuh < 1 detik | Tes roda di lantai: roda mendorong berlawanan arah kemiringan | Tanda sudut sensor dibalik (`asign −1`), lalu tuning ulang |
| 6 | **Penurunan/kenaikan tegangan baterai:** robot bergetar cepat (±150–230 °/s) setelah baterai dicas penuh | Data gyro berganti tanda tiap 20 ms | Kd diturunkan 0,9 → 0,4 (motor ±14 % lebih kencang saat baterai penuh) |
| 7 | **Robot berjalan sendiri lalu jatuh** | Saat encoder OFF, posisi robot tidak dikendalikan | Loop luar encoder: kendali kecepatan (Kv) + kunci posisi (Kpos) |
| 8 | **Encoder kiri terbalik, lalu putus-nyambung** | Uji arah motor: hitungan kiri negatif atau diam | Tanda encoder kiri dibalik, kabel disambung ulang, kode diberi pengaman encoder putus |
| 9 | **Kontrol aktif saat robot masih terayun** | Kecepatan sudut saat aktif mencapai 118 °/s | Kontrol hanya aktif bila gyro < 40 °/s |
| 10 | **Robot jatuh saat berjalan maju** setelah 5–10 detik | Uji web dari HP (condong 2,6°) | **Belum terselesaikan.** Sudah disiapkan dorongan PWM langsung (`dff`) dengan condong kecil, belum diuji |

### Evaluasi

- **Keseimbangan sudah tercapai:** robot berdiri stabil 70,7 s (log Bluetooth, error RMS 1,87°), dan ≥ 37–60 s pada 4 dari 9 rekaman uji web. Dengan setelan Kp 29, Ki 0,6, Kd 0,6, robot tidak pernah jatuh di 4 rekaman. Hasil ini didapat dari kombinasi filter, PID, kompensasi deadzone dan loop encoder.
- **Kelemahan utama ada pada gerak maju:**
  - Dengan condong kecil, PWM masih di bawah deadzone, jadi roda tidak berputar.
  - Dengan condong besar, badan miring lebih dulu sebelum roda mengejar, lalu robot jatuh.
- **Perbaikan berikutnya:** uji fitur dorongan roda langsung (`dff`), turunkan berat robot, dan ukur ulang deadzone saat baterai penuh dan saat hampir habis.

---

## 8. Kesimpulan & Video Demonstrasi

### Kesimpulan

1. **Sensor dan filter:** MPU6050 dengan complementary filter (α 0,981) berhasil meredam noise accelerometer (7,1°) dan drift gyro (30,8° per 70 s). Hasilnya sudut yang halus dan stabil.
2. **Motor:** motor, driver L298N dan encoder berfungsi. Arah putar sudah benar, dan deadzone ±40–50 PWM dikompensasi di kode.
3. **Keseimbangan:** robot **sudah mampu berdiri seimbang dengan stabil**. Pada log Bluetooth robot berdiri **70,7 detik** (error RMS 1,87°, osilasi 1,85 Hz). Pada uji web, 4 dari 9 percobaan masih berdiri saat log diunduh (≥ 37–60 detik), dan dengan setelan Kp 29, Ki 0,6, Kd 0,6 robot tidak pernah jatuh (error RMS 0,80–1,31°). Setelan akhir: Kp 53, Ki 32, Kd 0,5, setpoint −0,7°.
4. **Belok:** robot **sudah bisa belok kiri/kanan** dari HP lewat halaman web sambil tetap seimbang.
5. **Gerak maju/mundur:** **belum stabil**. Robot berjalan maju sekitar 5–10 detik lalu jatuh. Jarak tempuh dan kecepatan maju tanpa jatuh belum memenuhi target.

### Video Demonstrasi

[Video demonstrasi robot menjalankan self-balance dan berbelok di tempat](https://drive.google.com/file/d/1eeiUMf0IrrnTn0tElsDtTz99BA4zhzY1/view?usp=sharing)

### Dokumentasi

<p align="center">
  <img src="assets/TampakblkgRobot.jpeg" alt="Tampak depan robot" width="400"><br>
  <em>Tampak depan Self-Balancing Robot</em>
</p>

<p align="center">
  <img src="assets/Tampakdpnrobot.jpeg" alt="Tampak belakang robot" width="400"><br>
  <em>Tampak belakang Self-Balancing Robot</em>
</p>
