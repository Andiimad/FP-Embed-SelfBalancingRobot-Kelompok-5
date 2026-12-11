# FP-Embed-SelfBalancingRobot-Kelompok-5
# Self Balancing Robot dengan Motor JGA25-370

**Kelompok 5**

| Nama              | NRP        |
|:------------------|:-----------|
| Riggy Fahmi Abyan | 5024241045 |
| Andi Abdul Malik Imaddudien | 5024241087 |
| Athaya Khairani Adi | 5024241007 |

## Spesifikasi

| Komponen | Fungsi | Spesifikasi Utama |
|:---------|:-------|:------------------|
| Motor JGA25-370 | Penggerak roda | Motor DC gearbox diameter 25 mm, tegangan 6/12 V (tergantung varian), RPM tergantung rasio gear, poros D 4 mm |
| Driver L298N | Mengatur arah dan kecepatan motor | Dual H-Bridge, suplai motor 5–35 V, arus maks. 2 A per kanal, kontrol PWM |
| ESP32 | Mikrokontroler utama | Dual-core hingga 240 MHz, SRAM 520 KB, Wi-Fi dan Bluetooth, logika 3,3 V |
| Step Down LM2596 | Menurunkan tegangan catu | Input 4,5–40 V, output dapat diatur mulai 1,25 V, arus maks. 3 A |
| MPU6050 | Sensor gerak dan kemiringan | Akselerometer 3 sumbu (±2 sampai ±16 g), giroskop 3 sumbu (±250 sampai ±2000°/s), antarmuka I2C |
| Baterai 18650 | Sumber daya | Li-ion 3.7 V 2500 maH

## Daftar Komponen

| No | Komponen                      |         Harga | Jumlah  |
|:--:|:------------------------------|--------------:|---------|
|  1 | Roda + Coupling (satu pasang) |      Rp90.000 | 1 pasang |
|  2 | Baterai 18650 2500            |      Rp60.000 | 3       |
|  3 | Motor Driver  L298N           |      Rp10.000 | 1       |
|  4 | PCB                           |      Rp17.500 | 1       | 
|  5 | Battery Holder 3S 18650       |       Rp9.000 |    1      |
|  6 | Terminal 3 Pin                |       Rp6.200 | 5       |
|  7 | Terminal 2 Pin                |       Rp5.000 |4|
|  8 | Saklar                        |       Rp3.350 | 1|
|  9 | Sekrup                        |       Rp2.100 | 12|
|    | **Total**                     | **Rp203.150** |

## Latar Belakang

Robot dua roda merupakan penerapan sistem **inverted pendulum** (pendulum terbalik), yaitu sistem yang secara alami tidak stabil. Pusat massa robot berada di atas sumbu roda, sehingga kemiringan sekecil apa pun akan membesar karena gravitasi dan robot jatuh jika tidak dikoreksi.

Untuk tetap tegak, robot harus terus mengukur sudut kemiringannya dan menggerakkan roda ke arah jatuhnya badan agar sumbu roda kembali berada di bawah pusat massa. Pada robot ini, sensor **MPU6050** membaca percepatan dan kecepatan sudut, **ESP32** mengolahnya menjadi sinyal kendali, lalu driver **L298N** menggerakkan dua motor **JGA25-370**.

Tantangan utamanya adalah menjaga keseimbangan saat robot bergerak maju. Untuk berjalan, robot harus sedikit condong ke depan, tetapi kemiringan dan kecepatannya harus tetap terkendali agar tidak jatuh.

## Tujuan

1. Merancang dan membuat robot dua roda yang mampu menyeimbangkan diri.
2. Menerapkan sistem kendali berumpan balik untuk menjaga sudut kemiringan robot.
3. Mencapai target performa berikut:


## Arsitektur Sistem & Wiring Diagram
<p align="center">
<img width="1201" height="709" alt="WhatsApp Image 2026-12-11 at 18 45 39" src="https://github.com/user-attachments/assets/cad36c57-9c14-40ab-9e05-96c26cb8b162" />
<em>Wiring Diagram</em>

<p align="center">
<img width="1321" height="648" alt="WhatsApp Image 2026-12-11 at 18 48 08" src="https://github.com/user-attachments/assets/3fc3fb40-d30d-4721-98c4-67221f47ebec" />
<em>Diagram Blok</em>

## Analisis Kendala & Evaluasi 

1. Beberapa komponen seperti Motor Driver yang sudah ada tidak berfungsi sehingga harus membeli ulang komponen tersebut
2. Beban dari robot tidak stabil antara depan dan belakang sehingga titik seimbang cukup sulit untuk ditentukan
3. Penempatan baterai sebelumnya berada di bagian bawah yang menyebabkan robot lebih mudah jatuh sehingga kami pindah ke bagian atas memanfaatkan sistem Inverted Pendulum
4. Beban dari robot berlebih sehingga untuk kalibrasi memerlukan waktu yang lumayan panjang karena dari motor memerlukan dorongan lebih untuk menyeimbangkan bebannya
5. Perencanaan dan Persiapan Desain diawal kurang matang sehingga design berubah beberapa kali untuk penempatan komponen dan jalur perkabelan

## Dokumentasi

<p align="center">
  <img src="assets/TampakblkgRobot.jpeg" alt="Tampak depan robot" width="400"><br>
  <em>Tampak depan Self Balancing Robot.</em>
</p>

<p align="center">
  <img src="assets/Tampakdpnrobot.jpeg" alt="Rangkaian dan susunan komponen robot" width="400"><br>
  <em>Tampak belakang Self Balancing Robot.</em>
</p>

[Video Demonstrasi robot bergerak maju dan menjalankan self-balance]([https://drive.google.com/file/d/ID_VIDEO/view?usp=sharing](https://drive.google.com/file/d/1sNriYjVbY6Lpfl1Tc7ZLYGTvLQDaPGuf/view?usp=sharing)
