# Rangkuman Proyek Robot Self-Balancing — Bahan Laporan

**Tugas Rancang Mekatro — Carol & Nico**
Periode pengerjaan: November – 1 Desember 2026

> Catatan untuk penulis laporan: mode potensiometer (bagian 9) ada di firmware versi terbaru. Pastikan firmware itu sudah di-upload ke robot dan pot sudah dicoba sebelum demo.

Dokumen ini merangkum seluruh proses perancangan, perakitan, kalibrasi, dan tuning robot. Isinya bahan mentah untuk laporan; susunan bab dan gaya bahasa silakan disesuaikan dengan format laporan.

---

## 1. Tujuan

Membuat robot beroda dua yang dapat menyeimbangkan diri (*inverted pendulum*) menggunakan kendali PID. Sesuai aturan tugas, robot wajib memakai **encoder** pada motor, **potensiometer** sebagai antarmuka pengaturan PID dan set point, serta **OLED** sebagai tampilan.

---

## 2. Pemilihan Komponen

| Komponen | Pilihan akhir | Alasan |
|---|---|---|
| Mikrokontroler | STM32 BlackPill F411CE | 100 MHz dengan FPU (perhitungan float cepat), ADC 12-bit, timer hardware yang bisa membaca encoder langsung (mode *encoder interface*), PWM hardware frekuensi tinggi |
| Sensor sudut | MPU6050 (GY-521) | Akselerometer + giroskop 6 sumbu, I2C, murah dan umum |
| Motor | JGA25-370 **280 rpm** dengan encoder bawaan | Torsi lebih besar dari versi 620 rpm. Dengan roda 65 mm, kecepatan maksimum ±0,95 m/s, sudah cukup untuk mengejar jatuhnya robot. Resolusi encoder ±937 count/putaran roda (±0,22 mm per count) |
| Driver motor | 2× BTS7960 (IBT-2) | Rancangan awal memakai L298N, diganti karena L298N berbasis BJT dengan drop tegangan ±2–3 V dan panas. BTS7960 berbasis MOSFET, drop kecil, arus besar, respons lebih cepat |
| Potensiometer | 4× trimpot 3296W 10 kΩ (Kp, Ki, Kd, Set Point) | Linear (bukan logaritmik seperti potensio audio) dan *multi-turn* sehingga pengaturan halus. 10 kΩ cocok untuk ADC STM32 (impedansi sumber rendah, arus kecil) |
| ADC eksternal | Tidak dipakai (ADS1115 batal) | ADC internal 12-bit (4096 level) + rata-rata 16 sampel sudah cukup halus untuk potensiometer |
| Tampilan | OLED SSD1306 0,96" (I2C) | Berbagi bus I2C dengan MPU6050 |
| Roda | Diameter 65 mm | |
| Catu daya | Baterai Li-ion 3S (±11,1–12,6 V) + buck converter 5 V | Baterai langsung ke driver motor; buck untuk logika |

**Catatan keselamatan:** jangan menyambungkan 5 V dari buck ke pin 5 V BlackPill saat USB-C juga tercolok, karena berisiko arus balik ke laptop.

---

## 3. Konstruksi Mekanik

Robot disusun bertingkat (4 lantai, jarak antar lantai 43,6 mm):

1. **Lantai 1:** motor (poros motor 15,5 mm dari tanah)
2. **Lantai 2:** driver motor BTS7960
3. **Lantai 3:** mikrokontroler
4. **Lantai 4:** baterai dan MPU6050

Baterai (komponen terberat) diletakkan di atas untuk menaikkan pusat massa. Pusat massa yang tinggi membuat robot jatuh lebih lambat, sehingga lebih mudah dikendalikan. MPU6050 dipasang **terbalik** (chip menghadap bawah), dan ini dikompensasi di perangkat lunak.

---

## 4. Alokasi Pin

| Fungsi | Pin | Periferal |
|---|---|---|
| I2C SCL / SDA (MPU6050 + OLED) | PB8 / PB9 | I2C1, 400 kHz |
| Motor kiri RPWM / LPWM | PA6 / PA7 | TIM3 CH1 / CH2 |
| Motor kanan RPWM / LPWM | PB0 / PB1 | TIM3 CH3 / CH4 |
| Enable driver (R_EN + L_EN kedua driver) | PB12 | GPIO |
| Encoder kiri A / B | PA1 / PA0 | TIM2 (mode encoder) |
| Encoder kanan A / B | PB6 / PB7 | TIM4 (mode encoder) |
| Potensiometer Kp / Ki / Kd / Set Point | PA5 / PA4 / PA3 / PA2 | ADC1, 12-bit |

---

## 5. Perancangan Perangkat Lunak

### 5.1 Ringkasan sistem kendali
- **Loop kendali 200 Hz** (setiap 5 ms).
- **Pembacaan sudut:** data mentah MPU6050 dibaca langsung lewat I2C (14 byte). Sudut akselerometer `atan2(-ax, -az)` dan laju giro `-gy / 131` (tanda negatif karena sensor terbalik).
- **Filter komplementer:** `sudut = 0,98 × (sudut + laju × dt) + 0,02 × sudut_akselerometer`. Giro akurat jangka pendek, akselerometer mengoreksi drift jangka panjang.
- **PID:** `u = Kp·e + Ki·∫e dt + Kd·ω`. `e` adalah selisih sudut terhadap set point, dan suku D memakai laju giro langsung (lebih bersih daripada menurunkan sudut).
- **PWM:** 20 kHz (di atas batas pendengaran, motor tidak berdengung), resolusi 10-bit (0–1023).
- **Kompensasi deadband:** motor baru bergerak di atas PWM tertentu, jadi nilai ini ditambahkan ke output (per motor, per arah).
- **Encoder:** dibaca hardware timer mode x4, tanpa interrupt, sehingga tidak membebani CPU.
- **Loop tambahan (opsional, bisa dimatikan):**
  - loop kecepatan/posisi: `kvp·kecepatan + kvi·posisi`
  - sinkron roda kiri–kanan: `turn = kt·selisih_posisi + ktd·selisih_kecepatan`

### 5.2 Alur kerja robot (mandiri tanpa laptop)
1. **Nyala → Kalibrasi gyro.** Robot harus dalam posisi tidur dan diam. Bias giro diukur dari 500 sampel; kalau robot bergerak, hitungan diulang.
2. **PERSIAPAN.** Motor mati. OLED menampilkan sudut dan instruksi ("Tegakkan robot" / "Tahan DIAM").
3. **Kalibrasi zero.** Robot ditegakkan dan ditahan diam 3 detik. Zero diambil dari rata-rata sudut, atau dari nilai tetap (`zfix`).
4. **BALANCING.** Kendali aktif. OLED bergantian setiap 3 detik: "Tugas Rancang Mekatro" → "Carol & Nico" → data tuning (Kp, Ki, Kd, SP, sudut, output, encoder kiri/kanan).
5. **Jatuh** (sudut > 40°) → motor mati, kembali ke PERSIAPAN.

### 5.3 Perintah Serial (untuk kalibrasi lewat laptop)
`kp`, `ki`, `kd`, `sp`, `kvp`, `kvi`, `kt`, `ktd`, `db`/`dblf`/`dblb`/`dbrf`/`dbrb`, `dbramp`, `zero`, `zfix <nilai|auto>`, `m`/`ml`/`mr <pwm>` (uji motor, berhenti otomatis 60 s), `cyc`, `inv ang|ml|mr|el|er` (balik arah), `pot` / `ser` (sumber Kp/Ki/Kd/SP: potensiometer / Serial), `log` (stream data 50 Hz), `?` (status).

### 5.4 Alat bantu (Python, di folder `tools/`)
- `tune.py`: kirim perintah, rekam log, dan analisis (rata-rata, simpangan, frekuensi osilasi).
- `record_lr.py`: rekam sudut + encoder kiri/kanan, analisis per sesi balancing, tetap aman bila USB terputus.
- Semua rekaman tes tersimpan di `logs/` (t01–t24).

---

## 6. Proses Kalibrasi dan Pemecahan Masalah

| Masalah | Penyebab | Penyelesaian |
|---|---|---|
| Sudut terbaca ±174° saat tegak | MPU6050 dipasang terbalik | Rumus sudut diubah ke `atan2(-ax,-az)`, giro dinegasikan |
| Program gagal kompilasi | Nama `MPU` bentrok dengan makro CMSIS STM32 | Diganti `MPU_ADDR` |
| Motor kiri hanya bergerak satu arah, tegangan output 1,6 V | **Driver BTS7960 kiri rusak** (dibuktikan dengan pengukuran tegangan dan program uji PWM penuh) | Modul driver diganti |
| Arah motor/encoder tidak sesuai | Pemasangan kabel dan orientasi motor | Diuji satu per satu, arah dibalik di perangkat lunak (`inv`) |
| Motor kiri dan kanan tidak seimbang | Karakteristik motor/driver berbeda | **Sweep deadband** per motor per arah (median 3 percobaan): kiri maju 90, kiri mundur 90, kanan maju 250, kanan mundur 160 (dari 1023) |
| Port USB (COM) sering hilang, board reset | Noise motor / *ground bounce* / kabel longgar | Uji motor diberi batas 60 s, alat perekam dibuat tahan USB putus; parameter penting ditanam di firmware |
| Robot selalu condong ke satu arah | Titik seimbang (zero) bergeser ±3,4° (posisi baterai berubah) dan zero dari pegangan tangan tidak konsisten (−0,03 s.d. −4,21°) | Zero diukur ulang otomatis setiap mulai, lalu dikunci di nilai tetap hasil pencarian bertahap (*bisection*) |
| Nilai dari Serial hilang | Board reset menghapus nilai di RAM | Nilai terbaik ditanam di firmware sebelum uji tanpa kabel |

**Pencarian zero tetap (uji tanpa kabel):** −2,3° jatuh ke belakang; 0,0° dan −1,0° jatuh ke depan; −1,65° diuji; **−2,00° hasil terbaik**.

---

## 7. Proses Tuning PID

Metode: mulai dari Kp saja, naikkan sampai robot bisa berdiri, lalu tambah Kd untuk meredam ayunan. Setiap percobaan direkam dan dianalisis.

| Tes | Setelan | Hasil |
|---|---|---|
| t01 | Kp 25 | Terlalu lemah, roda tidak mampu mengejar |
| t02 | Kp 60 | Berdiri 2–3 s, lalu berayun makin besar |
| t03 | Kp 60, Kd 1 | Berdiri 15 s tenang |
| t04–t05 | Kp 60, Kd 1 + dorongan | Tahan dorongan ±6° |
| t06–t10 | + loop kecepatan/posisi (kvp 1,5–3, kvi 0,01–0,02) | Posisi tertahan tapi ayunan membesar; tanpa kabel lebih buruk → dimatikan |
| t12–t13 | Kp 60, Kd 1, zero baru | Bertahan ±30 s, lalu getar 3–4 Hz tumbuh |
| t14 | Deadband 60% | Lebih buruk → dikembalikan |
| t15 | Kp 60, Kd 1,5 | Berdiri 37 s |
| t17–t19 | Kd 2,0–2,5 | Tidak lebih baik, getar cepat |
| t19–t21 | + sinkron roda kt 0,5 | Selisih roda kiri/kanan turun dari ±47% menjadi beberapa puluh count |
| t21 | Kp 50, Kd 1,8 | Getar 3–4 Hz hilang, awal tenang, tapi robot pelan-pelan bergeser |
| t22–t23 | + kvp 0,5 / 3 | Belum terbukti membantu |
| t24 | Zero tetap −1,65 | Pencarian titik seimbang |

**Pengaruh tiap parameter (temuan):**
- **Kp** terlalu kecil membuat robot tidak mampu mengejar jatuh; terlalu besar (60) menimbulkan getar cepat 3–4 Hz.
- **Kd** meredam ayunan. Terlalu kecil membuat ayunan tumbuh, terlalu besar menimbulkan getar karena noise giro diperkuat.
- **Ki** tidak dipakai (0). Pada percobaan, Ki membuat robot lebih berayun.
- **Set point / zero** paling berpengaruh pada lama bertahan: selisih 1° saja membuat robot terus berjalan ke satu arah lalu jatuh.
- **Kemampuan menahan dorongan** terutama ditentukan Kp (seberapa kuat roda mengejar) dan batas kecepatan motor.

---

## 8. Parameter Akhir

Kp, Ki, Kd, dan set point diatur dengan potensiometer (bagian 9). Nilai di bawah adalah hasil tuning terbaik, yang dijadikan posisi tengah pot. Parameter lain tertanam di firmware.

| Parameter | Nilai |
|---|---|
| Kp / Ki / Kd | **52 / 0 / 1,8** (pot) |
| Set point | 0° (pot) |
| Zero (titik seimbang) | −2,00° (tetap) |
| kvp / kvi | 0 / 0 (mati) |
| kt / ktd | 0 / 0 (mati) |
| Deadband (kiri maju/mundur, kanan maju/mundur) | 90 / 90 / 250 / 160, ramp 0 |
| Frekuensi loop / PWM | 200 Hz / 20 kHz, 10-bit |

---

## 9. Penggunaan Potensiometer untuk Kalibrasi PID dan Set Point

Empat trimpot 3296W 10 kΩ dipakai untuk mengatur **Kp, Ki, Kd, dan set point** secara langsung pada robot, tanpa laptop. Mode potensiometer aktif otomatis saat robot dinyalakan.

### 9.1 Rangkaian
Setiap potensiometer dipasang sebagai pembagi tegangan: kaki ujung ke 3,3 V dan GND, kaki tengah (wiper) ke pin ADC.

| Potensiometer | Pin ADC | Parameter |
|---|---|---|
| Pot 1 | PA5 | Kp |
| Pot 2 | PA4 | Ki |
| Pot 3 | PA3 | Kd |
| Pot 4 | PA2 | Set point |

### 9.2 Pembacaan dan pemetaan
- ADC 12-bit (0–4095). Setiap pot dibaca 16 kali lalu dirata-rata untuk meredam noise.
- **Histeresis 4 count:** nilai baru dipakai hanya bila berubah lebih dari 4 count, supaya angka tidak berkedip.
- Pot dibaca setiap **100 ms** dan dijadwalkan bergiliran, sehingga loop kendali 200 Hz tidak terganggu. Nilai PID bisa diubah **saat robot sedang balancing**.
- Pemetaan linear. Rentang dipilih supaya **posisi tengah pot = setelan terbaik hasil tuning**:

| Parameter | Rumus | Rentang | Posisi tengah | Resolusi (per 4 count) |
|---|---|---|---|---|
| Kp | `ADC/4095 × 104` | 0 – 104 | 52 | ±0,1 |
| Ki | `ADC/4095 × 2` | 0 – 2 | 1 (pakai 0: putar habis ke kiri) | ±0,002 |
| Kd | `ADC/4095 × 3,6` | 0 – 3,6 | 1,8 | ±0,004 |
| Set point | `(ADC/4095 × 2 − 1) × 5°` | −5° – +5° | 0° | ±0,01° |

Rentang ini sengaja dibuat sempit di sekitar nilai yang stabil. Trimpot 3296W bertipe *multi-turn* (25 putaran), jadi satu putaran hanya mengubah Kp ±4 dan set point ±0,4°. Pengaturannya halus dan tidak mudah melompat ke nilai yang membuat robot jatuh.

### 9.3 Prosedur kalibrasi dengan potensiometer
1. Nyalakan robot dalam posisi tidur, lalu tunggu kalibrasi gyro selesai.
2. Di layar **PERSIAPAN**, OLED menampilkan Kp, Ki, Kd, dan SP dari potensiometer beserta tanda `POT`. Putar pot sampai nilainya mendekati setelan awal (Kp 52, Ki 0, Kd 1,8, SP 0).
3. Tegakkan robot dan tahan diam 3 detik sampai masuk **BALANCING**.
4. Amati perilaku robot, lalu putar pot sedikit demi sedikit:
   - **Robot lamban mengejar dan mudah jatuh** → naikkan Kp.
   - **Robot bergetar cepat** → turunkan Kp, atau turunkan Kd.
   - **Robot berayun pelan dan ayunannya membesar** → naikkan Kd.
   - **Robot terus berjalan atau condong ke satu arah** → putar pot set point berlawanan arah condongnya, sedikit demi sedikit (±0,1–0,5°), sampai robot diam di tempat.
   - **Ki** dinaikkan hanya bila robot tetap condong walau set point sudah pas. Pada pengujian kami, Ki membuat robot lebih berayun, jadi dibiarkan 0.
5. Nilai yang sedang dipakai bisa dibaca di halaman data OLED saat balancing (`Kp`, `Ki`, `Kd`, `SP`, tanda `[POT]`).

### 9.4 Hubungan dengan tuning lewat Serial
Pada tahap awal, nilai PID diubah lewat Serial agar setiap percobaan bisa direkam ke file log dan dibandingkan secara kuantitatif (tes t01–t24, bagian 7). Hasil tuning itu dipakai untuk menentukan **rentang dan titik tengah potensiometer**, sehingga pot bisa langsung dipakai untuk penyetelan halus di lapangan. Perintah `kp`/`ki`/`kd`/`sp` lewat Serial memindahkan robot ke mode SERIAL (`[SET]`); perintah `pot` mengembalikannya ke mode potensiometer.

---

## 10. Kendala yang Tersisa dan Saran Pengembangan

- Robot masih jatuh setelah beberapa puluh detik karena kecepatan geser menumpuk. Loop kecepatan/posisi perlu dituning ulang dengan zero yang sudah benar.
- Encoder kiri dan kanan masih berbeda jauh; sinkron roda (`kt`) bisa diaktifkan bila robot sering berputar.
- Belum ada diagnostik penyebab reset atau macetnya bus I2C. Bila MPU gagal dibaca, sudut membeku sementara motor tetap berjalan. Perlu ditambah pengaman yang mematikan motor.
- Gangguan listrik dari motor (USB putus, board reset) dapat dikurangi dengan kapasitor di terminal motor, kabel motor dipilin, dan pemisahan ground daya dan logika.
