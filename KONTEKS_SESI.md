# Konteks Sesi — Robot Self-Balancing (untuk melanjutkan di sesi baru)

Ringkasan percakapan dengan Claude, 11 November – 1 Desember 2026. Baca file ini dulu, lalu [CATATAN_TUNING.md](CATATAN_TUNING.md) (riwayat tes dan status parameter) dan [RANGKUMAN_LAPORAN.md](RANGKUMAN_LAPORAN.md) (bahan laporan untuk teman).

## 1. Proyek
- Tugas Rancang Mekatro (OLED menampilkan "Tugas Rancang Mekatro" dan "Carol & Nico").
- Robot beroda dua self-balancing dengan PID. Aturan tugas mewajibkan encoder, potensiometer untuk PID dan set point, serta OLED.
- Bahasa: Bahasa Indonesia; kode dan identifier dalam bahasa Inggris.

## 2. Perangkat keras
| Komponen | Detail |
|---|---|
| MCU | STM32 BlackPill F411CE |
| IMU | MPU6050 (GY-521), **dipasang terbalik** (chip menghadap bawah) |
| Motor | JGA25-370 280 rpm + encoder, roda 65 mm (±937 count/putaran, ±0,218 mm/count) |
| Driver | 2× BTS7960 (IBT-2). Driver kiri pernah rusak dan sudah diganti |
| Pot | 4× trimpot 3296W 10k (Kp, Ki, Kd, SP) |
| OLED | SSD1306 0,96" I2C, satu bus dengan MPU |
| Daya | Baterai 3S + buck 5 V. **Jangan colok buck 5 V ke pin 5 V BlackPill saat USB-C terpasang** |
| Susunan | Lantai 1 motor (poros 15,5 mm dari tanah), lantai 2 driver, lantai 3 MCU, lantai 4 baterai + MPU; jarak antar lantai 43,6 mm |

**Pin:**

| Fungsi | Pin |
|---|---|
| I2C SCL / SDA | PB8 / PB9 (400 kHz) |
| Motor kiri RPWM / LPWM | PA6 / PA7 (TIM3 CH1 / CH2, PA_7_ALT1) |
| Motor kanan RPWM / LPWM | PB0 / PB1 (TIM3 CH3 / CH4, PB_0_ALT1 / PB_1_ALT1) |
| EN kedua driver | PB12 |
| Encoder kiri A / B | PA1 / PA0 (TIM2) |
| Encoder kanan A / B | PB6 / PB7 (TIM4) |
| Pot Kp / Ki / Kd / SP | PA5 / PA4 / PA3 / PA2 |

## 3. Firmware `balancing_robot/balancing_robot.ino`
- Loop 200 Hz. MPU dibaca mentah: `accAngle = atan2(-ax,-az)`, `rate = -gy/131`. Filter komplementer 0,98/0,02.
- Encoder pakai hardware timer mode x4. PWM 20 kHz, 10-bit (0–1023).
- OLED dikirim 64 byte per tick agar loop tidak terblok.
- Kendali: `u = kp*err + ki*∫err + kd*rate + kvp*speedF + kvi*pos`.
- Sinkron roda: `turn = kt*diffPos + ktd*diffSpeedF`; motor kiri `u - turn`, kanan `u + turn`.
- Deadband per motor dan per arah dengan ramp opsional (`withDb`).
- Arah yang sudah diverifikasi: `angleDir 1, motorLDir -1, motorRDir 1, encLDir -1, encRDir -1`. Sudut positif berarti condong ke depan.
- **Alur kerja:**
  1. Nyala → **KALIBRASI GYRO** (robot harus tidur dan diam, 500 sampel; kalau bergerak, diulang).
  2. **PERSIAPAN** → robot ditegakkan dan ditahan diam 3 s → zero (`zeroFix` tetap, atau rata-rata jika `zfix auto`).
  3. **BALANCING**, OLED berganti tiap 3 s: judul → nama → data.
  4. Jatuh (|sudut| > 40°) → kembali ke PERSIAPAN.
- **Perintah Serial** (115200, akhiri dengan newline): `kp ki kd sp kvp kvi kt ktd db dblf dblb dbrf dbrb dbramp`, `m|ml|mr <pwm>` (uji motor, timeout 60 s), `cyc`, `zero`, `zfix <nilai|auto>`, `inv ang|ml|mr|el|er`, `pot`, `ser`, `log` (angle,u,speed 50 Hz), `?`.

### Parameter terakhir
| Parameter | Nilai |
|---|---|
| Kp / Ki / Kd | 52 / 0 / 1,8 |
| SP | 0 |
| kvp / kvi | 0 / 0 |
| kt / ktd | 0 / 0 |
| Deadband | 90/90/250/160, ramp 0 |
| zeroFix | −2,00 |

Nilai ini dipilih user ("sudah paling bagus") dan **sudah di-upload** (versi tanpa pot).

### Mode potensiometer — dikompilasi, BELUM di-upload (user upload sendiri)
- `usePots = true` saat nyala. Pot dibaca tiap 100 ms (16 sampel, histeresis 4).
- Rentang (tengah = setelan terbaik): `KP_MAX 104`, `KI_MAX 2`, `KD_MAX 3.6`, `SP_RANGE ±5`.
- OLED PERSIAPAN menampilkan Kp/Ki/Kd/SP + `POT`/`SET`. Perintah `kp`/`ki`/`kd`/`sp` → mode SERIAL; `pot` → kembali ke pot.
- Setelah upload: cek posisi pot dulu di layar PERSIAPAN, dan arah putar pot.

## 4. Cara kerja bersama (sudah disepakati)
- **Selalu tanya user sebelum `arduino-cli upload`.** Upload memakai ST-Link:
  ```
  arduino-cli compile --fqbn STMicroelectronics:stm32:GenF4:pnum=BLACKPILL_F411CE,usb=CDCgen,upload_method=swdMethod balancing_robot
  arduino-cli upload  --fqbn STMicroelectronics:stm32:GenF4:pnum=BLACKPILL_F411CE,usb=CDCgen,upload_method=swdMethod balancing_robot
  ```
- **Serial lewat USB-C** (dulu COM18; script mencari VID 0x0483 otomatis). Serial Monitor milik user harus ditutup sebelum script Claude dipakai.
- **Pembagian kerja:** user memegang robot secara fisik dan melaporkan perilakunya; Claude mengirim perintah dan merekam data:
  - `python tools/tune.py "kp 52" "kd 1.8"` — kirim perintah, lalu tampilkan parameter.
  - `python tools/tune.py --log 20 --name tXX` — rekam dan analisis.
  - `python tools/record_lr.py 60 tXX_nama` — rekam sudut + encoder kiri/kanan per detik, analisis per sesi, tahan USB putus.
  - `python tools/wait_reset_then.py 75 tXX "kp 50" ...` — tunggu board reset, kirim perintah, lalu rekam (pernah gagal karena port tidak hilang).
- **Nilai dari Serial hilang saat reset.** Untuk uji tanpa kabel (yang paling valid menurut user), tanam nilainya di firmware dulu.
- Tunggu user bilang "siap" sebelum mulai merekam.

## 5. Masalah yang pernah terjadi (dan solusinya)
| Masalah | Solusi |
|---|---|
| Nama `MPU` bentrok dengan makro CMSIS | Diganti `MPU_ADDR` |
| `requestFrom` ambigu | Cast `(size_t)` |
| `printf %f` tidak didukung newlib-nano | Pakai `print(float, n)` |
| Sudut ±174° | MPU terbalik → rumus diubah |
| Motor kiri hanya bergerak satu arah, output 1,6 V | Driver BTS7960 kiri rusak → diganti |
| ST-Link `DEV_USB_COMM_ERR` / "No debug probe" / "No STM32 target found" | Colok ulang ST-Link atau kabel SWD |
| COM hilang dan board reset saat motor jalan | Noise motor / ground bounce / kabel |
| Zero bergeser 3,4° antar hari; zero dari pegangan tangan tidak konsisten (−0,03..−4,21) | Dibuat `zfix` |
| Pencarian zero tanpa kabel | −2,3 jatuh ke belakang; 0,0 dan −1,0 jatuh ke depan; −1,65 diuji; user memilih **−2,00** |
| Kp 60 → getar 3–4 Hz | Kp 50–52 tenang |
| Kd 2–2,5 → getar; Kd 1 → ayunan tumbuh | Kd 1,8 |
| Loop kecepatan (kvp/kvi) | Tanpa kabel malah lebih buruk menurut user → mati |
| Deadband 60% | Lebih buruk → dikembalikan |
| Ramp deadband | User memilih 0 |
| Roda kiri jalan ±47% lebih banyak dari kanan | kt 0,5 berhasil menyamakan; sekarang dimatikan user (kt 0) |

## 6. Pekerjaan yang belum selesai
1. **User upload firmware mode pot**, cek arah dan posisi pot, lalu uji robot. Setelah terbukti jalan, perbarui CATATAN_TUNING.md (hapus tanda "BELUM di-upload").
2. Robot masih jatuh setelah ±30–40 s (kecepatan geser menumpuk / osilasi tumbuh) dan belum kuat menahan dorongan. Opsi: tuning ulang loop kecepatan kecil (kvp) dengan zero yang benar, atau aktifkan lagi kt bila robot berputar.
3. **Diagnostik reset/I2C** (ditunda user): baca `RCC->CSR` untuk penyebab reset, hitung error I2C dan uptime di `?`, dan matikan motor bila MPU gagal dibaca berturut-turut. Sekarang kalau `mpuRead` gagal, sudut membeku tapi motor tetap jalan.
4. Laporan ditulis teman user dari RANGKUMAN_LAPORAN.md. Penggunaan pot harus tetap benar-benar berfungsi di firmware (jangan klaim sesuatu yang tidak ada).

## 7. Isi folder
| Path | Isi |
|---|---|
| `balancing_robot/` | Firmware utama |
| `motor_test_left/`, `motor_test_right/`, `motor_test_both/` | Sketch uji motor (PWM penuh / 80%) |
| `tools/` | Script Python Serial (pyserial) |
| `logs/` | Rekaman tes t01–t24 (CSV) |
| `CATATAN_TUNING.md` | Status parameter + riwayat tes |
| `RANGKUMAN_LAPORAN.md` | Bahan laporan |
