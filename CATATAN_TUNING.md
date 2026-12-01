# Catatan Tuning Robot Balancing

## Status sekarang (2026-12-01) — setelan terbaik versi user, sudah di-upload & tertanam di firmware
| Parameter | Nilai |
|---|---|
| Kp / Ki / Kd | **52** / 0 / 1,8 |
| SP | 0 |
| kvp / kvi (loop kecepatan/posisi encoder) | 0 / 0 (mati) |
| kt / ktd (sinkron roda kiri-kanan) | 0 / 0 (mati) |
| deadband kiri maju/mundur, kanan maju/mundur | 90/90/250/160, ramp 0 |
| zero | **−2,00 tetap** (`zfix`; `zfix auto` = zero dari pegangan tangan) |
| arah | ang 1, ml −1, mr 1, el −1, er −1 |

Arah: sudut **positif = condong ke depan**.

### Mode potensiometer (firmware terbaru, dikompilasi 2026-12-01, BELUM di-upload — user upload sendiri)
- Aktif otomatis saat nyala (`usePots = true`). Kp/Ki/Kd/SP dibaca dari pot tiap 100 ms, juga saat balancing.
- Rentang (tengah = setelan terbaik): Kp 0–104 (52), Ki 0–2 (putar habis kiri = 0), Kd 0–3,6 (1,8), SP ±5° (0).
- Pin: Kp PA5, Ki PA4, Kd PA3, SP PA2. ADC 12-bit, rata-rata 16 sampel, histeresis 4 count.
- OLED PERSIAPAN menampilkan Kp, Ki, Kd, SP + `POT`/`SET` → atur pot sebelum menegakkan robot. Halaman data BALANCING: `[POT]`/`[SET]`.
- Serial: `kp`/`ki`/`kd`/`sp` → mode SERIAL; `pot` → kembali ke pot; `?` menampilkan `mode=POT|SERIAL`.
- Setelah upload: cek posisi pot dulu (pot acak = Kp acak → robot langsung jatuh). Pot terbalik arah → tukar kaki 3,3 V/GND.
- Nilai di tabel atas = posisi tengah pot; dipakai langsung hanya bila mode SERIAL.

Pencarian zero tetap (uji tanpa kabel): −2,3 jatuh ke belakang; 0,0 / −1,0 jatuh ke depan; −1,65 diuji; **−2,00 terbaik menurut user**.
Saat ditahan tangan di titik "seimbang", sudut mentah rata-rata −2,08 (t24).

Catatan terbuka:
- Encoder kiri & kanan masih jauh berbeda (contoh encL 4248 vs encR −12239) → kalau robot sering berputar, aktifkan lagi `kt` (0,5 sudah teruji menyamakan roda).
- Kalau robot jatuh tiba-tiba saat tenang: curigai reset (brownout/noise motor) atau I2C macet. Saat MPU gagal dibaca, sudut membeku tapi motor tetap jalan. Diagnostik (penyebab reset, hitungan error I2C, pengaman motor) belum dibuat (ditunda user).

---

# Riwayat

## 2026-11-30 — Gejala (laporan user)
- **Begitu masuk mode BALANCING, robot langsung condong ke belakang, lalu roda mengejarnya.**
- Menaikkan SP 0 → +1,5° tidak mengubah arah condong.
- Encoder saat itu: roda kiri mundur ±12.000 count, roda kanan hampir diam/sedikit maju → robot berputar, roda kanan tidak ikut mendorong mundur.
- Loop encoder (kvp/kvi) membuat hasil tanpa kabel lebih buruk → dimatikan atas keputusan user.

## Dugaan penyebab (untuk dicek berikutnya)
1. **Sentakan saat motor mulai aktif.** Selama 3 s persiapan motor mati; begitu aktif, output langsung melompat (+ deadband 90–250) → roda menyentak → badan terlempar. Solusi: *soft-start* (output dinaikkan bertahap ±0,5 s) dan/atau deadband lebih kecil di sekitar nol.
2. **Roda kanan lemah/terlambat saat mundur di lantai** (beban) → robot berputar dan tak bisa mengejar. Cek: rekam kecepatan roda kiri & kanan terpisah (perlu tambah kolom log di firmware).
3. **Titik seimbang sebenarnya** belum pas (zero diukur dengan tangan). Cek: sudut rata-rata saat robot benar-benar berdiri, dari log.

## Rencana sesi berikutnya
1. Upload firmware (kvp/kvi = 0 tertanam).
2. Tambah log kecepatan roda kiri/kanan terpisah, rekam 2 detik pertama setelah masuk BALANCING.
3. Dari data: pilih soft-start, koreksi deadband kanan, atau koreksi SP/zero.

## Riwayat tes (log CSV di `logs/`)
| Tes | Setelan | Hasil |
|---|---|---|
| t01 | Kp 25 | terlalu lemah, roda tak bergerak |
| t02 | Kp 60 | berdiri 2–3 s, lalu berayun makin besar |
| t03 | Kp 60 Kd 1 | berdiri 15 s tenang |
| t04/t05 | Kp 60 Kd 1, dorongan | tahan ±6°; jatuh t05 karena roda tersangkut kabel |
| t06 | + kvp 3 | posisi tertahan, tapi berayun makin besar (tanpa kabel) |
| t07b | + kvp 1,5 | 30 s tanpa jatuh, pulih dari −17°, masih bergeser pelan |
| t08 | + kvp 1,5 kvi 0,02 | ayunan posisi makin besar, jatuh |
| t09 | + kvp 1,5 kvi 0,01 | bertahan ±50 mm 14 s (dengan kabel); tanpa kabel user menilai lebih buruk |

Alat: `python tools/tune.py "perintah" --log 20 --name tXX` (kirim + rekam + analisis), `--analyze logs/xx.csv`.


## Update 2026-12-01
- **Penyebab condong ke belakang terus:** titik seimbang bergeser +3,4° (kemungkinan posisi baterai berubah). Zero diukur ulang: **+1,20** (dulu −2,18).
- **Firmware terpasang (setelan terbaik):** Kp 60, Ki 0, Kd 1,5, SP −1,0, zero +1,20, deadband 90/90/250/160 + ramp 40, loop encoder 0.
- Kd 1,0 → getar 3–4 Hz tumbuh (t13); Kd 1,5 → berdiri 37 s (t15); Kd 2,0 tidak lebih baik (t17).
- Deadband 60% lebih buruk (t14). Ramp deadband 40 ditambahkan; getar cepat masih kadang tumbuh (t18).
- SP −1,5 jatuh ke belakang (t18); SP 0 / −0,5 dilaporkan condong ke depan → −1,0.
- Belum dicoba dengan zero yang benar: Kp di antara 45–60, loop kecepatan kecil (kvp ~0,5–1).
- Nilai lewat Serial hilang saat reset; tanam di firmware sebelum uji tanpa kabel.

## Alur baru (2026-12-01)
Nyala -> kalibrasi gyro (tunggu robot tidur & diam) -> PERSIAPAN -> tegakkan & tahan diam 3 s di titik seimbang -> zero otomatis (rata-rata sudut) -> BALANCING. Jatuh -> ulang dari PERSIAPAN (zero diukur ulang). Firmware: Kp 60, Ki 0, Kd 1,5, SP 0, ramp 40, loop 0.

## Update (sesi berikutnya 2026-12-01)
- Konfigurasi user "cukup baik" (osilasi menumpuk ~40 s): Kp 60, Ki 0, Kd 2,5, SP 0, kvp 0,5, ramp 0 -> ditanam sebagai default.
- Roda kiri jalan ~47% lebih banyak dari kanan (encL 41825 vs encR 28374).
- Ditambah loop sinkron roda: turn = kt*selisihPosisi + ktd*selisihKecepatan (kiri - turn, kanan + turn). Default 0; saran awal kt 0.2, ktd 0 lalu ~10.
- User sekarang tuning sendiri lewat Serial Monitor (COM18).

## Zero tetap (2026-12-01)
- t19-t23: zero dari pegangan tangan -0.03..-4.21; sesi tenang -2.2..-2.9 -> perintah baru `zfix <nilai|auto>`, default dikunci -2.3.
- Kp 60 -> getar 3-4 Hz; Kp 50 tenang di awal tapi kecepatan geser menumpuk (t21). kvp 0.5 (t22b) dan 3 (t23) belum terbukti membantu.
- Default firmware: Kp 50, Ki 0, Kd 1.8, kvp 0, kt 0.5, ramp 0, zfix -2.3.
- Alat: tools/record_lr.py (log + encoder kiri/kanan per detik, analisis per sesi, tahan USB putus).
