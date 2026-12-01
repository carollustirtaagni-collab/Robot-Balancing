// Robot self-balancing — STM32 BlackPill F411CE (STM32duino)
// MPU6050 + JGA25-370 280rpm (encoder) + 2x BTS7960 + 4x pot 3296W 10k + OLED SSD1306 0.96"
//
// Wiring:
//   I2C1 SCL/SDA (MPU6050 0x68, OLED 0x3C) : PB8 / PB9
//   Motor kiri  RPWM/LPWM                  : PA6 / PA7   (TIM3 CH1/CH2)
//   Motor kanan RPWM/LPWM                  : PB0 / PB1   (TIM3 CH3/CH4)
//   R_EN + L_EN kedua BTS7960              : PB12        (VCC modul BTS7960 -> 3V3!)
//   Encoder kiri A/B                       : PA1 / PA0   (TIM2 mode encoder; A/B tertukar hanya membalik arah hitung -> inv el)
//   Encoder kanan A/B                      : PB6 / PB7   (TIM4 mode encoder)
//   Pot Kp / Ki / Kd / Setpoint            : PA5 / PA4 / PA3 / PA2
//
// Operasi mandiri:
//   1. nyala, robot TIDUR & diam      -> kalibrasi gyro (otomatis tunggu sampai robot tidur & diam)
//   2. tegakkan & tahan diam 3 s      -> kalibrasi zero (rata-rata sudut selama ditahan = titik seimbang;
//                                         kalau zfix aktif, zero memakai nilai tetap, tahan 3 s hanya syarat aman)
//   3. zero berhasil                  -> BALANCING (OLED bergantian tiap 3 s)
//   jatuh |sudut| > 40° -> PERSIAPAN lagi -> tegakkan 3 s -> zero baru -> BALANCING
//   Potensiometer AKTIF saat nyala: Kp/Ki/Kd/SP dibaca tiap 100 ms (OLED [POT]). Posisi tengah pot =
//   setelan terbaik (Kp 52, Kd 1.8, SP 0); Ki diputar habis ke kiri = 0. Atur pot saat PERSIAPAN (nilai tampil di OLED).
//   Perintah kp/ki/kd/sp lewat Serial -> mode SERIAL (OLED [SET]); "pot" -> kembali ke potensiometer.
//
// Serial Monitor (opsional, USB, akhiri baris dengan Newline).
//   kp 60 | ki 2 | kd 1.5 | sp -1.2     set PID sudut & setpoint (deg)
//   kvp 3 | kvi 0.03                     set loop kecepatan/posisi encoder
//   kt 0.2 | ktd 2                       sinkron roda: koreksi selisih posisi / kecepatan kiri-kanan (0 = mati)
//   db 40                                set deadband PWM (0..1023) keempat arah sekaligus
//   dblf | dblb | dbrf | dbrb 100        deadband kiri maju / kiri mundur / kanan maju / kanan mundur
//   dbramp 40                            |u| di bawah ini: deadband dinaikkan bertahap (0 = lompat penuh)
//   m 300 | ml 300 | mr 300              UJI MOTOR open-loop kedua/kiri/kanan (robot DIANGKAT!), m 0 = stop
//   cyc                                  on/off uji motor bergantian: maju 3 s, stop, mundur 3 s, stop
//                                        uji motor berhenti sendiri 60 s setelah perintah terakhir (USB putus)
//   zero                                 posisi sekarang = sudut 0 (acuan tegak)
//   zfix -2.3 | zfix auto                kunci zero di nilai ini / kembali ke zero otomatis dari pegangan
//   inv ang | ml | mr | el | er          balik tanda sudut / motor kiri / kanan / encoder kiri / kanan
//   pot | ser                            Kp/Ki/Kd/SP dari potensiometer / dari Serial
//   log                                  on/off stream "angle,u,speed" (untuk Serial Plotter)
//   ?                                    tampilkan semua parameter
//
// Konvensi tanda (WAJIB dicek sebelum balancing):
//   robot condong ke depan -> angle positif
//   m positif              -> kedua roda berputar ke depan
//   roda ke depan          -> EncL/EncR bertambah

#include <Wire.h>
#include <Adafruit_SSD1306.h>

// ---------- parameter (bisa diubah lewat Serial) ----------
int8_t angleDir = 1, motorLDir = -1, motorRDir = 1, encLDir = -1, encRDir = -1;  // hasil uji arah 2026-11-30
// hasil tuning 2026-11-30 (tes 3-5: berdiri sendiri, tahan dorongan ±6°): Kp 60, Ki 0, Kd 1.
// Dipakai tetap saat dinyalakan; bisa diubah sementara lewat Serial (hilang saat reset).
// konfigurasi user 2026-12-01 ("sudah cukup baik", osilasi menumpuk ~40 s); SP 0 karena zero diukur tiap mulai
float kp = 52, ki = 0, kd = 1.8, sp = 0;  // user 2026-12-01: "sudah paling bagus"
float kvp = 0, kvi = 0;  // user 2026-12-01: loop kecepatan dimatikan lagi
// Sinkron roda: turn = kt*selisihPosisi + ktd*selisihKecepatan; kiri dikurangi, kanan ditambah.
// Motor kiri selalu jalan lebih banyak dari kanan -> robot berbelok/berputar. 0 = mati.
float kt = 0, ktd = 0;  // user 2026-12-01: sinkron roda dimatikan
// deadband: PWM minimum agar roda tetap berputar (median 3x sweep 2026-11-30: titik "berhenti")
int db[4] = {90, 90, 250, 160};  // kiri maju, kiri mundur, kanan maju, kanan mundur
// Deadband penuh hanya bila |u| >= dbRamp; di bawahnya naik linear dari 0. Tanpa ini, tiap u ganti tanda
// PWM melompat (kanan +250 -> -160) = relay -> getar 3-5 Hz (tes 13/16/17). 0 = perilaku lama.
int dbRamp = 0;  // user: ramp 0 lebih baik
float angleZero = 1.20;  // diisi oleh kalibrasi zero tiap mulai balancing
// Zero dari pegangan tangan meleset 1-2° antar percobaan (t19-t23: -0.03..-4.21) -> robot lari ke satu arah.
// Sesi paling tenang punya zero -2.2..-2.9 -> dikunci -2.3. NAN = zero otomatis dari pegangan.
float zeroFix = -2.00;  // user 2026-12-01: hasil uji tanpa kabel terbaik

// rentang pot, tengah = setelan terbaik 2026-12-01: Kp 0..104 (52), Ki 0..2 (kiri habis = 0), Kd 0..3.6 (1.8), SP ±5° (0)
const float KP_MAX = 104, KI_MAX = 2, KD_MAX = 3.6, SP_RANGE = 5;
const float FALL_ANGLE = 40;      // BALANCING -> PERSIAPAN kalau |sudut| lebih dari ini
const float ZERO_REF = 1.20;      // perkiraan titik seimbang (sudut mentah), hanya untuk deteksi tegak/tidur
const float UP_ANGLE = 10;        // |sudut mentah - ZERO_REF| < ini = robot tegak
const float LYING_ANGLE = 30;     // |sudut mentah - ZERO_REF| > ini = robot tidur
const float ZERO_STILL = 3;       // selama kalibrasi zero, sudut maks-min harus < ini (deg), kalau tidak ulang
const float GYRO_STILL = 3;       // selama kalibrasi gyro, rate maks-min harus < ini (deg/s), kalau tidak ulang
const uint32_t ARM_MS = 3000;     // lama tahan tegak diam untuk kalibrasi zero
const float I_MAX = 20;           // anti-windup integral sudut (deg*s)
const long POS_MAX = 5000;        // anti-windup integral posisi (count)
const uint32_t LOOP_US = 5000;    // 200 Hz
const uint32_t TEST_TIMEOUT_MS = 60000;  // uji motor mati sendiri kalau tidak ada perintah

const uint8_t MPU_ADDR = 0x68, OLED_ADDR = 0x3C;
const uint32_t PIN_EN = PB12;
const uint32_t POT_PIN[4] = {PA5, PA4, PA3, PA2};  // urutan: Kp, Ki, Kd, Setpoint

HardwareTimer pwmTim(TIM3);
Adafruit_SSD1306 oled(128, 64, &Wire, -1, 400000, 400000);  // clkAfter 400k: jangan turunkan bus MPU6050 ke 100k

float angleRaw, angle, gyroBias, iAngle, speedF, u;  // angle = angleRaw - angleZero
float zSum, zMin, zMax;            // akumulator kalibrasi zero
int zN;
long pos, diffPos;  // diffPos = selisih posisi kiri - kanan sejak mulai balancing
float diffSpeedF;
int potRaw[4] = {-100, -100, -100, -100};
uint16_t encLastL, encLastR;
long encL, encR;
bool running, usePots = true, logOn;  // running = mode BALANCING, false = PERSIAPAN
uint32_t armStartMs, runStartMs;     // awal tegak (persiapan) / awal balancing
int testPwm;               // != 0: mode uji motor
uint8_t testSel = 3;       // bit0 = kiri, bit1 = kanan
bool testCycle;
uint32_t lastCmdMs;
uint32_t lastUs, tick;

// ---------- MPU6050 (tanpa library) ----------
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

// GY-521 dipasang TERBALIK (chip menghadap bawah, Z ke bawah) -> az dan gy dinegasikan.
// Kalau sumbu X ternyata ke belakang, tanda sudut & gyro sama-sama terbalik -> cukup "inv ang".
// Nilai mentah (tanpa angleDir) supaya bias gyro tetap benar saat "inv ang".
bool mpuRead(float &accAngle, float &rate) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(MPU_ADDR, (size_t)14) != 14) return false;
  int16_t v[7];
  for (int i = 0; i < 7; i++) {
    uint8_t hi = Wire.read(), lo = Wire.read();
    v[i] = (int16_t)(hi << 8 | lo);
  }
  accAngle = atan2f(-v[0], -v[2]) * RAD_TO_DEG;  // atan2(-ax, -az)
  rate = -v[5] / 131.0f;                          // -gyro Y, ±250 dps
  return true;
}

// ---------- encoder (hardware timer, mode x4) ----------
void encInit(TIM_TypeDef *t, PinName a, PinName b) {
  pinmap_pinout(a, PinMap_TIM);
  pinmap_pinout(b, PinMap_TIM);
  t->SMCR = 3;                                                           // encoder mode 3 (x4)
  t->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0 | (0xF << 4) | (0xF << 12);  // TI1/TI2 + filter
  t->ARR = 0xFFFF;
  t->CR1 = TIM_CR1_CEN;
}

int16_t encDelta(TIM_TypeDef *t, uint16_t &last) {
  uint16_t c = t->CNT;
  int16_t d = (int16_t)(c - last);  // aman walau counter wrap
  last = c;
  return d;
}

// ---------- motor ----------
// deadband per arah fisik (u > 0 = maju), dipasang sebelum tanda motor
int withDb(int u, int dbF, int dbB) {
  int a = abs(u);
  float k = (dbRamp > 0 && a < dbRamp) ? (float)a / dbRamp : 1.0f;
  if (u > 0) u += (int)(dbF * k);
  if (u < 0) u -= (int)(dbB * k);
  return constrain(u, -1023, 1023);
}

void motor(uint32_t chF, uint32_t chB, int pwm) {
  pwmTim.setCaptureCompare(chF, pwm > 0 ? pwm : 0, RESOLUTION_10B_COMPARE_FORMAT);
  pwmTim.setCaptureCompare(chB, pwm < 0 ? -pwm : 0, RESOLUTION_10B_COMPARE_FORMAT);
}

// ---------- potensiometer ----------
void readPots() {
  for (int i = 0; i < 4; i++) {
    long sum = 0;
    for (int n = 0; n < 16; n++) sum += analogRead(POT_PIN[i]);
    int raw = sum / 16;
    if (abs(raw - potRaw[i]) > 4) potRaw[i] = raw;  // hysteresis: angka tidak berkedip
  }
  if (!usePots) return;
  kp = potRaw[0] * KP_MAX / 4095;
  ki = potRaw[1] * KI_MAX / 4095;
  kd = potRaw[2] * KD_MAX / 4095;
  sp = (potRaw[3] / 4095.0f * 2 - 1) * SP_RANGE;
}

// ---------- Serial Monitor ----------
void printParams() {
  Serial.print("kp="); Serial.print(kp, 3);
  Serial.print(" ki="); Serial.print(ki, 3);
  Serial.print(" kd="); Serial.print(kd, 3);
  Serial.print(" sp="); Serial.print(sp, 2);
  Serial.print(" kvp="); Serial.print(kvp, 3);
  Serial.print(" kvi="); Serial.print(kvi, 4);
  Serial.print(" kt="); Serial.print(kt, 3);
  Serial.print(" ktd="); Serial.print(ktd, 3);
  Serial.print(" db="); for (int i = 0; i < 4; i++) { Serial.print(db[i]); Serial.print(i < 3 ? "/" : ""); }
  Serial.print(" ramp="); Serial.print(dbRamp);
  Serial.print(" zero="); Serial.print(angleZero, 2);
  Serial.print(isnan(zeroFix) ? " (auto)" : " (fix)");
  Serial.print(" | dir ang="); Serial.print(angleDir);
  Serial.print(" ml="); Serial.print(motorLDir);
  Serial.print(" mr="); Serial.print(motorRDir);
  Serial.print(" el="); Serial.print(encLDir);
  Serial.print(" er="); Serial.print(encRDir);
  Serial.print(" | angle="); Serial.print(angle, 2);
  Serial.print(" encL="); Serial.print(encL);
  Serial.print(" encR="); Serial.print(encR);
  Serial.print(" mode="); Serial.println(usePots ? "POT" : "SERIAL");
}

void handleCommand(char *cmd) {
  char *arg = strchr(cmd, ' ');
  if (arg) *arg++ = 0;
  float v = arg ? atof(arg) : 0;
  lastCmdMs = millis();

  uint8_t sel = !strcmp(cmd, "m") ? 3 : !strcmp(cmd, "ml") ? 1 : !strcmp(cmd, "mr") ? 2 : 0;
  if (arg && sel) {
    testPwm = constrain((int)v, -1023, 1023);
    testSel = sel;
    Serial.print("uji motor "); Serial.print(sel == 3 ? "kiri+kanan" : sel == 1 ? "kiri" : "kanan");
    Serial.print(" pwm="); Serial.print(testPwm); Serial.println(testCycle ? " (cyc)" : "");
    return;
  }
  if (!strcmp(cmd, "cyc")) {
    testCycle = !testCycle;
    Serial.print("cyc="); Serial.println(testCycle);
    return;
  }
  if (arg && !strcmp(cmd, "inv")) {
    if (!strcmp(arg, "ang")) { angleDir = -angleDir; angleRaw = -angleRaw; angle = -angle; angleZero = -angleZero; }
    else if (!strcmp(arg, "ml")) motorLDir = -motorLDir;
    else if (!strcmp(arg, "mr")) motorRDir = -motorRDir;
    else if (!strcmp(arg, "el")) { encLDir = -encLDir; encL = -encL; }
    else if (!strcmp(arg, "er")) { encRDir = -encRDir; encR = -encR; }
  } else if (arg && !strcmp(cmd, "kp")) { kp = v; usePots = false; }
  else if (arg && !strcmp(cmd, "ki")) { ki = v; usePots = false; }
  else if (arg && !strcmp(cmd, "kd")) { kd = v; usePots = false; }
  else if (arg && !strcmp(cmd, "sp")) { sp = v; usePots = false; }
  else if (arg && !strcmp(cmd, "kvp")) kvp = v;
  else if (arg && !strcmp(cmd, "kvi")) kvi = v;
  else if (arg && !strcmp(cmd, "kt")) kt = v;
  else if (arg && !strcmp(cmd, "ktd")) ktd = v;
  else if (arg && !strcmp(cmd, "db")) for (int &d : db) d = constrain((int)v, 0, 1023);
  else if (arg && !strcmp(cmd, "dblf")) db[0] = constrain((int)v, 0, 1023);
  else if (arg && !strcmp(cmd, "dblb")) db[1] = constrain((int)v, 0, 1023);
  else if (arg && !strcmp(cmd, "dbrf")) db[2] = constrain((int)v, 0, 1023);
  else if (arg && !strcmp(cmd, "dbrb")) db[3] = constrain((int)v, 0, 1023);
  else if (arg && !strcmp(cmd, "dbramp")) dbRamp = constrain((int)v, 0, 500);
  else if (!strcmp(cmd, "zero")) { angleZero = angleRaw; angle = 0; }
  else if (arg && !strcmp(cmd, "zfix")) {
    if (!strcmp(arg, "auto")) zeroFix = NAN;
    else { zeroFix = v; angleZero = v; }
  }
  else if (!strcmp(cmd, "ser")) usePots = false;
  else if (!strcmp(cmd, "pot")) { usePots = true; readPots(); }
  else if (!strcmp(cmd, "log")) logOn = !logOn;
  else if (strcmp(cmd, "?")) {
    Serial.println("perintah: kp|ki|kd|sp|kvp|kvi|kt|ktd|db|dblf|dblb|dbrf|dbrb|dbramp <nilai>, m|ml|mr <pwm>, cyc, zero, zfix <nilai|auto>, inv ang|ml|mr|el|er, pot, ser, log, ?");
    return;
  }
  printParams();
}

void handleSerial() {
  static char buf[32];
  static uint8_t len = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') {
      if (len < sizeof(buf) - 1) buf[len++] = c;
      continue;
    }
    if (!len) continue;
    buf[len] = 0;
    len = 0;
    handleCommand(buf);
  }
}

// ---------- OLED: kirim 1/16 layar per tick agar loop PID tidak terblok ----------
// display() Adafruit mengirim 1 KB sekaligus (~25 ms); di sini 64 byte (~1.7 ms) per tick.
void centerText(const char *s, int y) {  // teks ukuran 2 (12 px per huruf) di tengah
  oled.setCursor((128 - (int)strlen(s) * 12) / 2, y);
  oled.print(s);
}

// PERSIAPAN: layar status + nilai pot (tidak bergantian).
// BALANCING: 3 halaman bergantian tiap 3 s: judul, nama, data tuning.
void oledRender() {
  oled.clearDisplay();
  if (!running && !testPwm) {
    oled.setTextSize(2);
    centerText("PERSIAPAN", 0);
    oled.setTextSize(1);
    oled.setCursor(0, 20);
    if (zN) {
      uint32_t left = ARM_MS - min(ARM_MS, millis() - armStartMs);
      oled.println("Kalibrasi zero...");
      oled.print("Tahan diam "); oled.print(left / 1000.0f, 1); oled.println(" s");
    } else {
      oled.println(fabsf(angleRaw - ZERO_REF) < UP_ANGLE ? "Tahan DIAM" : "Tegakkan robot");
      oled.println();
    }
    // nilai pot tampil di sini supaya bisa diatur sebelum robot ditegakkan
    oled.print("Sudut "); oled.print(angleRaw, 1);
    oled.print(isnan(zeroFix) ? " Z " : " ZF "); oled.println(angleZero, 1);
    oled.print("Kp "); oled.print(kp, 1); oled.print("  Ki "); oled.println(ki, 2);
    oled.print("Kd "); oled.print(kd, 2); oled.print(" SP "); oled.print(sp, 1);
    oled.print(usePots ? " POT" : " SET");
    return;
  }
  uint8_t page = ((millis() - runStartMs) / 3000) % 3;
  if (page == 0) {
    oled.setTextSize(2);
    centerText("Tugas", 8);
    centerText("Rancang", 26);
    centerText("Mekatro", 44);
    return;
  }
  if (page == 1) {
    oled.setTextSize(2);
    centerText("Carol &", 16);
    centerText("Nico", 36);
    return;
  }
  oled.setTextSize(1);
  oled.setCursor(0, 0);
  // print(float) dipakai, bukan printf("%f"): newlib-nano default tidak mendukung float
  oled.print("Kp "); oled.print(kp, 2); oled.print("  Ki "); oled.println(ki, 3);
  oled.print("Kd "); oled.print(kd, 3); oled.print(" SP "); oled.println(sp, 2);
  oled.print("Ang "); oled.print(angle, 2); oled.print("  u "); oled.println((int)u);
  oled.print("EncL "); oled.println(encL);
  oled.print("EncR "); oled.println(encR);
  oled.print("Kvp "); oled.print(kvp, 2); oled.print(" Kvi "); oled.println(kvi, 3);
  oled.print("db "); for (int i = 0; i < 4; i++) { oled.print(db[i]); if (i < 3) oled.print('/'); }
  oled.println();
  if (testPwm) { oled.print(testSel == 1 ? "UJI L " : testSel == 2 ? "UJI R " : "UJI LR "); oled.print(testPwm); }
  else oled.print("BALANCING");
  oled.print(usePots ? "  [POT]" : "  [SET]");
}

void oledSendChunk(uint8_t idx) {  // idx 0..15 = 8 page x 2 setengah
  uint8_t page = idx >> 1, col = (idx & 1) * 64;
  Wire.beginTransmission(OLED_ADDR);
  Wire.write(0x00);
  Wire.write(0x21); Wire.write(col);  Wire.write(col + 63);  // kolom
  Wire.write(0x22); Wire.write(page); Wire.write(page);      // page
  Wire.endTransmission();
  Wire.beginTransmission(OLED_ADDR);
  Wire.write(0x40);
  Wire.write(oled.getBuffer() + page * 128 + col, 64);
  Wire.endTransmission();
}

void setup() {
  pinMode(PIN_EN, OUTPUT);
  digitalWrite(PIN_EN, LOW);
  Serial.begin(115200);  // USB CDC, tidak menunggu Serial Monitor dibuka

  pwmTim.setOverflow(20000, HERTZ_FORMAT);  // 20 kHz, tidak berdengung
  pwmTim.setMode(1, TIMER_OUTPUT_COMPARE_PWM1, PA_6);
  pwmTim.setMode(2, TIMER_OUTPUT_COMPARE_PWM1, PA_7_ALT1);  // ALT1 = TIM3 (default PA7 = TIM1)
  pwmTim.setMode(3, TIMER_OUTPUT_COMPARE_PWM1, PB_0_ALT1);
  pwmTim.setMode(4, TIMER_OUTPUT_COMPARE_PWM1, PB_1_ALT1);
  for (int ch = 1; ch <= 4; ch++) pwmTim.setCaptureCompare(ch, 0, RESOLUTION_10B_COMPARE_FORMAT);
  pwmTim.resume();

  __HAL_RCC_TIM2_CLK_ENABLE();
  __HAL_RCC_TIM4_CLK_ENABLE();
  encInit(TIM2, PA_0, PA_1);
  encInit(TIM4, PB_6, PB_7);

  analogReadResolution(12);

  Wire.setSCL(PB8);
  Wire.setSDA(PB9);
  Wire.begin();
  Wire.setClock(400000);
  mpuWrite(0x6B, 0x00);  // wake up
  mpuWrite(0x1A, 0x03);  // DLPF 44 Hz
  mpuWrite(0x1B, 0x00);  // gyro ±250 dps
  mpuWrite(0x1C, 0x00);  // accel ±2 g

  oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR, true, false);  // false: Wire sudah di-begin dengan pin kustom
  oled.setTextColor(SSD1306_WHITE);

  // kalibrasi bias gyro: tunggu robot TIDUR dan DIAM, lalu rata-rata 500 sampel (1 s); goyang -> ulang
  float acc, rate, sum = 0, rMin = 0, rMax = 0;
  int n = 0;
  const char *msg = "", *shown = nullptr;
  while (n < 500) {
    if (!mpuRead(acc, rate)) { delay(2); continue; }
    angleRaw = angleDir * acc;
    bool lying = fabsf(angleRaw - ZERO_REF) > LYING_ANGLE;
    bool moved = n && (fmaxf(rMax, rate) - fminf(rMin, rate) > GYRO_STILL);
    if (!lying || moved) {
      n = 0;
      msg = lying ? "Jangan digerakkan" : "Baringkan robot";
    } else {
      if (!n) { sum = 0; rMin = rMax = rate; }
      sum += rate; n++;
      rMin = fminf(rMin, rate); rMax = fmaxf(rMax, rate);
      msg = "Jangan digerakkan";
    }
    if (msg != shown) {  // display() ~25 ms, hanya saat pesan berubah
      oled.clearDisplay();
      oled.setTextSize(2); centerText("KALIBRASI", 0); centerText("GYRO", 18);
      oled.setTextSize(1); oled.setCursor(0, 44); oled.print(msg);
      oled.display();
      shown = msg;
    }
    delay(2);
  }
  gyroBias = sum / n;

  readPots();
  armStartMs = millis();
  lastUs = micros();
}

void loop() {
  handleSerial();

  uint32_t now = micros();
  if (now - lastUs < LOOP_US) return;
  float dt = (now - lastUs) * 1e-6f;
  lastUs = now;
  tick++;

  float acc, rate = 0;
  bool ok = mpuRead(acc, rate);
  if (ok) {
    rate = angleDir * (rate - gyroBias);
    angleRaw = 0.98f * (angleRaw + rate * dt) + 0.02f * angleDir * acc;  // complementary filter
  }
  angle = angleRaw - angleZero;

  int16_t dL = encLDir * encDelta(TIM2, encLastL);
  int16_t dR = encRDir * encDelta(TIM4, encLastR);
  encL += dL;
  encR += dR;
  speedF = 0.8f * speedF + 0.2f * (dL + dR);  // count per tick, low-pass
  diffSpeedF = 0.8f * diffSpeedF + 0.2f * (dL - dR);  // + = kiri lebih cepat

  float err = angle - sp;
  if (!ok || testPwm || fabsf(angle) > FALL_ANGLE) running = false;
  if (!running) {  // PERSIAPAN: kalibrasi zero = rata-rata sudut mentah selama ditahan tegak & diam ARM_MS
    bool upright = ok && !testPwm && fabsf(angleRaw - ZERO_REF) < UP_ANGLE;
    if (upright && zN && fmaxf(zMax, angleRaw) - fminf(zMin, angleRaw) > ZERO_STILL) upright = false;  // goyang
    if (!upright) {
      zN = 0;
    } else {
      if (!zN) { zSum = 0; zMin = zMax = angleRaw; armStartMs = millis(); }
      zSum += angleRaw; zN++;
      zMin = fminf(zMin, angleRaw); zMax = fmaxf(zMax, angleRaw);
      if (millis() - armStartMs >= ARM_MS) {  // zero berhasil -> BALANCING
        angleZero = isnan(zeroFix) ? zSum / zN : zeroFix;
        angle = angleRaw - angleZero;
        err = angle - sp;
        zN = 0;
        running = true;
        runStartMs = millis();
        diffPos = 0;
        iAngle = 0;
        pos = 0;
      }
    }
  }

  if (testPwm && millis() - lastCmdMs > TEST_TIMEOUT_MS) {
    testPwm = 0;
    Serial.println("uji motor: timeout, berhenti");
  }

  u = 0;
  if (testPwm) {
    u = testPwm;  // uji motor: tanpa PID, robot harus diangkat
    if (testCycle) {  // maju 3 s, stop 0.5 s, mundur 3 s, stop 0.5 s
      uint32_t ph = millis() % 7000;
      u = ph < 3000 ? testPwm : ph < 3500 ? 0 : ph < 6500 ? -testPwm : 0;
    }
  } else if (running) {
    iAngle = constrain(iAngle + err * dt, -I_MAX, I_MAX);
    pos = constrain(pos + (long)(dL + dR), -POS_MAX, POS_MAX);
    diffPos = constrain(diffPos + (long)(dL - dR), -POS_MAX, POS_MAX);
    // PID sudut + loop kecepatan/posisi dari encoder (tanda +: robot harus "mengejar" untuk mengerem)
    u = kp * err + ki * iAngle + kd * rate + kvp * speedF + kvi * pos;
  }
  // sinkron roda: kiri lebih maju (diff +) -> kiri dikurangi, kanan ditambah (berlaku juga saat mundur)
  float turn = (running && !testPwm) ? kt * diffPos + ktd * diffSpeedF : 0;
  int uL = motorLDir * withDb((int)(u - turn), db[0], db[1]);
  int uR = motorRDir * withDb((int)(u + turn), db[2], db[3]);
  if (testPwm && !(testSel & 1)) uL = 0;
  if (testPwm && !(testSel & 2)) uR = 0;
  digitalWrite(PIN_EN, uL || uR);
  motor(1, 2, uL);
  motor(3, 4, uR);

  if (logOn && tick % 4 == 0) {  // 50 Hz, format Serial Plotter
    Serial.print(angle, 2); Serial.print(',');
    Serial.print(u, 0); Serial.print(',');
    Serial.println(speedF, 2);
  }

  // tugas lambat, digilir agar tiap tick tetap < 5 ms
  uint8_t slot = tick % 20;
  if (slot == 0) {
    readPots();  // tiap 100 ms
  } else if (slot < 17) {
    static uint8_t chunk = 0;
    if (chunk == 0) oledRender();
    oledSendChunk(chunk);
    chunk = (chunk + 1) & 15;
  }
}
