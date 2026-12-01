// Uji kedua motor: MAJU 3 s, stop 0.5 s, MUNDUR 3 s, stop 0.5 s, terus-menerus. PWM 80% @ 20 kHz.
// Arah fisik dari uji 2026-11-30: maju = kiri LPWM (PA7) + kanan RPWM (PB0).
// LED PC13 menyala = fase MAJU. R_EN/L_EN selalu HIGH. Tidak butuh USB.
// PERINGATAN: tidak ada auto-stop. Robot harus DIANGKAT. Berhenti = cabut baterai motor.

const uint32_t EN = PB12, LED = PC13;
const uint32_t DUTY = 80;  // persen

HardwareTimer pwmTim(TIM3);  // CH1 PA6 = kiri RPWM, CH2 PA7 = kiri LPWM, CH3 PB0 = kanan RPWM, CH4 PB1 = kanan LPWM

void drive(int dir) {  // 1 = maju, -1 = mundur, 0 = stop
  pwmTim.setCaptureCompare(1, dir < 0 ? DUTY : 0, PERCENT_COMPARE_FORMAT);
  pwmTim.setCaptureCompare(2, dir > 0 ? DUTY : 0, PERCENT_COMPARE_FORMAT);
  pwmTim.setCaptureCompare(3, dir > 0 ? DUTY : 0, PERCENT_COMPARE_FORMAT);
  pwmTim.setCaptureCompare(4, dir < 0 ? DUTY : 0, PERCENT_COMPARE_FORMAT);
  digitalWrite(LED, dir > 0 ? LOW : HIGH);  // LED PC13 aktif LOW
}

void setup() {
  pinMode(EN, OUTPUT);
  pinMode(LED, OUTPUT);
  pwmTim.setOverflow(20000, HERTZ_FORMAT);
  pwmTim.setMode(1, TIMER_OUTPUT_COMPARE_PWM1, PA_6);
  pwmTim.setMode(2, TIMER_OUTPUT_COMPARE_PWM1, PA_7_ALT1);
  pwmTim.setMode(3, TIMER_OUTPUT_COMPARE_PWM1, PB_0_ALT1);
  pwmTim.setMode(4, TIMER_OUTPUT_COMPARE_PWM1, PB_1_ALT1);
  drive(0);
  pwmTim.resume();
  digitalWrite(EN, HIGH);
}

void loop() {
  drive(1);  delay(3000);
  drive(0);  delay(500);
  drive(-1); delay(3000);
  drive(0);  delay(500);
}
