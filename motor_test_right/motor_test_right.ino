// Uji motor kanan BTS7960: maju 3 s, stop 0.5 s, mundur 3 s, stop 0.5 s, terus-menerus.
// PWM penuh (pin HIGH konstan), R_EN/L_EN selalu HIGH. Tidak butuh USB.
// LED PC13 menyala = fase MAJU (RPWM aktif), mati = mundur/stop.
// PERINGATAN: tidak ada auto-stop. Robot harus DIANGKAT. Berhenti = cabut baterai motor.

const uint32_t RPWM_L = PA6, LPWM_L = PA7, RPWM_R = PB0, LPWM_R = PB1, EN = PB12, LED = PC13;

void drive(bool r, bool l) {
  digitalWrite(RPWM_R, r);
  digitalWrite(LPWM_R, l);
  digitalWrite(LED, !r);  // LED PC13 aktif LOW
}

void setup() {
  for (uint32_t p : {RPWM_L, LPWM_L, RPWM_R, LPWM_R, EN, LED}) pinMode(p, OUTPUT);
  digitalWrite(RPWM_L, LOW);  // motor kiri diam (EN dipakai bersama)
  digitalWrite(LPWM_L, LOW);
  digitalWrite(EN, HIGH);
}

void loop() {
  drive(HIGH, LOW); delay(3000);  // maju: M+ = 12 V
  drive(LOW, LOW);  delay(500);
  drive(LOW, HIGH); delay(3000);  // mundur: M- = 12 V
  drive(LOW, LOW);  delay(500);
}
