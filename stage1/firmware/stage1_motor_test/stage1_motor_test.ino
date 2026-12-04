// Stage 1 motor test: forward 5 s, stop, reverse 5 s, stop. Nothing else.
// Board: "ESP32 Dev Module" (esp32 core 2.x or 3.x). Needs only the ESP32, the MX1508, the motor and the battery:
// no IMU, no saved settings, so if the wheels do not turn the fault is in the motor, the driver or the power.
//
// HOLD THE ROBOT OFF THE GROUND (or lay it on its side with the wheels free). The run starts 3 s after reset.
// Press EN (reset) on the ESP32 to run it again. Serial, 115200, says which phase it is in.
//
// What to look for:
//   forward phase: the wheels turn the way that would roll the robot towards its front. If they turn the other
//                  way, nothing is wrong with the wiring: note it, the balance sketch has "dir -1" for that.
//   reverse phase: the same speed the other way.
//   nothing turns: battery switch on? MX1508 VCC and GND? IN1 on GPIO 25, IN2 on GPIO 26? Motor on MOTOR-A?
const uint8_t PIN_M1 = 25, PIN_M2 = 26;       // MX1508 IN1, IN2 (motor A)
const uint8_t PIN_BATT = 36;                  // VP: battery through 100k over 33k (optional for this test)
const uint8_t PIN_LED = 2;
const uint8_t CH_M1 = 0, CH_M2 = 1;
const uint32_t MOTOR_PWM_HZ = 20000;
const uint8_t  MOTOR_BITS = 10;
const uint32_t MOTOR_MAX = (1u << MOTOR_BITS) - 1;
const float    BATT_DIV = (100.0f + 33.0f) / 33.0f;
const float    V_TEST = 4.5f;                 // average volts at the motor (it is a 6 V motor)
const uint32_t RUN_MS = 5000, PAUSE_MS = 1000, RAMP_MS = 300;

void pwmAttach(uint8_t pin, uint8_t ch) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttachChannel(pin, MOTOR_PWM_HZ, MOTOR_BITS, ch);
#else
  ledcSetup(ch, MOTOR_PWM_HZ, MOTOR_BITS);  ledcAttachPin(pin, ch);
#endif
}
void pwmWrite(uint8_t pin, uint8_t ch, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch;  ledcWrite(pin, duty);
#else
  (void)pin;  ledcWrite(ch, duty);
#endif
}
// Slow decay, as the balance sketch: one input high, the other PWMed low. d = -1..1 of the battery voltage.
void drive(float d) {
  d = constrain(d, -1.0f, 1.0f);
  uint32_t on = (uint32_t)lroundf(fabsf(d) * MOTOR_MAX);
  if (d >= 0) { pwmWrite(PIN_M1, CH_M1, MOTOR_MAX);  pwmWrite(PIN_M2, CH_M2, MOTOR_MAX - on); }
  else        { pwmWrite(PIN_M2, CH_M2, MOTOR_MAX);  pwmWrite(PIN_M1, CH_M1, MOTOR_MAX - on); }
}
void coast() { pwmWrite(PIN_M1, CH_M1, 0);  pwmWrite(PIN_M2, CH_M2, 0); }

float readBatt() {
  uint32_t mv = 0;
  for (int i = 0; i < 16; i++) mv += analogReadMilliVolts(PIN_BATT);
  return mv / 16.0f * BATT_DIV / 1000.0f;
}
// Run at duty d for RUN_MS with a short ramp at each end so the gearbox is not slammed.
void run(float d, const char *name) {
  Serial.printf("%s: %.0f %% duty for %lu s\n", name, fabsf(d) * 100, (unsigned long)(RUN_MS / 1000));
  uint32_t t0 = millis(), lastPrint = 0;
  for (;;) {
    uint32_t t = millis() - t0;
    if (t >= RUN_MS) break;
    float k = 1.0f;
    if (t < RAMP_MS) k = (float)t / RAMP_MS;
    else if (t > RUN_MS - RAMP_MS) k = (float)(RUN_MS - t) / RAMP_MS;
    drive(d * k);
    digitalWrite(PIN_LED, (t / 100) & 1);
    if (t - lastPrint >= 1000) { lastPrint = t;  Serial.printf("  %lu s  battery %.2f V\n", (unsigned long)(t / 1000), readBatt()); }
    delay(5);
  }
  coast();
  digitalWrite(PIN_LED, LOW);
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  pwmAttach(PIN_M1, CH_M1);  pwmAttach(PIN_M2, CH_M2);  coast();
  analogSetPinAttenuation(PIN_BATT, ADC_11db);
  Serial.println("\nStage 1 motor test. Wheels off the ground. Starting in 3 s...");
  for (int i = 0; i < 6; i++) { digitalWrite(PIN_LED, i & 1);  delay(500); }
  float vb = readBatt();
  bool sensed = vb > 5.0f && vb < 9.0f;       // no divider fitted: the pin floats, do not trust it
  float d = V_TEST / (sensed ? vb : 8.0f);
  if (sensed) Serial.printf("battery %.2f V\n", vb);
  else Serial.printf("battery sense reads %.2f V (no divider on GPIO 36, or the battery is off): assuming 8 V\n", vb);
  run(+d, "FORWARD");
  Serial.println("stop");
  delay(PAUSE_MS);
  run(-d, "REVERSE");
  Serial.println("stop. Done. Press EN to run it again.");
}

void loop() {
  digitalWrite(PIN_LED, (millis() / 1000) & 1);   // slow blink: finished
  delay(50);
}
