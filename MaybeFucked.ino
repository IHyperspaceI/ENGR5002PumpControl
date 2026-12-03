// A0 = pot, A3 = pressure sensor, D5 = PWM

// ---------- Pins ----------
const int POT_PIN      = A0;
const int PRESSURE_PIN = A3;
const int PWM_PIN      = 5;

// ---------- Settings ----------
const float SENSOR_VS     = 5.0;     // V
const float MAX_SETPOINT  = 22.0;    // kPa
const float MIN_SETPOINT  = 0.5;     // kPa
const float FILTER_ALPHA  = 0.3;     // 0-1, higher = less smoothing

const unsigned long LOOP_MS  = 50;
const unsigned long PRINT_MS = 250;

const float Kp = 10.0;
const float Ki = 5.0;
const float Kd = 0.0;

// ---------- State ----------
float iTerm = 0;
float lastPressure = 0;
float pressure = 0;
unsigned long lastLoop = 0;
unsigned long lastPrint = 0;

// ---------- Sensor ----------
float readPressure() {
  long sum = 0;
  for (int i = 0; i < 16; i++) sum += analogRead(PRESSURE_PIN);
  float volts = (sum / 16.0) * 5.0 / 1023.0;      // 10-bit ADC, 5 V reference
  float kPa = volts / (SENSOR_VS * 0.018) - 0.04 / 0.018;
  return max(kPa, 0.0f);
}

// ---------- PID ----------
float pid(float setpoint, float measured, float dt) {
  float error = setpoint - measured;

  iTerm = constrain(iTerm + Ki * error * dt, 0.0f, 255.0f);

  float dTerm = -Kd * (measured - lastPressure) / dt;
  lastPressure = measured;

  return constrain(Kp * error + iTerm + dTerm, 0.0f, 255.0f);
}

// ---------- Arduino ----------
void setup() {
  Serial.begin(9600);
  pinMode(PWM_PIN, OUTPUT);
  analogWrite(PWM_PIN, 0);
  delay(2000);
  lastLoop = millis();
}

void loop() {
  unsigned long now = millis();
  if (now - lastLoop < LOOP_MS) return;
  float dt = (now - lastLoop) / 1000.0;
  lastLoop = now;

  float setpoint = analogRead(POT_PIN) * MAX_SETPOINT / 1023.0;
  pressure += FILTER_ALPHA * (readPressure() - pressure);

  float pwm = 0;
  if (setpoint >= MIN_SETPOINT) {
    pwm = pid(setpoint, pressure, dt);
  } else {
    iTerm = 0;                       // pump off: reset controller
    lastPressure = pressure;
  }
  analogWrite(PWM_PIN, (int)(pwm + 0.5));

  if (now - lastPrint >= PRINT_MS) {
    lastPrint = now;
    Serial.print("Set:");  Serial.print(setpoint, 1);
    Serial.print(", P:");  Serial.print(pressure, 1);
    Serial.print(", PWM:"); Serial.print((int)pwm);
    Serial.println("/255");
  }
}
