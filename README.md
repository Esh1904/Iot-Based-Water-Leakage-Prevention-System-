# Iot-Based-Water-Leakage-Prevention-System-
/*
 * ============================================================
 *   ESP32 WATER LEAKAGE DETECTION SYSTEM
 * ============================================================
 *  Components:
 *   - Flow Sensor 1     → GPIO 25 (Input Side)
 *   - Flow Sensor 2     → GPIO 26 (Output Side)
 *   - Ultrasonic 1      → TRIG: GPIO 5  | ECHO: GPIO 18
 *   - Ultrasonic 2      → TRIG: GPIO 19 | ECHO: GPIO 17
 *   - Water Level Sensor→ AO:   GPIO 34
 *   - Relay Module      → GPIO 4
 *   - Buzzer            → GPIO 23
 *   - LCD 16x2 (I2C)   → SDA: GPIO 21 | SCL: GPIO 22
 *
 *  Libraries Required (install via Arduino Library Manager):
 *   - LiquidCrystal_I2C  (by Frank de Brabander)
 *
 *  Board: ESP32 Dev Module
 * ============================================================
 */

#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// ─────────────────────────────────────────
//  PIN DEFINITIONS
// ─────────────────────────────────────────
#define FLOW_SENSOR_1_PIN   25    // Input side flow sensor
#define FLOW_SENSOR_2_PIN   26    // Output side flow sensor

#define ULTRASONIC1_TRIG    5
#define ULTRASONIC1_ECHO    18
#define ULTRASONIC2_TRIG    19
#define ULTRASONIC2_ECHO    17

#define WATER_LEVEL_PIN     34    // Analog input (ADC)

#define RELAY_PIN           4     // LOW = relay ON (active low)
#define BUZZER_PIN          23

// ─────────────────────────────────────────
//  CONFIGURATION
// ─────────────────────────────────────────
#define FLOW_DIFF_THRESHOLD   10.0   // % difference to trigger leak alert
#define ULTRASONIC_THRESHOLD  5.0    // cm — water detected if distance < this
#define WATER_LEVEL_THRESHOLD 500    // ADC value (0–4095), ~40% of 3.3V
#define BUZZER_BEEP_MS        200    // ms per beep
#define LEAK_CONFIRM_COUNT    3      // consecutive readings before alerting

// ─────────────────────────────────────────
//  LCD SETUP  (I2C address 0x27, 16 cols, 2 rows)
// ─────────────────────────────────────────
LiquidCrystal_I2C lcd(0x27, 16, 2);

// ─────────────────────────────────────────
//  FLOW SENSOR VARIABLES
// ─────────────────────────────────────────
volatile int flow1PulseCount = 0;
volatile int flow2PulseCount = 0;

float flow1Rate = 0.0;   // L/min
float flow2Rate = 0.0;   // L/min

// Flow sensor calibration factor (pulses per litre)
// YF-S201 = 7.5 pulses per second per L/min
#define FLOW_CALIBRATION_FACTOR  7.5

// ─────────────────────────────────────────
//  INTERRUPT SERVICE ROUTINES
// ─────────────────────────────────────────
void IRAM_ATTR flow1ISR() {
  flow1PulseCount++;
}

void IRAM_ATTR flow2ISR() {
  flow2PulseCount++;
}

// ─────────────────────────────────────────
//  TIMING
// ─────────────────────────────────────────
unsigned long lastFlowCalc    = 0;
unsigned long lastSensorCheck = 0;
unsigned long lastLCDUpdate   = 0;

#define FLOW_INTERVAL    1000   // calculate flow every 1 second
#define SENSOR_INTERVAL  500    // check ultrasonic + water level every 500ms
#define LCD_INTERVAL     1000   // update LCD every 1 second

// ─────────────────────────────────────────
//  LEAK DETECTION STATE
// ─────────────────────────────────────────
bool leakDetected        = false;
bool leakFromFlow        = false;
bool leakFromUltrasonic1 = false;
bool leakFromUltrasonic2 = false;
bool leakFromWaterLevel  = false;

int  leakConfirmCounter  = 0;

// ─────────────────────────────────────────
//  HELPER: Measure distance (ultrasonic)
// ─────────────────────────────────────────
float measureDistance(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 30000); // 30ms timeout
  if (duration == 0) return 999.0; // no echo = nothing detected

  float distance = (duration * 0.0343) / 2.0;  // cm
  return distance;
}

// ─────────────────────────────────────────
//  HELPER: Trigger alarm
// ─────────────────────────────────────────
void triggerAlarm(bool state) {
  if (state) {
    digitalWrite(RELAY_PIN, LOW);   // Relay ON (active low) — cuts water supply
    digitalWrite(BUZZER_PIN, HIGH);
  } else {
    digitalWrite(RELAY_PIN, HIGH);  // Relay OFF
    digitalWrite(BUZZER_PIN, LOW);
  }
}

// ─────────────────────────────────────────
//  HELPER: Beep pattern
// ─────────────────────────────────────────
void beepAlert(int times) {
  for (int i = 0; i < times; i++) {
    digitalWrite(BUZZER_PIN, HIGH);
    delay(BUZZER_BEEP_MS);
    digitalWrite(BUZZER_PIN, LOW);
    delay(BUZZER_BEEP_MS);
  }
}

// ─────────────────────────────────────────
//  HELPER: LCD print helper
// ─────────────────────────────────────────
void lcdPrint(int col, int row, String text) {
  lcd.setCursor(col, row);
  lcd.print(text);
}

void lcdClearLine(int row) {
  lcd.setCursor(0, row);
  lcd.print("                "); // 16 spaces
}

// ─────────────────────────────────────────
//  SETUP
// ─────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  Serial.println("\n========================================");
  Serial.println("  ESP32 Water Leakage Detection System");
  Serial.println("========================================");

  // Pin modes
  pinMode(FLOW_SENSOR_1_PIN, INPUT_PULLUP);
  pinMode(FLOW_SENSOR_2_PIN, INPUT_PULLUP);
  pinMode(ULTRASONIC1_TRIG, OUTPUT);
  pinMode(ULTRASONIC1_ECHO, INPUT);
  pinMode(ULTRASONIC2_TRIG, OUTPUT);
  pinMode(ULTRASONIC2_ECHO, INPUT);
  pinMode(WATER_LEVEL_PIN, INPUT);
  pinMode(RELAY_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);

  // Default states — relay OFF, buzzer OFF
  digitalWrite(RELAY_PIN, HIGH);
  digitalWrite(BUZZER_PIN, LOW);

  // Attach flow sensor interrupts
  attachInterrupt(digitalPinToInterrupt(FLOW_SENSOR_1_PIN), flow1ISR, RISING);
  attachInterrupt(digitalPinToInterrupt(FLOW_SENSOR_2_PIN), flow2ISR, RISING);

  // LCD init
  Wire.begin(21, 22);  // SDA=21, SCL=22
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcdPrint(0, 0, "Water Leakage");
  lcdPrint(0, 1, "System Ready!");
  Serial.println("[LCD] Initialized");

  // Startup beep
  beepAlert(2);
  delay(2000);

  lcd.clear();
  lcdPrint(0, 0, "Monitoring...");
  Serial.println("[SYSTEM] Monitoring started.");
}

// ─────────────────────────────────────────
//  MAIN LOOP
// ─────────────────────────────────────────
void loop() {
  unsigned long now = millis();

  // ── 1. CALCULATE FLOW RATES every 1 second ──────────────
  if (now - lastFlowCalc >= FLOW_INTERVAL) {
    lastFlowCalc = now;

    // Disable interrupts briefly to read pulse counts safely
    detachInterrupt(digitalPinToInterrupt(FLOW_SENSOR_1_PIN));
    detachInterrupt(digitalPinToInterrupt(FLOW_SENSOR_2_PIN));

    int pulses1 = flow1PulseCount;
    int pulses2 = flow2PulseCount;
    flow1PulseCount = 0;
    flow2PulseCount = 0;

    attachInterrupt(digitalPinToInterrupt(FLOW_SENSOR_1_PIN), flow1ISR, RISING);
    attachInterrupt(digitalPinToInterrupt(FLOW_SENSOR_2_PIN), flow2ISR, RISING);

    // Convert pulses to L/min
    flow1Rate = (pulses1 / FLOW_CALIBRATION_FACTOR);
    flow2Rate = (pulses2 / FLOW_CALIBRATION_FACTOR);

    Serial.print("[FLOW] In: ");
    Serial.print(flow1Rate, 2);
    Serial.print(" L/min  Out: ");
    Serial.print(flow2Rate, 2);
    Serial.println(" L/min");

    // ── Flow difference leak check ──
    // If input flow is significantly higher than output = water lost = LEAK
    if (flow1Rate > 0.5) { // only check when water is actually flowing
      float diff = flow1Rate - flow2Rate;
      float diffPercent = (diff / flow1Rate) * 100.0;

      if (diffPercent > FLOW_DIFF_THRESHOLD) {
        leakFromFlow = true;
        Serial.print("[ALERT] Flow difference: ");
        Serial.print(diffPercent, 1);
        Serial.println("% — LEAK DETECTED!");
      } else {
        leakFromFlow = false;
      }
    } else {
      leakFromFlow = false;
    }
  }

  // ── 2. CHECK ULTRASONIC + WATER LEVEL every 500ms ────────
  if (now - lastSensorCheck >= SENSOR_INTERVAL) {
    lastSensorCheck = now;

    // Ultrasonic distances
    float dist1 = measureDistance(ULTRASONIC1_TRIG, ULTRASONIC1_ECHO);
    float dist2 = measureDistance(ULTRASONIC2_TRIG, ULTRASONIC2_ECHO);

    // Water level (ADC 0–4095)
    int waterLevel = analogRead(WATER_LEVEL_PIN);

    Serial.print("[US1] ");
    Serial.print(dist1, 1);
    Serial.print(" cm  [US2] ");
    Serial.print(dist2, 1);
    Serial.print(" cm  [WL] ");
    Serial.println(waterLevel);

    // Ultrasonic: water puddle detected if distance is very small
    leakFromUltrasonic1 = (dist1 < ULTRASONIC_THRESHOLD);
    leakFromUltrasonic2 = (dist2 < ULTRASONIC_THRESHOLD);

    // Water level sensor: flooded if above threshold
    leakFromWaterLevel = (waterLevel > WATER_LEVEL_THRESHOLD);

    if (leakFromUltrasonic1) Serial.println("[ALERT] Ultrasonic 1 — Water detected!");
    if (leakFromUltrasonic2) Serial.println("[ALERT] Ultrasonic 2 — Water detected!");
    if (leakFromWaterLevel)  Serial.println("[ALERT] Water Level Sensor — Flooding detected!");
  }

  // ── 3. DETERMINE OVERALL LEAK STATUS ─────────────────────
  bool anyLeak = leakFromFlow || leakFromUltrasonic1 ||
                 leakFromUltrasonic2 || leakFromWaterLevel;

  if (anyLeak) {
    leakConfirmCounter++;
    if (leakConfirmCounter >= LEAK_CONFIRM_COUNT) {
      if (!leakDetected) {
        // First time triggering
        leakDetected = true;
        Serial.println("========================================");
        Serial.println("  !! WATER LEAK CONFIRMED — ALARM ON !!");
        Serial.println("========================================");
      }
      triggerAlarm(true);
    }
  } else {
    leakConfirmCounter = 0;
    if (leakDetected) {
      leakDetected = false;
      Serial.println("[OK] Leak cleared. System normal.");
      triggerAlarm(false);
    }
  }

  // ── 4. UPDATE LCD every 1 second ─────────────────────────
  if (now - lastLCDUpdate >= LCD_INTERVAL) {
    lastLCDUpdate = now;
    lcd.clear();

    if (leakDetected) {
      // Show which sensor triggered
      lcdPrint(0, 0, "!! LEAK DETECTED");
      String source = "";
      if (leakFromFlow)        source = "Flow Diff";
      else if (leakFromUltrasonic1) source = "Sensor 1";
      else if (leakFromUltrasonic2) source = "Sensor 2";
      else if (leakFromWaterLevel)  source = "WaterLevel";
      lcdPrint(0, 1, "Src:" + source + "       ");
    } else {
      // Normal display: flow rates
      String line1 = "IN:" + String(flow1Rate, 1) + " OUT:" + String(flow2Rate, 1);
      lcdPrint(0, 0, line1);

      int waterLevel = analogRead(WATER_LEVEL_PIN);
      int wlPercent  = map(waterLevel, 0, 4095, 0, 100);
      String line2   = "WL:" + String(wlPercent) + "% NORMAL  ";
      lcdPrint(0, 1, line2);
    }
  }

  delay(10); // small yield to avoid watchdog reset
}
