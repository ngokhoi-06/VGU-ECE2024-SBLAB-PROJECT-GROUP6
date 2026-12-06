#define BLYNK_TEMPLATE_ID "TMPL6CaYJSUiN"
#define BLYNK_TEMPLATE_NAME "Automatic Clothes Drying Rack"
#define BLYNK_AUTH_TOKEN    "BLYNKAUTHTOKEN"
#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <Wire.h>
#include <BH1750.h>
// ==================== WIFI CONFIGURATION ====================
char ssid[] = "WIFINAME";
char pass[] = "WIFIPASSWORD";
// ==================== BLYNK CONFIGURATION ====================
const unsigned long BLYNK_TELEMETRY_INTERVAL = 5000;
const unsigned long BLYNK_RECONNECT_INTERVAL = 5000;
unsigned long lastBlynkTelemetry = 0;
unsigned long lastBlynkConnectAttempt = 0;
bool dashboardSynced = false;
// Last values sent to Blynk
int lastRainStatusSent = -1;
int lastRackPositionSent = -1;
int lastMotorStatusSent = -1;
// Motor status: 0 = Stopped, 1 = Extending, 2 = Retracting
int motorStatus = 0;
BH1750 lightMeter;
// ==================== PIN CONFIGURATION ====================
const int RAIN_AO_PIN = 34;
const int SDA_PIN     = 21;
const int SCL_PIN     = 22;
const int PWMA_PIN    = 25;
const int AIN1_PIN    = 26;
const int AIN2_PIN    = 27;
const int STBY_PIN    = 14;
// ==================== PWM & CURRENT/VOLTGE LIMITATION CONFIGURATION ====================
const int PWM_FREQ          = 20000;
const int PWM_RESOLUTION    = 8;
const uint8_t MAX_PWM_N20   = 170;
const uint8_t MOTOR_SPEED   = 155;
const unsigned long MOVE_TIME_MS = 4500;
// ==================== RAIN & LIGHT SENSOR CABLIBRATION ====================
const int RAIN_SAMPLES          = 12;
int dryAvg                      = 2650;
int wetAvg                      = 2000;
const int RAIN_DROP_THRESHOLD   = 150;
const int RAIN_CONFIRM_SAMPLES  = 3;
const float LUX_EXTEND_THRESHOLD  = 150.0;
const float LUX_RETRACT_THRESHOLD = 80.0;
// ==================== SYSTEM STATE ====================
enum RackState {
  STATE_UNKNOWN,
  STATE_EXTENDED,
  STATE_RETRACTED
};
RackState currentState = STATE_UNKNOWN;
bool bh1750Ready = false;
int rainWetCount = 0;
float smoothRainAvg = 0.0f;
bool hasRainInit = false;
// ==================== BLYNK HELPER FUNCTIONS ====================
// Convert local rack state to Blynk V3
int getRackPositionValue() {
  if (currentState == STATE_EXTENDED) {
    return 1;
  }
  if (currentState == STATE_RETRACTED) {
    return 2;
  }
  return 0;
}
// Send rain status only when it changes
void updateBlynkRainStatus(bool isRaining) {
  if (!Blynk.connected()) return;
  int newStatus = isRaining ? 1 : 0;
  if (newStatus != lastRainStatusSent) {
    Blynk.virtualWrite(V1, newStatus);
    lastRainStatusSent = newStatus;
  }
}
// Send rack position only when it changes
void updateBlynkRackPosition() {
  if (!Blynk.connected()) return;
  int newPosition = getRackPositionValue();
  if (newPosition != lastRackPositionSent) {
    Blynk.virtualWrite(V3, newPosition);
    lastRackPositionSent = newPosition;
  }
}
// Send motor status only when it changes
void updateBlynkMotorStatus(int newStatus) {
  motorStatus = newStatus;
  if (!Blynk.connected()) return;
  if (newStatus != lastMotorStatusSent) {
    Blynk.virtualWrite(V4, newStatus);
    lastMotorStatusSent = newStatus;
  }
}
// Synchronize all dashboard values after connection/reconnection
void syncBlynkDashboard(int rainAvg, bool isRaining, float lux) {
  if (!Blynk.connected()) return;
  Blynk.virtualWrite(V0, rainAvg);
  Blynk.virtualWrite(V1, isRaining ? 1 : 0);
  if (lux >= 0) {
    Blynk.virtualWrite(V2, lux);
  }
  Blynk.virtualWrite(V3, getRackPositionValue());
  Blynk.virtualWrite(V4, motorStatus);
  lastRainStatusSent = isRaining ? 1 : 0;
  lastRackPositionSent = getRackPositionValue();
  lastMotorStatusSent = motorStatus;
  lastBlynkTelemetry = millis();
  dashboardSynced = true;
  Serial.println("[Blynk] Dashboard synchronized.");
}
// Send sensor measurements periodically
void sendBlynkTelemetry(int rainAvg, float lux) {
  if (!Blynk.connected() || !dashboardSynced) return;
  if (millis() - lastBlynkTelemetry >= BLYNK_TELEMETRY_INTERVAL) {
    lastBlynkTelemetry = millis();
    Blynk.virtualWrite(V0, rainAvg);
    if (lux >= 0) {
      Blynk.virtualWrite(V2, lux);
    }
    Serial.println("[Blynk] Sensor telemetry updated.");
  }
}
// Immediately send latest sensor values before motor operation
void sendBlynkTelemetryNow(int rainAvg, float lux) {
  if (!Blynk.connected() || !dashboardSynced) return;
  Blynk.virtualWrite(V0, rainAvg);
  if (lux >= 0) {
    Blynk.virtualWrite(V2, lux);
  }
  lastBlynkTelemetry = millis();
  Serial.println("[Blynk] Immediate sensor update before motor.");
}
// Maintain Wi-Fi and Blynk connection
void maintainBlynkConnection() {
  if (WiFi.status() == WL_CONNECTED) {
    if (!Blynk.connected() &&
        millis() - lastBlynkConnectAttempt >= BLYNK_RECONNECT_INTERVAL) {
      lastBlynkConnectAttempt = millis();
      Serial.println("[Blynk] Attempting connection...");
      Blynk.connect(500);
    }
    if (Blynk.connected()) {
      Blynk.run();
    } else {
      dashboardSynced = false;
    }
  } else {
    dashboardSynced = false;
  }
}
// ==================== MOTOR CONTROL  ====================
void stopMotor() {
  digitalWrite(AIN1_PIN, LOW);
  digitalWrite(AIN2_PIN, LOW);
  ledcWrite(PWMA_PIN, 0);
  digitalWrite(STBY_PIN, LOW);
}
void moveMotor(bool extendRack, uint8_t speed, unsigned long durationMs) {
  uint8_t safeSpeed = (speed > MAX_PWM_N20) ? MAX_PWM_N20 : speed;
  digitalWrite(STBY_PIN, HIGH);
  delay(2);
  if (extendRack) {
    digitalWrite(AIN1_PIN, HIGH);
    digitalWrite(AIN2_PIN, LOW);
  } else {
    digitalWrite(AIN1_PIN, LOW);
    digitalWrite(AIN2_PIN, HIGH);
  }
  ledcWrite(PWMA_PIN, safeSpeed);
  delay(durationMs);
  stopMotor();
}
// ==================== SENSOR READING (AVERAGE + EMA) ====================
int readSmoothedRainADC(int &rainPercentOut, int &dropOut) {
  long sum = 0;
  for (int i = 0; i < RAIN_SAMPLES; i++) {
    sum += analogRead(RAIN_AO_PIN);
    delay(4);
  }
  int rawAvg = sum / RAIN_SAMPLES;
  if (!hasRainInit) {
    smoothRainAvg = rawAvg;
    hasRainInit = true;
  } else {
    smoothRainAvg = (0.7f * smoothRainAvg) + (0.3f * rawAvg);
  }
  int currentAvg = (int)round(smoothRainAvg);
  dropOut = dryAvg - currentAvg;
  int span = max(1, dryAvg - wetAvg);
  rainPercentOut = 0;
  if (dropOut > 10) {
    rainPercentOut = map(dropOut, 10, span, 0, 100);
    rainPercentOut = constrain(rainPercentOut, 0, 100);
  }
  return currentAvg;
}
// ==================== BH1750 INIT ====================
bool initBH1750() {
  if (lightMeter.begin(BH1750::CONTINUOUS_HIGH_RES_MODE, 0x23)) {
    Serial.println("BH1750 san sang tai dia chi 0x23.");
    return true;
  }
  if (lightMeter.begin(BH1750::CONTINUOUS_HIGH_RES_MODE, 0x5C)) {
    Serial.println("BH1750 san sang tai dia chi 0x5C.");
    return true;
  }
  Serial.println("Canh bao: Khong tim thay BH1750!");
  return false;
}
// ==================== SETUP ====================
void setup() {
  Serial.begin(115200);
  delay(500);
  // Rain sensor
  analogReadResolution(12);
  analogSetPinAttenuation(RAIN_AO_PIN, ADC_11db);
  pinMode(RAIN_AO_PIN, INPUT);
  // Motor driver
  pinMode(PWMA_PIN, OUTPUT);
  pinMode(AIN1_PIN, OUTPUT);
  pinMode(AIN2_PIN, OUTPUT);
  pinMode(STBY_PIN, OUTPUT);
  // ESP32 Arduino Core 3.x PWM
  ledcAttach(PWMA_PIN, PWM_FREQ, PWM_RESOLUTION);
  stopMotor();
  // BH1750
  Wire.begin(SDA_PIN, SCL_PIN);
  bh1750Ready = initBH1750();
  // Wi-Fi and Blynk
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(ssid, pass);
  Blynk.config(BLYNK_AUTH_TOKEN);
  // Allow the first connection attempt immediately
  lastBlynkConnectAttempt = millis() - BLYNK_RECONNECT_INTERVAL;
  Serial.println("=== SMART CLOTHES DRYING RACK ===");
  Serial.println("Local control initialized.");
  Serial.println("Connecting to Wi-Fi and Blynk...");
}
// ==================== MAIN LOOP ====================
void loop() {
  // Maintain Blynk connection
  maintainBlynkConnection();
  // Read rain sensor
  int rainPercent = 0;
  int rainDrop = 0;
  int rainAvg = readSmoothedRainADC(rainPercent, rainDrop);
  // Read BH1750
  float lux = bh1750Ready ? lightMeter.readLightLevel() : -1.0f;
  if (!bh1750Ready || lux < 0) {
    bh1750Ready = initBH1750();
    lux = bh1750Ready ? lightMeter.readLightLevel() : -1.0f;
  }
  // Confirm rain through consecutive readings
  bool rawWet = (rainDrop >= RAIN_DROP_THRESHOLD);
  if (rawWet) {
    if (rainWetCount < RAIN_CONFIRM_SAMPLES) {
      rainWetCount++;
    }
  } else {
    rainWetCount = 0;
  }
  bool isRaining = (rainWetCount >= RAIN_CONFIRM_SAMPLES);
  // Synchronize dashboard after initial connection/reconnection
  if (Blynk.connected() && !dashboardSynced) {
    syncBlynkDashboard(rainAvg, isRaining, lux);
  }
  // Periodic sensor telemetry: V0 and V2 every 5 seconds
  sendBlynkTelemetry(rainAvg, lux);
  // Rain status: V1 only when status changes
  updateBlynkRainStatus(isRaining);
  // ==================== LOCAL CONTROL LOGIC ====================
  RackState desiredState = currentState;
  if (isRaining) {
    desiredState = STATE_RETRACTED;
  } else if (lux >= 0) {
    if (lux >= LUX_EXTEND_THRESHOLD) {
      desiredState = STATE_EXTENDED;
    } else if (lux <= LUX_RETRACT_THRESHOLD) {
      desiredState = STATE_RETRACTED;
    } else if (currentState == STATE_UNKNOWN) {
      desiredState = STATE_RETRACTED;
    }
  } else if (currentState == STATE_UNKNOWN) {
    desiredState = STATE_RETRACTED;
  }
  // ==================== SERIAL MONITOR ====================
  Serial.print("Rain Avg: ");
  Serial.print(rainAvg);
  Serial.print(" | Drop: ");
  Serial.print(rainDrop);
  Serial.print(" | Rain%: ");
  Serial.print(rainPercent);
  Serial.print("% | Rain: ");
  Serial.print(isRaining ? "YES" : "NO");
  Serial.print(" | Light: ");
  if (lux >= 0) {
    Serial.print(lux, 1);
    Serial.print(" lx");
  } else {
    Serial.print("ERR");
  }
  Serial.print(" | State: ");
  Serial.print(
    currentState == STATE_EXTENDED ? "EXTENDED" :
    (currentState == STATE_RETRACTED ? "RETRACTED" : "UNKNOWN")
  );
  Serial.print(" -> Target: ");
  Serial.println(
    desiredState == STATE_EXTENDED ? "EXTENDED" : "RETRACTED"
  );
  // ==================== MOTOR CONTROL ====================
  if (desiredState != currentState) {
    // Send the latest sensor values before motor starts
    sendBlynkTelemetryNow(rainAvg, lux);
    if (desiredState == STATE_EXTENDED) {
      Serial.println("-> Dua gian phoi RA...");
      // V4 = 1: Extending
      updateBlynkMotorStatus(1);
    } else {
      Serial.println("-> Thu gian phoi VAO...");
      // V4 = 2: Retracting
      updateBlynkMotorStatus(2);
    }
    // Process Blynk updates before starting motor
    if (Blynk.connected()) {
      Blynk.run();
    }
    // Original local motor operation
    if (desiredState == STATE_EXTENDED) {
      moveMotor(true, MOTOR_SPEED, MOVE_TIME_MS);
    } else {
      moveMotor(false, MOTOR_SPEED, MOVE_TIME_MS);
    }
    // Update local rack state after movement
    currentState = desiredState;
    // V4 = 0: Stopped
    updateBlynkMotorStatus(0);
    // V3: Update rack position only when it changes
    updateBlynkRackPosition();
    // NProcess final dashboard updates after motor stops
    if (Blynk.connected()) {
      Blynk.run();
    }
  }
  delay(500);
}
