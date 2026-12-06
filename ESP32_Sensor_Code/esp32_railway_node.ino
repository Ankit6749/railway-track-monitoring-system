#include <Wire.h>
#include <MPU6050.h>
#include <DHT.h>

// Pin Definitions
#define TRIG_PIN 5
#define ECHO_PIN 18
#define VIB_PIN  19
#define DHT_PIN  4
#define DHT_TYPE DHT11
#define CAM_TRIG 23  // Wakes ESP32-CAM on anomaly

MPU6050 mpu;
DHT dht(DHT_PIN, DHT_TYPE);

// Thresholds for Double-Filter Stage 1
const float DIST_BASELINE_CM = 15.0;
const float DIST_TOLERANCE   = 2.0;
const float ACCEL_THRESH_G   = 2.2;
const float TEMP_MAX_C       = 55.0;

// Temporal Linear Heuristic Algorithm (TLHA) Window Parameters
int windowSkip = 1;
const int MAX_SKIP = 10;

void setup() {
  Serial.begin(115200);
  Wire.begin();
  mpu.initialize();
  dht.begin();

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(VIB_PIN, INPUT);
  pinMode(CAM_TRIG, OUTPUT);
  digitalWrite(CAM_TRIG, LOW);
}

float readUltrasonicCM() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duration = pulseIn(ECHO_PIN, HIGH, 30000);
  return (duration * 0.0343) / 2.0;
}

void loop() {
  float dist = readUltrasonicCM();
  int vibState = digitalRead(VIB_PIN);
  float temp = dht.readTemperature();

  int16_t ax, ay, az;
  mpu.getAcceleration(&ax, &ay, &az);
  float totalG = sqrt(pow(ax / 16384.0, 2) + pow(ay / 16384.0, 2) + pow(az / 16384.0, 2));

  bool anomaly = (abs(dist - DIST_BASELINE_CM) > DIST_TOLERANCE) ||
                 (vibState == HIGH) ||
                 (totalG > ACCEL_THRESH_G) ||
                 (!isnan(temp) && temp > TEMP_MAX_C);

  if (anomaly) {
    windowSkip = 1; // Reset TLHA window immediately on anomaly
    digitalWrite(CAM_TRIG, HIGH); // Wake ESP32-CAM for YOLO verification
    Serial.printf("ALERT | Dist: %.2f cm | Vib: %d | Accel: %.2f g | Temp: %.1f C\n",
                  dist, vibState, totalG, temp);
    delay(500);
    digitalWrite(CAM_TRIG, LOW);
  } else {
    // Expand sleep window linearly during normal track conditions
    windowSkip = min(windowSkip + 1, MAX_SKIP);
    Serial.printf("NORMAL | Next sleep window: %d s\n", windowSkip);
  }

  esp_sleep_enable_timer_wakeup((uint64_t)windowSkip * 1000000ULL);
  esp_deep_sleep_start();
}