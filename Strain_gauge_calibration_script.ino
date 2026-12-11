/*
 ME470 strain gauge readout — reconstructed from final project settings.
 NOT a byte-for-byte copy of the original uploaded firmware.
 XIAO ESP32-S3 + SparkFun Qwiic Scale NAU7802 Arduino Library.

 Wiring: GPIO5 -> SDA, GPIO6 -> SCL, shared GND, 3.3V supply to board.
 One 350-ohm gauge + three 350-ohm precision completion resistors.
 Ensure bridge excitation and ADC reference used below match actual circuit.

 Serial: 115200. Type 'z' to tare when gripper is unloaded.
 Measurements: mean of 50 ADC samples, then EMA on calculated microstrain.
*/
#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_Qwiic_Scale_NAU7802_Arduino_Library.h>

NAU7802 adc;

constexpr int SDA_PIN = 5;
constexpr int SCL_PIN = 6;
constexpr float GAUGE_FACTOR = 2.0f;
constexpr float V_EXCITATION = 3.0f; // actual bridge excitation: verify experimentally
constexpr float V_REF = 3.0f;        // effective ADC reference: verify against board setup
constexpr float GAIN = 32.0f;
constexpr float ADC_FULL_SCALE = 8388608.0f; // signed 24-bit ADC scale
constexpr int ZERO_SAMPLES = 200;
constexpr int MEASUREMENT_SAMPLES = 50;
constexpr uint32_t WARMUP_MS = 30000;
constexpr float ALPHA = 0.65f;
constexpr uint32_t SAMPLE_TIMEOUT_MS = 2500;

float zeroOffset = 0.0f;
float filteredMicrostrain = 0.0f;
bool filterInitialized = false;

bool getSample(int32_t &value) {
  uint32_t start = millis();
  while (!adc.available()) {
    if (millis() - start > SAMPLE_TIMEOUT_MS) return false;
    delay(1);
  }
  value = adc.getReading();
  return true;
}

bool averageSamples(int sampleCount, float &mean) {
  double sum = 0.0;
  for (int i = 0; i < sampleCount; ++i) {
    int32_t raw;
    if (!getSample(raw)) return false;
    sum += raw;
  }
  mean = static_cast<float>(sum / sampleCount);
  return true;
}

bool tare() {
  Serial.println("Keep microgripper unloaded and stationary for zero calibration.");
  float baseline;
  if (!averageSamples(ZERO_SAMPLES, baseline)) return false;
  zeroOffset = baseline;
  filteredMicrostrain = 0.0f;
  filterInitialized = false;
  Serial.print("Zero ADC offset: ");
  Serial.println(zeroOffset, 2);
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(2000);
  Serial.println("ME470 NAU7802 strain gauge acquisition");
  Wire.begin(SDA_PIN, SCL_PIN);
  if (!adc.begin(Wire)) {
    Serial.println("ERROR: NAU7802 not found. Check I2C wiring and power.");
    while (true) delay(1000);
  }
  adc.setGain(NAU7802_GAIN_32);
  adc.setSampleRate(NAU7802_SPS_80);
  if (!adc.calibrateAFE()) {
    Serial.println("ERROR: NAU7802 analog front-end calibration failed.");
    while (true) delay(1000);
  }
  Serial.println("Warming up for 30 seconds...");
  delay(WARMUP_MS);
  if (!tare()) {
    Serial.println("ERROR: Initial zero calibration timed out.");
    while (true) delay(1000);
  }
  Serial.println("meanRaw,zeroOffset,unfilteredMicrostrain,filteredMicrostrain");
}

void loop() {
  if (Serial.available()) {
    char command = Serial.read();
    if (command == 'z' || command == 'Z') {
      if (!tare()) Serial.println("ERROR: zero calibration failed");
    }
  }

  float rawMean;
  if (!averageSamples(MEASUREMENT_SAMPLES, rawMean)) {
    Serial.println("ERROR: sample timeout; ignoring measurement");
    return;
  }

  const float correctedCounts = rawMean - zeroOffset;
  const float deltaV = (correctedCounts / ADC_FULL_SCALE) * (V_REF / GAIN);
  const float microstrain = (4.0f * deltaV / (GAUGE_FACTOR * V_EXCITATION)) * 1e6f;
  // Sign reflects the chosen Wheatstone bridge wiring and ADC input polarity.
  if (!filterInitialized) {
    filteredMicrostrain = microstrain;
    filterInitialized = true;
  } else {
    filteredMicrostrain = ALPHA * microstrain + (1.0f - ALPHA) * filteredMicrostrain;
  }

  Serial.print(rawMean, 2); Serial.print(',');
  Serial.print(zeroOffset, 2); Serial.print(',');
  Serial.print(microstrain, 3); Serial.print(',');
  Serial.println(filteredMicrostrain, 3);
}
