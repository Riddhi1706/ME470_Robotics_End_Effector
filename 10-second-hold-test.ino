#include <Wire.h>
#include <Adafruit_MCP4728.h>

Adafruit_MCP4728 dac;


// ============================================================
// XIAO ESP32-S3 I2C pins
// ============================================================

const int SDA_PIN = 5;   // D4
const int SCL_PIN = 6;   // D5


// ============================================================
// Hardware configuration
// ============================================================

// MCP4728 is NOW powered from the shared 5 V rail
const float DAC_VDD = 5.00;

// PDu100B supply voltage
const float PDU_SUPPLY = 5.0;

// PDu100B configured for 90 V output range
const float PDU_RANGE = 90.0;

// Unipolar input -> unipolar output gain
const float PDU_GAIN = 27.5;

// PZT maximum allowable command
const float MAX_PZT_VOLTAGE = 75.0;


// ============================================================
// Convert desired PZT voltage -> required DAC voltage
//
// PDu100B:
//
// Vpzt = 27.5*(Vup - Vs/2) + VHV/2
//
// Rearranged:
//
// Vup = Vs/2 + (Vpzt - VHV/2)/27.5
// ============================================================

float pztToDACVoltage(float Vpzt)
{
  Vpzt = constrain(Vpzt, 0.0f, MAX_PZT_VOLTAGE);

  float Vdac =
      (PDU_SUPPLY / 2.0f)
      + (Vpzt - PDU_RANGE / 2.0f) / PDU_GAIN;

  return Vdac;
}


// ============================================================
// Convert DAC voltage -> 12-bit MCP4728 code
// ============================================================

uint16_t voltageToDACCode(float Vdac)
{
  Vdac = constrain(Vdac, 0.0f, DAC_VDD);

  return (uint16_t)round(
      (Vdac / DAC_VDD) * 4095.0f
  );
}


// ============================================================
// Command desired PZT voltage
// ============================================================

void setPZTVoltage(float Vpzt)
{
  Vpzt = constrain(Vpzt, 0.0f, MAX_PZT_VOLTAGE);

  float Vdac = pztToDACVoltage(Vpzt);

  // Safety check
  if (Vdac > DAC_VDD) {
    Serial.println("ERROR: Required DAC voltage exceeds DAC supply.");
    return;
  }

  if (Vdac < 0.0f) {
    Serial.println("ERROR: Required DAC voltage is negative.");
    return;
  }

  uint16_t dacCode = voltageToDACCode(Vdac);

  // Write to MCP4728 Channel A
  dac.setChannelValue(
      MCP4728_CHANNEL_A,
      dacCode,
      MCP4728_VREF_VDD,
      MCP4728_GAIN_1X,
      MCP4728_PD_MODE_NORMAL
  );

  Serial.print("PZT command: ");
  Serial.print(Vpzt, 1);

  Serial.print(" V   |   DAC: ");
  Serial.print(Vdac, 3);

  Serial.print(" V   |   DAC code: ");
  Serial.println(dacCode);
}


// ============================================================
// Smooth voltage ramp
// ============================================================

void rampPZT(float startV, float endV)
{
  const float STEP_V = 1.0f;      // 1 V PZT step
  const int STEP_DELAY_MS = 20;   // 20 ms between steps

  if (endV > startV) {

    for (float v = startV; v < endV; v += STEP_V) {
      setPZTVoltage(v);
      delay(STEP_DELAY_MS);
    }

  } else {

    for (float v = startV; v > endV; v -= STEP_V) {
      setPZTVoltage(v);
      delay(STEP_DELAY_MS);
    }
  }

  setPZTVoltage(endV);
}


// ============================================================
// SETUP
// Runs once every time ESP32 powers up or RESET is pressed
// ============================================================

void setup()
{
  Serial.begin(115200);

  // Wait briefly for Serial Monitor to reconnect after RESET
  unsigned long serialStart = millis();

  while (!Serial && (millis() - serialStart < 5000)) {
    delay(10);
  }

  delay(500);

  Serial.println();
  Serial.println("======================================");
  Serial.println("ESP32 RESET / STARTUP DETECTED");
  Serial.println("PZT 75 V OPEN-LOOP TEST");
  Serial.println("======================================");


  // ----------------------------------------------------------
  // Start I2C
  // ----------------------------------------------------------

  Wire.begin(SDA_PIN, SCL_PIN);


  // ----------------------------------------------------------
  // Initialize MCP4728
  // ----------------------------------------------------------

  if (!dac.begin(0x60, &Wire)) {

    Serial.println();
    Serial.println("STATUS: ERROR");
    Serial.println("MCP4728 NOT DETECTED");

    while (1) {
      delay(100);
    }
  }

  Serial.println();
  Serial.println("MCP4728 detected successfully.");


  // ==========================================================
  // IDLE
  // ==========================================================

  Serial.println();
  Serial.println("--------------------------------------");
  Serial.println("STATUS: IDLE");
  Serial.println("Setting PZT to approximately 0 V.");
  Serial.println("--------------------------------------");

  setPZTVoltage(0.0);


  // ==========================================================
  // WAIT BEFORE ACTUATION
  // ==========================================================

  Serial.println();
  Serial.println("Waiting 5 seconds before actuation...");

  for (int i = 5; i > 0; i--) {
    Serial.print("Starting in ");
    Serial.print(i);
    Serial.println(" s");

    delay(1000);
  }


  // ==========================================================
  // RAMP TO 75 V
  // ==========================================================

  Serial.println();
  Serial.println("--------------------------------------");
  Serial.println("STATUS: RAMPING UP");
  Serial.println("0 V -> 75 V");
  Serial.println("--------------------------------------");

  rampPZT(0.0, 75.0);


  // ==========================================================
  // HOLD 75 V FOR 10 SECONDS
  // ==========================================================

  Serial.println();
  Serial.println("======================================");
  Serial.println("STATUS: RUNNING");
  Serial.println("PZT IS AT APPROXIMATELY 75 V");
  Serial.println("Holding for 10 seconds");
  Serial.println("======================================");

  for (int secondsRemaining = 10;
       secondsRemaining > 0;
       secondsRemaining--)
  {
    Serial.print("Holding at 75 V | Time remaining: ");
    Serial.print(secondsRemaining);
    Serial.println(" s");

    delay(1000);
  }


  // ==========================================================
  // RAMP BACK TO ZERO
  // ==========================================================

  Serial.println();
  Serial.println("--------------------------------------");
  Serial.println("STATUS: RAMPING DOWN");
  Serial.println("75 V -> 0 V");
  Serial.println("--------------------------------------");

  rampPZT(75.0, 0.0);


  // ==========================================================
  // STOPPED
  // ==========================================================

  Serial.println();
  Serial.println("======================================");
  Serial.println("STATUS: STOPPED");
  Serial.println("TEST COMPLETE");
  Serial.println("PZT command = approximately 0 V");
  Serial.println("Press RESET to run again.");
  Serial.println("======================================");
}


// ============================================================
// LOOP
// ============================================================

void loop()
{
  // Intentionally empty.
  // Test runs once per power-up/reset.
}
