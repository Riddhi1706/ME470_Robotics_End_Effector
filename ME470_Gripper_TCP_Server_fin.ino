/*
  ME470 - Microgripper TCP Server
   Commands from a computer on the same reachable network (TCP port 5000):
    OPEN\n   : ramp command from 0 V to MAX_PZT_VOLTAGE
    CLOSE\n  : ramp command back to 0 V
    STATUS\n : report current software state

  Responses:
    READY, ACK:OPEN, OPENED, ACK:CLOSE, CLOSED, STATE:..., ERR:..., FAULT:...

  Integration with me470_piezo_tcp_at_p3_verified.py:
   - Client retains one connection for both OPEN and CLOSE.
   - OPEN can remain active for up to 10 seconds; disconnect commands CLOSE.
   - CLOSE always returns ACK:CLOSE and CLOSED (including when already IDLE).
   - OPENED / CLOSED report command completion, not measured jaw motion.

*/

#include <Wire.h>
#include <WiFi.h>
#include <Adafruit_MCP4728.h>

// ---- Configure credentials locally; do not commit real passwords ----
// Basic WiFi.begin(ssid, password) does not configure enterprise WPA2 authentication.
const char* WIFI_SSID = "IllinoisNet_Guest";

const uint16_t TCP_PORT = 5000;

// XIAO ESP32-S3: D4 = GPIO5 = SDA; D5 = GPIO6 = SCL
const int SDA_PIN = 5;
const int SCL_PIN = 6;

Adafruit_MCP4728 dac;
WiFiServer server(TCP_PORT);
WiFiClient client;
String commandBuffer;

// ---- Existing amplifier assumptions / calibration ----
const float DAC_VDD = 5.0f;            // MCP4728 VDD (measure actual VDD)
const float PDU_SUPPLY = 5.0f;         // PDu100B Vs  
const float PDU_RANGE = 90.0f;         // PDu100B  
const float PDU_GAIN = 27.5f;
const float MAX_PZT_VOLTAGE = 73.5f;   // During testing, we found that 73.5 commands a 75V physically 

// Original ramp: 1 V of PZT command every 20 ms (about 1.5 s per ramp)
const float STEP_V = 1.0f;
const unsigned long STEP_DELAY_MS = 20;
const unsigned long MAX_HOLD_MS = 10000;  // Safety timeout: auto-close after 10 s OPEN

// Software states (not a measured gripper position)
enum GripperState { IDLE, OPENING, OPEN, CLOSING, FAULT };
GripperState state = IDLE;
float commandedVoltage = 0.0f; // Last PZT voltage command accepted by DAC
unsigned long lastStepTime = 0;
unsigned long openStartTime = 0;
bool hadClient = false;

// Convert desired PZT command voltage to control voltage for PDu100B:
// Vpzt = PDU_GAIN*(Vdac - PDU_SUPPLY/2) + PDU_RANGE/2
float pztToDACVoltage(float vPzt) {
  return PDU_SUPPLY / 2.0f + (vPzt - PDU_RANGE / 2.0f) / PDU_GAIN;
}

// Write a bounded voltage command to MCP4728 channel A.
// Return false if the DAC declines the I2C write.
bool setPZTVoltage(float vPzt) {
  vPzt = constrain(vPzt, 0.0f, MAX_PZT_VOLTAGE);
  float vDac = pztToDACVoltage(vPzt);
  if (vDac < 0.0f || vDac > DAC_VDD) return false;

  uint16_t code = (uint16_t)roundf((vDac / DAC_VDD) * 4095.0f);
  bool ok = dac.setChannelValue(MCP4728_CHANNEL_A, code,
                                MCP4728_VREF_VDD, MCP4728_GAIN_1X,
                                MCP4728_PD_MODE_NORMAL);
  if (ok) commandedVoltage = vPzt;
  return ok;
}

void report(const String &message) {
  Serial.println(message);
  if (client && client.connected()) client.println(message);
}

String stateName() {
  switch (state) {
    case IDLE: return "IDLE";
    case OPENING: return "OPENING";
    case OPEN: return "OPEN";
    case CLOSING: return "CLOSING";
    case FAULT: return "FAULT";
  }
  return "UNKNOWN";
}

void processCommand(String cmd) {
  cmd.trim();
  cmd.toUpperCase();

  if (cmd == "STATUS") {
    report("STATE:" + stateName());
  } else if (cmd == "OPEN") {
    // Only allow OPEN when the previous downward ramp completed.
    if (state != IDLE) {
      report("ERR:BUSY");
      return;
    }
    state = OPENING;
    lastStepTime = millis();
    report("ACK:OPEN");
  } else if (cmd == "CLOSE") {
    // Allow CLOSE during OPENING, OPEN, or CLOSING.
    if (state == FAULT) {
      report("ERR:FAULT");
    } else if (state == IDLE) {
      // Idempotent CLOSE: always acknowledge, even if already at 0 V.
      report("ACK:CLOSE");
      report("CLOSED");
    } else {
      state = CLOSING;
      lastStepTime = millis();
      report("ACK:CLOSE");
    }
  } else {
    report("ERR:UNKNOWN_COMMAND");
  }
}

void updateGripper() {
  unsigned long now = millis();
  if (state == OPEN && now - openStartTime >= MAX_HOLD_MS) {
    report("TIMEOUT:AUTO_CLOSE");
    state = CLOSING;
  }

  if (state != OPENING && state != CLOSING) return;
  if (now - lastStepTime < STEP_DELAY_MS) return;
  lastStepTime = now;

  if (state == OPENING) {
    float next = min(commandedVoltage + STEP_V, MAX_PZT_VOLTAGE);
    if (!setPZTVoltage(next)) {
      // Best-effort immediate command to zero; independent HV shutdown needed.
      report("FAULT:DAC_WRITE");
      setPZTVoltage(0.0f);
      state = FAULT;
      return;
    }
    if (next >= MAX_PZT_VOLTAGE) {
      state = OPEN;
      openStartTime = millis();
      report("OPENED");
    }
  } else {
    float next = max(commandedVoltage - STEP_V, 0.0f);
    if (!setPZTVoltage(next)) {
      report("FAULT:DAC_WRITE");
      setPZTVoltage(0.0f);
      state = FAULT;
      return;
    }
    if (next <= 0.0f) {
      state = IDLE;
      report("CLOSED");
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("ME470 TCP Gripper Server");

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  Wire.setTimeOut(100);
  if (!dac.begin(0x60, &Wire)) {
    Serial.println("FAULT: MCP4728 not detected");
    while (true) delay(100);
  }
  if (!setPZTVoltage(0.0f)) {
    Serial.println("FAULT: Could not command initial 0 V");
    while (true) delay(100);
  }

  // The device remains idle if Wi-Fi isn't available; it does NOT open.
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID);
  Serial.print("Connecting to Wi-Fi");
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 15000) {
    delay(500);
    Serial.print(".");
  }
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("\nFAULT: Wi-Fi failed (power cycle or reset to retry)");
    while (true) delay(100);
  }

  Serial.print("\nESP32 IP address: ");
  Serial.println(WiFi.localIP());
  server.begin();
  Serial.print("Listening on TCP port ");
  Serial.println(TCP_PORT);
  Serial.println("STATE:IDLE");
}

void loop() {
  // Detect loss of the previously connected client.
  if (hadClient && (!client || !client.connected())) {
    hadClient = false;
    client.stop();
    commandBuffer = "";
    if (state == OPEN || state == OPENING) {
      state = CLOSING;
      lastStepTime = millis();
      Serial.println("Client disconnected: commanding CLOSE");
    }
  }

  // Accept a new connection only when current client is absent.
  if (!hadClient) {
    WiFiClient incoming = server.available();
    if (incoming) {
      client = incoming;
      hadClient = true;
      commandBuffer = "";
      report("READY");
    }
  }

  if (hadClient && client.connected()) {
    // Read newline-terminated commands (OPEN\n, CLOSE\n, STATUS\n).
    while (client.available()) {
      char c = (char)client.read();
      if (c == '\n') {
        processCommand(commandBuffer);
        commandBuffer = "";
      } else if (c != '\r') {
        if (commandBuffer.length() < 32) {
          commandBuffer += c;
        } else {
          commandBuffer = "";
          report("ERR:COMMAND_TOO_LONG");
        }
      }
    }
  }

  // Keep updating the ramp independently from incoming commands.
  updateGripper();
  delay(1);
}
