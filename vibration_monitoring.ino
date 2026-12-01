#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <math.h>
#include <MadgwickAHRS.h>
#include "ModbusServerWiFi.h"

// =====================================================
// 1. USER CONFIGURATION
// =====================================================

const char* WIFI_SSID     = "XXXXX";
const char* WIFI_PASSWORD = "XXXXX";

// Push Notification Alert Settings (ntfy.sh app)
const char* NTFY_TOPIC            = "XXXXX"; // Subscribe to this exact topic in the ntfy phone app
const float VIBRATION_THRESHOLD_G = 0.50f;                   // Trigger alert above 0.50 g RMS
const uint32_t ALERT_COOLDOWN_MS  = 60000UL;                 // Minimum 60 seconds between alerts

// MPU-6500 Pins & Address
#define MPU_ADDR       0x68
#define I2C_SDA        21
#define I2C_SCL        22

// Modbus TCP & Web Server
#define MODBUS_PORT    502
#define MODBUS_ID      1
#define MODBUS_CLIENTS 4
#define WEB_PORT       80

// Sampling
#define SAMPLE_RATE_HZ   100
#define SAMPLE_PERIOD_US 10000UL

// Sensor Scaling
#define ACCEL_SCALE 8192.0f   // +/-4g
#define GYRO_SCALE  65.5f     // +/-500 deg/s
#define GRAVITY     9.80665f

// Calibration
#define CALIBRATION_SAMPLES 500

// Vibration Filter
#define HP_CUTOFF_HZ 0.5f
#define RMS_WINDOW   100

// =====================================================
// 2. MPU-6500 REGISTERS
// =====================================================

#define REG_SMPLRT_DIV     0x19
#define REG_CONFIG         0x1A
#define REG_GYRO_CONFIG    0x1B
#define REG_ACCEL_CONFIG   0x1C
#define REG_ACCEL_CONFIG2  0x1D
#define REG_ACCEL_XOUT_H   0x3B
#define REG_PWR_MGMT_1     0x6B
#define REG_PWR_MGMT_2     0x6C
#define REG_WHO_AM_I       0x75

// =====================================================
// 3. GLOBAL OBJECTS & STATE
// =====================================================

Madgwick filter;
ModbusServerWiFi MBserver;
WebServer webServer(WEB_PORT);

bool modbusStarted = false;
bool webStarted    = false;
bool sensorReady   = false;

uint8_t whoAmI = 0;

// Gyroscope bias in degrees/second
float gyroBiasX = 0;
float gyroBiasY = 0;
float gyroBiasZ = 0;

// Sensor measurements
float ax = 0, ay = 0, az = 0;
float gx = 0, gy = 0, gz = 0;

// Attitude
float rollDeg  = 0;
float pitchDeg = 0;
float yawDeg   = 0;

// Vibration
float hpX = 0, hpY = 0, hpZ = 0;
float lpX = 0, lpY = 0, lpZ = 0;
float vibrationRMS = 0;
float rmsSum       = 0;
uint16_t rmsCount  = 0;

// Push Alert State
volatile bool triggerAlert  = false;
volatile float alertRmsVal  = 0;
uint32_t lastAlertMs        = 0;
String lastAlertStatus      = "Monitoring (No Alerts)";

// Modbus Registers
// Register 0: Roll x 100
// Register 1: Pitch x 100
// Register 2: Yaw x 100
// Register 3: Vibration RMS (g) x 100
uint16_t holdingRegisters[4] = {0, 0, 0, 0};
portMUX_TYPE registerMux = portMUX_INITIALIZER_UNLOCKED;

// Timing
uint32_t nextSampleUs         = 0;
uint32_t lastDebugMs          = 0;
uint32_t lastWiFiAttemptMs    = 0;
uint32_t lastNetworkAttemptMs = 0;

// =====================================================
// 4. WEBPAGE HTML & JAVASCRIPT (PROGMEM)
// =====================================================

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>Industrial Vibration & IMU Monitor</title>
  <style>
    :root { --bg: #0f172a; --card: #1e293b; --text: #f8fafc; --muted: #94a3b8; --accent: #38bdf8; --ok: #22c55e; --warn: #ef4444; }
    body { font-family: system-ui, -apple-system, sans-serif; background: var(--bg); color: var(--text); margin: 0; padding: 20px; }
    .container { max-width: 900px; margin: 0 auto; }
    header { display: flex; justify-content: space-between; align-items: center; border-bottom: 1px solid #334155; padding-bottom: 15px; margin-bottom: 20px; flex-wrap: wrap; gap: 10px; }
    h1 { font-size: 1.4rem; margin: 0; color: var(--accent); }
    .badge { padding: 4px 10px; border-radius: 12px; font-size: 0.8rem; font-weight: 600; background: #334155; }
    .badge.ok { background: rgba(34, 197, 94, 0.2); color: var(--ok); }
    .badge.err { background: rgba(239, 68, 68, 0.2); color: var(--warn); }
    .grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(200px, 1fr)); gap: 15px; margin-bottom: 20px; }
    .card { background: var(--card); border-radius: 10px; padding: 20px; box-shadow: 0 4px 6px rgba(0,0,0,0.3); }
    .card-title { font-size: 0.85rem; color: var(--muted); text-transform: uppercase; letter-spacing: 0.05em; margin-bottom: 8px; }
    .card-val { font-size: 2rem; font-weight: 700; font-variant-numeric: tabular-nums; }
    .unit { font-size: 1rem; color: var(--muted); font-weight: 400; margin-left: 4px; }
    .highlight { border: 1px solid var(--accent); transition: border-color 0.2s, background 0.2s; }
    .alarm { border: 2px solid var(--warn); background: rgba(239, 68, 68, 0.15); }
    .sub-grid { display: grid; grid-template-columns: repeat(3, 1fr); gap: 10px; text-align: center; margin-top: 10px; }
    .sub-val { font-size: 1.2rem; font-weight: 600; }
    .footer-bar { margin-top: 15px; padding-top: 12px; border-top: 1px solid #334155; font-size: 0.85rem; color: var(--muted); display: flex; justify-content: space-between; flex-wrap: wrap; gap: 10px; }
    button { background: #334155; color: var(--text); border: 1px solid #475569; padding: 6px 12px; border-radius: 6px; cursor: pointer; font-size: 0.8rem; }
    button:hover { background: #475569; }
  </style>
</head>
<body>
  <div class="container">
    <header>
      <h1>INDUSTRIAL IMU MONITOR</h1>
      <div>
        <span id="conn-badge" class="badge ok">LIVE</span>
        <span id="mb-badge" class="badge">Modbus: --</span>
      </div>
    </header>

    <div class="grid">
      <div id="rms-card" class="card highlight">
        <div class="card-title">Vibration RMS (Limit: <span id="thresh">--</span> g)</div>
        <div class="card-val"><span id="rms">0.0000</span><span class="unit">g</span></div>
      </div>
      <div class="card">
        <div class="card-title">Roll</div>
        <div class="card-val"><span id="roll">0.00</span><span class="unit">&deg;</span></div>
      </div>
      <div class="card">
        <div class="card-title">Pitch</div>
        <div class="card-val"><span id="pitch">0.00</span><span class="unit">&deg;</span></div>
      </div>
      <div class="card">
        <div class="card-title">Yaw</div>
        <div class="card-val"><span id="yaw">0.00</span><span class="unit">&deg;</span></div>
      </div>
    </div>

    <div class="card">
      <div class="card-title">Raw Acceleration (g)</div>
      <div class="sub-grid">
        <div><div class="card-title">X-Axis</div><div class="sub-val" id="ax">0.000</div></div>
        <div><div class="card-title">Y-Axis</div><div class="sub-val" id="ay">0.000</div></div>
        <div><div class="card-title">Z-Axis</div><div class="sub-val" id="az">0.000</div></div>
      </div>
      <div class="footer-bar">
        <span>Phone Alert Status: <strong id="alert-status" style="color:#f8fafc;">Ready</strong></span>
        <button onclick="sendTestAlert()">Send Test Alert to Phone</button>
      </div>
    </div>
  </div>

  <script>
    async function sendTestAlert() {
      document.getElementById('alert-status').textContent = 'Triggering test alert...';
      await fetch('/api/test-alert');
    }

    async function fetchTelemetry() {
      try {
        const res = await fetch('/api/data');
        if (!res.ok) throw new Error('HTTP error');
        const d = await res.json();

        document.getElementById('rms').textContent = d.rms.toFixed(4);
        document.getElementById('thresh').textContent = d.thresh.toFixed(2);
        document.getElementById('roll').textContent = d.roll.toFixed(2);
        document.getElementById('pitch').textContent = d.pitch.toFixed(2);
        document.getElementById('yaw').textContent = d.yaw.toFixed(2);
        document.getElementById('ax').textContent = d.ax.toFixed(3);
        document.getElementById('ay').textContent = d.ay.toFixed(3);
        document.getElementById('az').textContent = d.az.toFixed(3);
        document.getElementById('alert-status').textContent = d.alert;

        const rmsCard = document.getElementById('rms-card');
        if (d.rms >= d.thresh) {
          rmsCard.classList.add('alarm');
        } else {
          rmsCard.classList.remove('alarm');
        }

        const conn = document.getElementById('conn-badge');
        conn.textContent = 'LIVE';
        conn.className = 'badge ok';

        const mb = document.getElementById('mb-badge');
        mb.textContent = d.modbus ? 'Modbus: RUNNING' : 'Modbus: STOPPED';
        mb.className = d.modbus ? 'badge ok' : 'badge err';
      } catch (e) {
        const conn = document.getElementById('conn-badge');
        conn.textContent = 'OFFLINE';
        conn.className = 'badge err';
      }
    }

    setInterval(fetchTelemetry, 200);
    fetchTelemetry();
  </script>
</body>
</html>
)rawliteral";

// =====================================================
// 5. BACKGROUND PUSH NOTIFICATION TASK (CORE 0)
// =====================================================

void notificationTask(void* parameter) {
  for (;;) {
    if (triggerAlert) {
      float rmsToSend = alertRmsVal;
      triggerAlert = false;

      if (WiFi.status() == WL_CONNECTED) {
        lastAlertStatus = "Sending notification...";
        Serial.println("\n[Alert] Sending push notification to phone...");

        String url = "https://ntfy.sh/" + String(NTFY_TOPIC);

        String message = "High Vibration Detected!\n";
        message += "Vibration RMS: " + String(rmsToSend, 4) + " g (Limit: " + String(VIBRATION_THRESHOLD_G, 2) + " g)\n";
        message += "Roll: " + String(rollDeg, 1) + " deg | Pitch: " + String(pitchDeg, 1) + " deg | Yaw: " + String(yawDeg, 1) + " deg";

        WiFiClientSecure client;
        client.setInsecure();

        HTTPClient http;
        http.begin(client, url);
        http.addHeader("Title", "ALARM: Machine Vibration Threshold Exceeded");
        http.addHeader("Priority", "urgent");
        http.addHeader("Tags", "warning,rotating_light");

        int httpCode = http.POST(message);

        if (httpCode == 200) {
          lastAlertStatus = "Alert Sent (" + String(rmsToSend, 3) + " g)";
          Serial.println("[Alert] Notification sent successfully!");
        } else {
          lastAlertStatus = "Failed (HTTP " + String(httpCode) + ")";
          Serial.print("[Alert] Failed, HTTP code: ");
          Serial.println(httpCode);
        }
        http.end();
      } else {
        lastAlertStatus = "Failed (No WiFi)";
      }
    }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// =====================================================
// 6. I2C LOW-LEVEL FUNCTIONS
// =====================================================

bool readRegisters(uint8_t reg, uint8_t* data, uint8_t len) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;

  uint8_t received = Wire.requestFrom((uint8_t)MPU_ADDR, len);
  if (received != len) {
    while (Wire.available()) Wire.read();
    return false;
  }

  for (uint8_t i = 0; i < len; i++) {
    data[i] = Wire.read();
  }
  return true;
}

bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readRegister(uint8_t reg, uint8_t &value) {
  return readRegisters(reg, &value, 1);
}

// =====================================================
// 7. MPU-6500 INITIALIZATION & SENSOR READING
// =====================================================

bool initializeMPU6500() {
  Serial.println("\nInitializing MPU-6500...");

  if (!readRegister(REG_WHO_AM_I, whoAmI)) {
    Serial.println("WHO_AM_I read failed!");
    return false;
  }

  Serial.print("WHO_AM_I: 0x");
  Serial.println(whoAmI, HEX);

  if (whoAmI != 0x70) {
    Serial.println("Incorrect sensor identity!");
    return false;
  }

  if (!writeRegister(REG_PWR_MGMT_1, 0x80)) return false;
  delay(100);
  if (!writeRegister(REG_PWR_MGMT_1, 0x01)) return false;
  if (!writeRegister(REG_PWR_MGMT_2, 0x00)) return false;
  delay(100);

  if (!writeRegister(REG_SMPLRT_DIV, 0x09)) return false;
  if (!writeRegister(REG_CONFIG, 0x03)) return false;
  if (!writeRegister(REG_GYRO_CONFIG, 0x08)) return false;
  if (!writeRegister(REG_ACCEL_CONFIG, 0x08)) return false;
  if (!writeRegister(REG_ACCEL_CONFIG2, 0x03)) return false;
  delay(100);

  Serial.println("MPU-6500 initialized successfully!");
  return true;
}

bool readMPU6500() {
  uint8_t data[14];
  if (!readRegisters(REG_ACCEL_XOUT_H, data, 14)) return false;

  int16_t rawAX = (int16_t)((data[0] << 8) | data[1]);
  int16_t rawAY = (int16_t)((data[2] << 8) | data[3]);
  int16_t rawAZ = (int16_t)((data[4] << 8) | data[5]);

  int16_t rawGX = (int16_t)((data[8] << 8) | data[9]);
  int16_t rawGY = (int16_t)((data[10] << 8) | data[11]);
  int16_t rawGZ = (int16_t)((data[12] << 8) | data[13]);

  ax = (float)rawAX / ACCEL_SCALE;
  ay = (float)rawAY / ACCEL_SCALE;
  az = (float)rawAZ / ACCEL_SCALE;

  gx = (float)rawGX / GYRO_SCALE;
  gy = (float)rawGY / GYRO_SCALE;
  gz = (float)rawGZ / GYRO_SCALE;

  return true;
}

bool calibrateGyroscope() {
  Serial.println("\nGYROSCOPE CALIBRATION");
  Serial.println("Keep the sensor completely stationary!");

  double sumX = 0, sumY = 0, sumZ = 0;
  uint16_t validSamples = 0;

  for (uint16_t i = 0; i < CALIBRATION_SAMPLES; i++) {
    if (readMPU6500()) {
      sumX += gx;
      sumY += gy;
      sumZ += gz;
      validSamples++;
    }
    delay(10);
    if ((i + 1) % 100 == 0) {
      Serial.print("Calibration: ");
      Serial.print(i + 1);
      Serial.println("/500");
    }
  }

  if (validSamples < 450) {
    Serial.println("Calibration failed: insufficient samples");
    return false;
  }

  gyroBiasX = sumX / validSamples;
  gyroBiasY = sumY / validSamples;
  gyroBiasZ = sumZ / validSamples;

  Serial.println("Calibration complete!");
  return true;
}

// =====================================================
// 8. VIBRATION RMS & THRESHOLD EVALUATION
// =====================================================

void calculateVibration() {
  const float dt = 1.0f / SAMPLE_RATE_HZ;
  const float tau = 1.0f / (2.0f * PI * HP_CUTOFF_HZ);
  const float alpha = dt / (tau + dt);

  static bool initialized = false;

  if (!initialized) {
    lpX = ax; lpY = ay; lpZ = az;
    hpX = 0;  hpY = 0;  hpZ = 0;
    initialized = true;
  } else {
    lpX += alpha * (ax - lpX);
    lpY += alpha * (ay - lpY);
    lpZ += alpha * (az - lpZ);

    hpX = ax - lpX;
    hpY = ay - lpY;
    hpZ = az - lpZ;
  }

  float dynamicMagnitudeSquared = hpX * hpX + hpY * hpY + hpZ * hpZ;
  rmsSum += dynamicMagnitudeSquared;
  rmsCount++;

  if (rmsCount >= RMS_WINDOW) {
    vibrationRMS = sqrtf(rmsSum / rmsCount);
    rmsSum = 0;
    rmsCount = 0;

    // Trigger phone alert if threshold is exceeded (with cooldown)
    if (vibrationRMS >= VIBRATION_THRESHOLD_G) {
      uint32_t now = millis();
      if (lastAlertMs == 0 || (now - lastAlertMs >= ALERT_COOLDOWN_MS)) {
        lastAlertMs = now;
        alertRmsVal = vibrationRMS;
        triggerAlert = true;
      }
    }
  }
}

// =====================================================
// 9. MODBUS TCP & WEB SERVER HANDLERS
// =====================================================

int16_t scaledSignedValue(float value) {
  float scaled = value * 100.0f;
  if (scaled > 32767.0f) scaled = 32767.0f;
  if (scaled < -32768.0f) scaled = -32768.0f;
  return (int16_t)lroundf(scaled);
}

void updateModbusRegisters() {
  uint16_t newRegisters[4];
  newRegisters[0] = (uint16_t)scaledSignedValue(rollDeg);
  newRegisters[1] = (uint16_t)scaledSignedValue(pitchDeg);
  newRegisters[2] = (uint16_t)scaledSignedValue(yawDeg);
  newRegisters[3] = (uint16_t)scaledSignedValue(vibrationRMS);

  portENTER_CRITICAL(&registerMux);
  for (uint8_t i = 0; i < 4; i++) {
    holdingRegisters[i] = newRegisters[i];
  }
  portEXIT_CRITICAL(&registerMux);
}

ModbusMessage FC03(ModbusMessage request) {
  uint16_t address = 0;
  uint16_t words = 0;
  ModbusMessage response;

  request.get(2, address);
  request.get(4, words);

  if (words == 0 || address >= 4 || (address + words) > 4) {
    response.setError(request.getServerID(), request.getFunctionCode(), ILLEGAL_DATA_ADDRESS);
    return response;
  }

  uint16_t snapshot[4];
  portENTER_CRITICAL(&registerMux);
  for (uint8_t i = 0; i < 4; i++) {
    snapshot[i] = holdingRegisters[i];
  }
  portEXIT_CRITICAL(&registerMux);

  response.add(request.getServerID(), request.getFunctionCode(), (uint8_t)(words * 2));
  for (uint16_t i = 0; i < words; i++) {
    response.add(snapshot[address + i]);
  }
  return response;
}

void handleRoot() {
  webServer.send_P(200, "text/html", INDEX_HTML);
}

void handleTestAlert() {
  alertRmsVal = vibrationRMS;
  triggerAlert = true;
  webServer.send(200, "text/plain", "OK");
}

void handleApiData() {
  char json[350];
  snprintf(json, sizeof(json),
    "{\"roll\":%.2f,\"pitch\":%.2f,\"yaw\":%.2f,\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,\"rms\":%.4f,\"thresh\":%.2f,\"modbus\":%s,\"alert\":\"%s\"}",
    rollDeg, pitchDeg, yawDeg, ax, ay, az, vibrationRMS, VIBRATION_THRESHOLD_G,
    modbusStarted ? "true" : "false", lastAlertStatus.c_str()
  );
  webServer.send(200, "application/json", json);
}

// =====================================================
// 10. WIFI, MODBUS & WEB SERVER MANAGEMENT
// =====================================================

void startWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  Serial.println("\nConnecting to WiFi...");
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  lastWiFiAttemptMs = millis();
}

void manageNetwork() {
  uint32_t now = millis();

  if (WiFi.status() != WL_CONNECTED) {
    if (modbusStarted) {
      MBserver.stop();
      modbusStarted = false;
    }
    if (webStarted) {
      webServer.stop();
      webStarted = false;
    }

    if (now - lastWiFiAttemptMs >= 10000) {
      Serial.println("Reconnecting WiFi...");
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
      lastWiFiAttemptMs = now;
    }
    return;
  }

  if ((!modbusStarted || !webStarted) && now - lastNetworkAttemptMs >= 1000) {
    lastNetworkAttemptMs = now;

    if (!webStarted) {
      webServer.on("/", HTTP_GET, handleRoot);
      webServer.on("/api/data", HTTP_GET, handleApiData);
      webServer.on("/api/test-alert", HTTP_GET, handleTestAlert);
      webServer.begin();
      webStarted = true;
      Serial.print("Web Dashboard live at: http://");
      Serial.println(WiFi.localIP());
    }

    if (!modbusStarted) {
      if (MBserver.start(MODBUS_PORT, MODBUS_CLIENTS, 10000)) {
        modbusStarted = true;
        Serial.println("Modbus TCP server started on Port 502 (ID: 1)");
      }
    }
  }

  if (webStarted) {
    webServer.handleClient();
  }
}

void processSensor() {
  if (!readMPU6500()) {
    Serial.println("MPU-6500 I2C read error!");
    return;
  }

  gx -= gyroBiasX;
  gy -= gyroBiasY;
  gz -= gyroBiasZ;

  filter.updateIMU(gx, gy, gz, ax, ay, az);

  rollDeg  = filter.getRoll();
  pitchDeg = filter.getPitch();
  yawDeg   = filter.getYaw();

  if (yawDeg > 180.0f)  yawDeg -= 360.0f;
  if (yawDeg < -180.0f) yawDeg += 360.0f;

  calculateVibration();
  updateModbusRegisters();
}

void printDiagnostics() {
  uint32_t now = millis();
  if (now - lastDebugMs < 1000) return;
  lastDebugMs = now;

  Serial.println("\n========== INDUSTRIAL IMU ==========");
  Serial.print("Roll: "); Serial.print(rollDeg, 2);
  Serial.print(" deg | Pitch: "); Serial.print(pitchDeg, 2);
  Serial.print(" deg | Yaw: "); Serial.print(yawDeg, 2);
  Serial.println(" deg");

  Serial.print("Vibration RMS: "); Serial.print(vibrationRMS, 4);
  Serial.print(" g (Threshold: "); Serial.print(VIBRATION_THRESHOLD_G, 2);
  Serial.println(" g)");

  Serial.print("Alert Status: "); Serial.println(lastAlertStatus);
  Serial.println("====================================");
}

// =====================================================
// 11. SETUP & MAIN LOOP
// =====================================================

void setup() {
  Serial.begin(115200);
  delay(1500);

  Serial.println("\n==================================");
  Serial.println("INDUSTRIAL VIBRATION MONITOR");
  Serial.println("ESP32-WROOM-32 + MPU-6500");
  Serial.println("==================================");

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);

  sensorReady = initializeMPU6500();
  if (!sensorReady) {
    Serial.println("FATAL: MPU-6500 initialization failed!");
    while (true) delay(1000);
  }

  if (!calibrateGyroscope()) {
    Serial.println("FATAL: Gyroscope calibration failed!");
    while (true) delay(1000);
  }

  filter.begin(SAMPLE_RATE_HZ);
  MBserver.registerWorker(MODBUS_ID, READ_HOLD_REGISTER, &FC03);

  // Start background task on Core 0 for non-blocking HTTPS alerts
  xTaskCreatePinnedToCore(
    notificationTask, // Function
    "NotifyTask",     // Name
    8192,             // Stack size (8KB for SSL)
    NULL,             // Parameters
    1,                // Priority
    NULL,             // Handle
    0                 // Core 0
  );

  startWiFi();
  nextSampleUs = micros();
  Serial.println("\nMonitoring started.");
}

void loop() {
  manageNetwork();

  uint32_t nowUs = micros();

  if ((int32_t)(nowUs - nextSampleUs) >= 0) {
    nextSampleUs += SAMPLE_PERIOD_US;

    if ((int32_t)(nowUs - nextSampleUs) > (int32_t)(5 * SAMPLE_PERIOD_US)) {
      nextSampleUs = nowUs + SAMPLE_PERIOD_US;
    }

    processSensor();
  }

  printDiagnostics();
  delay(1);
}