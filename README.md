# Industrial Vibration & Attitude Monitor (ESP32 + MPU-6500)

An industrial-grade real-time vibration and orientation monitoring system built on the **ESP32-WROOM-32** and **MPU-6500** 6-axis IMU. It samples acceleration and gyroscope data at **100 Hz**, computes sensor fusion orientation via a **Madgwick AHRS filter**, isolates dynamic vibration using a **first-order digital high-pass filter ($0.5\text{ Hz}$ cutoff)** to calculate **1-second RMS vibration ($g$)**, and exposes telemetry over:

1. **Live Web Dashboard** (Auto-updating AJAX UI hosted directly on the ESP32)
2. **Modbus TCP Server** (Port `502`, Function Code `03` for PLC/SCADA integration)
3. **Instant Mobile Push Notifications** (via `ntfy.sh` running asynchronously on Core 0)

---

## Live Dashboard & Threshold Alarm

When vibration remains below the configured limit (`0.50 g`), the dashboard displays real-time Roll, Pitch, Yaw, 3-axis acceleration, and RMS vibration in normal state. Once vibration crosses `0.50 g` (e.g., `1.6886 g`), the RMS card highlights in red and dispatches an instant push notification to the paired mobile device.

| Normal Operation (`0.0025 g` RMS) | Threshold Exceeded Alarm (`1.6886 g` RMS) |
| :---: | :---: |
| ![Normal Web Dashboard](docs/web_data_logging.png) | ![Alarm Web Dashboard](docs/web_alert_logging.png) |

---

## Hardware Prototype & Wiring

The prototype integrates an **ESP32-WROOM-32** DevKit and an **MPU-6500** (GY-9250/6500 breakout, `WHO_AM_I: 0x70`) mounted onto a single custom perfboard for rigid mechanical coupling during vibration measurements.

| Top View (ESP32 + MPU-6500 Module) | Bottom View (Perfboard Point-to-Point Wiring) |
| :---: | :---: |
| ![Hardware Front](docs/esp32_mpu6500_front.jpeg) | ![Hardware Back](docs/esp32_mpu6500_back.jpeg) |

### Pinout Connections (I2C @ 400 kHz)

| MPU-6500 Pin | ESP32 Pin | Function |
| :--- | :--- | :--- |
| **VCC** | `3.3V` | Regulated 3.3V Power Supply |
| **GND** | `GND` | Common Ground |
| **SDA** | `GPIO 21` | I2C Serial Data |
| **SCL** | `GPIO 22` | I2C Serial Clock |
| **AD0** | `GND` | Sets I2C Slave Address to `0x68` |

---

## Software Setup & Flashing Procedure

### 1. Arduino IDE & Board Setup
1. Open **Arduino IDE** (v2.3.x recommended).
2. Add the ESP32 Board Manager URL under **File > Preferences**:
   ```text
   [https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json](https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json)
   ```
3. Install **esp32** by Espressif Systems via **Tools > Board > Boards Manager**.
4. Select **Tools > Board > ESP32 Arduino > ESP32 Dev Module**.

### 2. Required Libraries
Install these libraries via **Sketch > Include Library > Manage Libraries**:
* **`Madgwick`** by Arduino (100 Hz AHRS attitude estimation)
* **`eModbus`** by Michael Harwerth / eModbus team (`ModbusServerWiFi.h`)

### 3. Configure Credentials (`Section 1`)
Open `firmware/vibration_monitoring/vibration_monitoring.ino` and update your Wi-Fi credentials, `ntfy` topic, and vibration threshold:

![Firmware Configuration](docs/code.png)

```cpp
const char* WIFI_SSID     = "YOUR_WIFI_SSID";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";

// Push Notification Alert Settings (ntfy.sh app)
const char* NTFY_TOPIC            = "your_unique_ntfy_topic";
const float VIBRATION_THRESHOLD_G = 0.50f;   // Trigger alert above 0.50 g RMS
const uint32_t ALERT_COOLDOWN_MS  = 60000UL; // Minimum 60 seconds between alerts
```

---

## Boot Sequence & Serial Diagnostics

Open the Serial Monitor at **`115200` baud** after flashing to observe the three-stage startup sequence:

1. **Sensor Verification:** Confirms I2C communication and reads `WHO_AM_I: 0x70`.
2. **Stationary Gyroscope Calibration:** Collects `500` samples over 5 seconds to compute and subtract zero-rate gyroscope bias. Keep the board completely still during this phase.
3. **Continuous 1 Hz Telemetry:** Prints Roll, Pitch, Yaw, Vibration RMS, Alert Status, and the local Web Dashboard IP address (`http://<ESP32-IP>`).

| Boot & Sensor Detection (`0x70`) | 500-Sample Gyro Calibration | Continuous Serial Telemetry |
| :---: | :---: | :---: |
| ![Boot Output](docs/reset_output.png) | ![Calibration Output](docs/first.png) | ![Serial Logging](docs/continous_serial_data_logging.png) |

---

## Setting Up Mobile Push Alerts (`ntfy.sh`)

This project uses **[ntfy.sh](https://ntfy.sh/)** to deliver free, real-time push alerts to Android and iOS devices without third-party WhatsApp gateways, SIM cards, or API keys.

1. **Install the App:** Download **ntfy** from the [Google Play Store](https://play.google.com/store/apps/details?id=io.heckel.ntfy) or [Apple App Store](https://apps.apple.com/us/app/ntfy/id1625396347).
2. **Subscribe to Your Topic:**
   * Open the app and tap **`+`**.
   * Type the exact topic string configured in `NTFY_TOPIC` (use a unique, hard-to-guess topic name).
3. **Verify Delivery:**
   * Open the ESP32 Web Dashboard in your browser and click **"Send Test Alert to Phone"**, or subject the sensor to vibration above `0.50 g`.
   * A FreeRTOS background task pinned to **Core 0** executes the HTTPS POST request asynchronously so the **Core 1** 100 Hz sensor loop never drops a sample.

---

## Modbus TCP Register Map (PLC / SCADA)

* **Endpoint:** Port `502` | Server ID `1` | Function Code `03` (Read Holding Registers)
* **Data Format:** Signed 16-bit integers (`int16_t`) scaled by **`× 100`** (divide by `100.0` at the Modbus master).

| Register Offset | Parameter | Unit | Scaling |
| :--- | :--- | :--- | :--- |
| **`0`** | Roll | Degrees (`°`) | `value × 100` |
| **`1`** | Pitch | Degrees (`°`) | `value × 100` |
| **`2`** | Yaw | Degrees (`°`) | `value × 100` |
| **`3`** | Vibration RMS | Acceleration (`g`) | `value × 100` |
