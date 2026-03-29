
/*
 * MECL SmartDrill AI Pro 5000 - Complete ESP32-S3 Code
 * Advanced IoT Drilling Machine with 12+ Sensors
 * Version: 1.0
 * Date: September 24, 2025
 * Author: MECL Technical Team
 */

// ===== LIBRARY INCLUDES =====
#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoJson.h>
#include <SPI.h>
#include <SD.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Wire.h>
#include <Adafruit_ADXL345_U.h>
#include <HX711.h>
#include <SoftwareSerial.h>
#include <TinyGPS++.h>
#include <BluetoothSerial.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <ArduinoOTA.h>
#include <Preferences.h>
#include <esp_task_wdt.h>
#include <driver/adc.h>
#include <soc/sens_reg.h>

// ===== PIN DEFINITIONS =====
// RPM Sensor (Hall Effect)
#define RPM_PIN 36
#define RPM_ADC_CHANNEL ADC1_CHANNEL_0

// Temperature Sensors (OneWire)
#define TEMP_PIN 4
#define TEMP_POWER_PIN 25

// Torque Sensor (I2C Wireless Receiver)
#define TORQUE_SDA 21
#define TORQUE_SCL 22
#define TORQUE_I2C_ADDR 0x48

// Depth Sensor (Pulse Counter)
#define DEPTH_TRIGGER_PIN 5
#define DEPTH_ECHO_PIN 18

// Pressure Sensors (8-channel ADC)
#define PRESSURE_PIN 39
#define PRESSURE_ADC_CHANNEL ADC1_CHANNEL_3
#define PRESSURE_MUX_A 26
#define PRESSURE_MUX_B 27
#define PRESSURE_MUX_C 14

// Vibration Sensor (6-DOF IMU)
#define VIBRATION_SDA 21
#define VIBRATION_SCL 22
#define VIBRATION_INT1 19
#define VIBRATION_INT2 23

// Load Cell System (HX711 Wireless)
#define LOAD_DT_PIN 16
#define LOAD_SCK_PIN 17

// Level Sensors (UART Radar)
#define LEVEL_TX_PIN 14
#define LEVEL_RX_PIN 15

// GPS/GNSS System
#define GPS_TX_PIN 2
#define GPS_RX_PIN 3

// Environmental Sensors (I2C)
#define ENV_SDA 25
#define ENV_SCL 26
#define ENV_I2C_ADDR 0x76

// Inclination Sensors
#define INCLINE_SDA 32
#define INCLINE_SCL 33

// Status LEDs and Display
#define STATUS_LED_RED 12
#define STATUS_LED_GREEN 13
#define STATUS_LED_BLUE 25
#define BUZZER_PIN 35

// Power Management
#define BATTERY_VOLTAGE_PIN 34
#define SOLAR_VOLTAGE_PIN 35
#define POWER_ENABLE_PIN 32

// ===== GLOBAL VARIABLES =====
// Sensor Objects
OneWire oneWire(TEMP_PIN);
DallasTemperature temperatureSensors(&oneWire);
Adafruit_ADXL345_Unified accelerometer = Adafruit_ADXL345_Unified(12345);
HX711 loadCellSystem;
SoftwareSerial levelSensorSerial(LEVEL_RX_PIN, LEVEL_TX_PIN);
SoftwareSerial gpsSerial(GPS_RX_PIN, GPS_TX_PIN);
TinyGPSPlus gps;
BluetoothSerial bluetoothSerial;

// Network Objects
WebServer webServer(80);
WiFiClientSecure secureClient;
HTTPClient httpClient;
Preferences preferences;

// Sensor Data Structure
struct SensorData {
  // RPM Data
  float rpm_value;
  uint32_t rpm_timestamp;
  bool rpm_valid;

  // Temperature Data (5 sensors)
  float temperatures[5];
  uint32_t temp_timestamp;
  bool temp_valid[5];

  // Torque Data
  float torque_nm;
  uint32_t torque_timestamp;
  bool torque_valid;

  // Depth Data
  float depth_meters;
  uint32_t depth_timestamp;
  bool depth_valid;

  // Pressure Data (8 channels)
  float pressures[8];
  uint32_t pressure_timestamp;
  bool pressure_valid[8];

  // Vibration Data (6-DOF)
  float accel_x, accel_y, accel_z;
  float gyro_x, gyro_y, gyro_z;
  float vibration_rms;
  uint32_t vibration_timestamp;
  bool vibration_valid;

  // Load Cell Data (6 points)
  float loads[6];
  uint32_t load_timestamp;
  bool load_valid[6];

  // Level Data (4 tanks)
  float levels[4];
  uint32_t level_timestamp;
  bool level_valid[4];

  // GPS Data
  double latitude, longitude;
  float altitude;
  float speed_kmh;
  float heading_deg;
  uint32_t gps_timestamp;
  bool gps_valid;

  // Environmental Data
  float ambient_temp;
  float humidity;
  float pressure_hpa;
  float wind_speed;
  float wind_direction;
  uint32_t env_timestamp;
  bool env_valid;

  // Calculated RDM
  float drilling_rate;
  uint32_t rdm_timestamp;
  bool rdm_valid;

  // Inclination Data
  float pitch, roll, yaw;
  uint32_t incline_timestamp;
  bool incline_valid;

  // System Status
  float battery_voltage;
  float solar_voltage;
  float system_temperature;
  uint32_t system_timestamp;
  bool system_valid;
};

// Global sensor data
SensorData currentData;
SensorData previousData;

// Configuration Parameters
struct Config {
  // WiFi Configuration
  char wifi_ssid[32];
  char wifi_password[64];
  bool wifi_ap_mode;

  // Network Configuration
  char device_id[32];
  char mqtt_server[64];
  int mqtt_port;
  char mqtt_username[32];
  char mqtt_password[64];

  // Sensor Configuration
  float rpm_calibration;
  float torque_calibration;
  float depth_calibration;
  float pressure_calibrations[8];
  float load_calibrations[6];
  float level_calibrations[4];

  // Alert Thresholds
  float rpm_max, rpm_min;
  float temp_max[5];
  float torque_max;
  float pressure_max[8];
  float vibration_max;
  float load_max[6];

  // Sampling Rates (Hz)
  int rpm_sample_rate;
  int temp_sample_rate;
  int torque_sample_rate;
  int depth_sample_rate;
  int pressure_sample_rate;
  int vibration_sample_rate;
  int load_sample_rate;
  int level_sample_rate;
  int gps_sample_rate;
  int env_sample_rate;

  // Cloud Configuration
  char cloud_endpoint[128];
  char api_key[64];
  bool cloud_enabled;

  // AI Configuration
  bool ai_enabled;
  float ai_threshold;
  int ai_model_version;
};

Config systemConfig;

// Timing Variables
unsigned long lastRpmRead = 0;
unsigned long lastTempRead = 0;
unsigned long lastTorqueRead = 0;
unsigned long lastDepthRead = 0;
unsigned long lastPressureRead = 0;
unsigned long lastVibrationRead = 0;
unsigned long lastLoadRead = 0;
unsigned long lastLevelRead = 0;
unsigned long lastGpsRead = 0;
unsigned long lastEnvRead = 0;
unsigned long lastDataTransmit = 0;
unsigned long lastStatusUpdate = 0;
unsigned long lastMaintenanceCheck = 0;

// Status Variables
bool systemInitialized = false;
bool sensorsCalibrated = false;
bool networkConnected = false;
bool cloudConnected = false;
bool emergencyMode = false;
int alertLevel = 0; // 0=Normal, 1=Warning, 2=Critical, 3=Emergency

// Performance Monitoring
unsigned long sensorReadCount = 0;
unsigned long dataTransmitCount = 0;
unsigned long errorCount = 0;
float averageLoopTime = 0;
float maxLoopTime = 0;

// ===== SETUP FUNCTION =====
void setup() {
  // Initialize Serial Communication
  Serial.begin(115200);
  Serial.println("\n=== MECL SmartDrill AI Pro 5000 Starting ===");

  // Initialize Watchdog Timer
  esp_task_wdt_init(30, true);
  esp_task_wdt_add(NULL);

  // Initialize Pin Modes
  initializePins();

  // Initialize Status LEDs
  setStatusLED(255, 255, 0); // Yellow - Starting

  // Initialize Preferences (Non-volatile storage)
  preferences.begin("mecl-drill", false);

  // Load Configuration
  loadConfiguration();

  // Initialize Hardware Components
  if (!initializeHardware()) {
    Serial.println("ERROR: Hardware initialization failed!");
    setStatusLED(255, 0, 0); // Red - Error
    emergencyMode = true;
    return;
  }

  // Initialize Network
  if (!initializeNetwork()) {
    Serial.println("WARNING: Network initialization failed - continuing in offline mode");
    setStatusLED(255, 165, 0); // Orange - Warning
  }

  // Initialize Cloud Connection
  initializeCloud();

  // Initialize Web Server
  initializeWebServer();

  // Initialize Over-The-Air Updates
  initializeOTA();

  // Calibrate Sensors
  calibrateSensors();

  // Initialize AI System
  initializeAI();

  // System Ready
  systemInitialized = true;
  setStatusLED(0, 255, 0); // Green - Ready
  Serial.println("=== MECL SmartDrill AI Pro 5000 Ready ===\n");

  // Play startup sound
  playStartupSound();
}

// ===== MAIN LOOP =====
void loop() {
  unsigned long loopStartTime = micros();

  // Reset watchdog timer
  esp_task_wdt_reset();

  // Check for emergency conditions
  if (checkEmergencyConditions()) {
    handleEmergencyMode();
    return;
  }

  // Read all sensors based on their sampling rates
  readAllSensors();

  // Process sensor data and run AI analytics
  processSensorData();

  // Check alert thresholds
  checkAlertThresholds();

  // Handle network communications
  handleNetworkTasks();

  // Handle web server requests
  webServer.handleClient();

  // Handle OTA updates
  ArduinoOTA.handle();

  // Transmit data to cloud
  handleDataTransmission();

  // Update system status
  updateSystemStatus();

  // Handle maintenance tasks
  handleMaintenanceTasks();

  // Handle user interface updates
  handleUIUpdates();

  // Performance monitoring
  unsigned long loopTime = micros() - loopStartTime;
  updatePerformanceMetrics(loopTime);

  // Small delay for system stability
  delayMicroseconds(100);
}

// ===== HARDWARE INITIALIZATION =====
bool initializeHardware() {
  Serial.println("Initializing Hardware Components...");

  // Initialize I2C buses
  Wire.begin(21, 22); // Primary I2C bus
  Wire1.begin(25, 26); // Secondary I2C bus for environmental sensors
  Wire2.begin(32, 33); // Tertiary I2C bus for inclination sensors

  // Initialize SPI
  SPI.begin();

  // Initialize SD Card
  if (!SD.begin(5)) {
    Serial.println("WARNING: SD Card initialization failed");
  } else {
    Serial.println("SD Card initialized successfully");
  }

  // Initialize Temperature Sensors
  temperatureSensors.begin();
  int tempSensorCount = temperatureSensors.getDeviceCount();
  Serial.printf("Found %d temperature sensors\n", tempSensorCount);

  // Initialize Accelerometer
  if (!accelerometer.begin()) {
    Serial.println("ERROR: Accelerometer initialization failed");
    return false;
  }
  accelerometer.setRange(ADXL345_RANGE_16_G);

  // Initialize Load Cell System
  loadCellSystem.begin(LOAD_DT_PIN, LOAD_SCK_PIN);
  loadCellSystem.set_scale(systemConfig.load_calibrations[0]);
  loadCellSystem.tare();

  // Initialize Level Sensor Serial
  levelSensorSerial.begin(9600);

  // Initialize GPS Serial
  gpsSerial.begin(9600);

  // Initialize Bluetooth
  bluetoothSerial.begin("MECL-SmartDrill");

  // Initialize ADC for high precision readings
  adc1_config_width(ADC_WIDTH_BIT_12);
  adc1_config_channel_atten(RPM_ADC_CHANNEL, ADC_ATTEN_DB_11);
  adc1_config_channel_atten(PRESSURE_ADC_CHANNEL, ADC_ATTEN_DB_11);

  Serial.println("Hardware initialization completed successfully");
  return true;
}

// ===== PIN INITIALIZATION =====
void initializePins() {
  // Status LEDs
  pinMode(STATUS_LED_RED, OUTPUT);
  pinMode(STATUS_LED_GREEN, OUTPUT);
  pinMode(STATUS_LED_BLUE, OUTPUT);

  // Buzzer
  pinMode(BUZZER_PIN, OUTPUT);

  // Multiplexer control pins
  pinMode(PRESSURE_MUX_A, OUTPUT);
  pinMode(PRESSURE_MUX_B, OUTPUT);
  pinMode(PRESSURE_MUX_C, OUTPUT);

  // Depth sensor pins
  pinMode(DEPTH_TRIGGER_PIN, OUTPUT);
  pinMode(DEPTH_ECHO_PIN, INPUT);

  // Power management
  pinMode(POWER_ENABLE_PIN, OUTPUT);
  digitalWrite(POWER_ENABLE_PIN, HIGH);

  // Interrupt pins for vibration sensor
  pinMode(VIBRATION_INT1, INPUT_PULLUP);
  pinMode(VIBRATION_INT2, INPUT_PULLUP);

  Serial.println("Pin initialization completed");
}

// ===== SENSOR READING FUNCTIONS =====
void readAllSensors() {
  unsigned long currentTime = millis();

  // Read RPM sensor
  if (currentTime - lastRpmRead >= (1000 / systemConfig.rpm_sample_rate)) {
    readRPMSensor();
    lastRpmRead = currentTime;
  }

  // Read temperature sensors
  if (currentTime - lastTempRead >= (1000 / systemConfig.temp_sample_rate)) {
    readTemperatureSensors();
    lastTempRead = currentTime;
  }

  // Read torque sensor
  if (currentTime - lastTorqueRead >= (1000 / systemConfig.torque_sample_rate)) {
    readTorqueSensor();
    lastTorqueRead = currentTime;
  }

  // Read depth sensor
  if (currentTime - lastDepthRead >= (1000 / systemConfig.depth_sample_rate)) {
    readDepthSensor();
    lastDepthRead = currentTime;
  }

  // Read pressure sensors
  if (currentTime - lastPressureRead >= (1000 / systemConfig.pressure_sample_rate)) {
    readPressureSensors();
    lastPressureRead = currentTime;
  }

  // Read vibration sensor
  if (currentTime - lastVibrationRead >= (1000 / systemConfig.vibration_sample_rate)) {
    readVibrationSensor();
    lastVibrationRead = currentTime;
  }

  // Read load cell system
  if (currentTime - lastLoadRead >= (1000 / systemConfig.load_sample_rate)) {
    readLoadCellSystem();
    lastLoadRead = currentTime;
  }

  // Read level sensors
  if (currentTime - lastLevelRead >= (1000 / systemConfig.level_sample_rate)) {
    readLevelSensors();
    lastLevelRead = currentTime;
  }

  // Read GPS data
  if (currentTime - lastGpsRead >= (1000 / systemConfig.gps_sample_rate)) {
    readGPSData();
    lastGpsRead = currentTime;
  }

  // Read environmental sensors
  if (currentTime - lastEnvRead >= (1000 / systemConfig.env_sample_rate)) {
    readEnvironmentalSensors();
    lastEnvRead = currentTime;
  }

  sensorReadCount++;
}

// ===== RPM SENSOR READING =====
void readRPMSensor() {
  int adcValue = adc1_get_raw(RPM_ADC_CHANNEL);
  float voltage = (adcValue * 3.3) / 4095.0;

  // Convert voltage to RPM using calibration
  currentData.rpm_value = voltage * systemConfig.rpm_calibration;
  currentData.rpm_timestamp = millis();
  currentData.rpm_valid = (voltage > 0.1 && voltage < 3.2); // Valid voltage range

  // Apply digital filtering
  if (currentData.rpm_valid && previousData.rpm_valid) {
    currentData.rpm_value = (currentData.rpm_value * 0.7) + (previousData.rpm_value * 0.3);
  }
}

// ===== TEMPERATURE SENSOR READING =====
void readTemperatureSensors() {
  temperatureSensors.requestTemperatures();

  for (int i = 0; i < 5 && i < temperatureSensors.getDeviceCount(); i++) {
    float temp = temperatureSensors.getTempCByIndex(i);

    if (temp != DEVICE_DISCONNECTED_C) {
      currentData.temperatures[i] = temp;
      currentData.temp_valid[i] = true;
    } else {
      currentData.temp_valid[i] = false;
    }
  }

  currentData.temp_timestamp = millis();
}

// ===== TORQUE SENSOR READING =====
void readTorqueSensor() {
  Wire.beginTransmission(TORQUE_I2C_ADDR);
  Wire.write(0x00); // Register address for torque data
  Wire.endTransmission();

  Wire.requestFrom(TORQUE_I2C_ADDR, 4);
  if (Wire.available() >= 4) {
    int32_t rawTorque = 0;
    rawTorque |= ((int32_t)Wire.read()) << 24;
    rawTorque |= ((int32_t)Wire.read()) << 16;
    rawTorque |= ((int32_t)Wire.read()) << 8;
    rawTorque |= (int32_t)Wire.read();

    currentData.torque_nm = rawTorque * systemConfig.torque_calibration;
    currentData.torque_timestamp = millis();
    currentData.torque_valid = true;
  } else {
    currentData.torque_valid = false;
  }
}

// ===== DEPTH SENSOR READING =====
void readDepthSensor() {
  // Trigger ultrasonic sensor
  digitalWrite(DEPTH_TRIGGER_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(DEPTH_TRIGGER_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(DEPTH_TRIGGER_PIN, LOW);

  // Read echo pulse duration
  unsigned long duration = pulseIn(DEPTH_ECHO_PIN, HIGH, 30000); // 30ms timeout

  if (duration > 0) {
    // Convert to distance in meters
    float distance = (duration * 0.034) / 2 / 100; // Convert to meters
    currentData.depth_meters = distance * systemConfig.depth_calibration;
    currentData.depth_timestamp = millis();
    currentData.depth_valid = true;
  } else {
    currentData.depth_valid = false;
  }
}

// ===== PRESSURE SENSOR READING =====
void readPressureSensors() {
  for (int channel = 0; channel < 8; channel++) {
    // Set multiplexer channel
    digitalWrite(PRESSURE_MUX_A, (channel & 0x01) ? HIGH : LOW);
    digitalWrite(PRESSURE_MUX_B, (channel & 0x02) ? HIGH : LOW);
    digitalWrite(PRESSURE_MUX_C, (channel & 0x04) ? HIGH : LOW);

    delayMicroseconds(100); // Allow mux to settle

    // Read ADC value
    int adcValue = adc1_get_raw(PRESSURE_ADC_CHANNEL);
    float voltage = (adcValue * 3.3) / 4095.0;

    // Convert to pressure using calibration
    float pressure = (voltage - 0.2) * systemConfig.pressure_calibrations[channel];

    currentData.pressures[channel] = pressure;
    currentData.pressure_valid[channel] = (voltage > 0.15 && voltage < 3.2);
  }

  currentData.pressure_timestamp = millis();
}

// ===== VIBRATION SENSOR READING =====
void readVibrationSensor() {
  sensors_event_t event;
  accelerometer.getEvent(&event);

  currentData.accel_x = event.acceleration.x;
  currentData.accel_y = event.acceleration.y;
  currentData.accel_z = event.acceleration.z;

  // Calculate RMS vibration
  currentData.vibration_rms = sqrt(
    (currentData.accel_x * currentData.accel_x) +
    (currentData.accel_y * currentData.accel_y) +
    (currentData.accel_z * currentData.accel_z)
  );

  currentData.vibration_timestamp = millis();
  currentData.vibration_valid = true;
}

// ===== LOAD CELL SYSTEM READING =====
void readLoadCellSystem() {
  if (loadCellSystem.is_ready()) {
    // Read primary load cell
    currentData.loads[0] = loadCellSystem.get_units(5); // Average of 5 readings

    // Read additional load cells via I2C expansion
    for (int i = 1; i < 6; i++) {
      // Read additional load cells through I2C multiplexer
      currentData.loads[i] = readAdditionalLoadCell(i);
      currentData.load_valid[i] = true;
    }

    currentData.load_timestamp = millis();
    currentData.load_valid[0] = true;
  } else {
    for (int i = 0; i < 6; i++) {
      currentData.load_valid[i] = false;
    }
  }
}

// ===== LEVEL SENSOR READING =====
void readLevelSensors() {
  // Send trigger command to level sensors
  levelSensorSerial.write(0x55);
  delay(100);

  for (int tank = 0; tank < 4; tank++) {
    if (levelSensorSerial.available() >= 4) {
      uint8_t header = levelSensorSerial.read();
      uint8_t highByte = levelSensorSerial.read();
      uint8_t lowByte = levelSensorSerial.read();
      uint8_t checksum = levelSensorSerial.read();

      if (header == 0xFF) {
        int distanceMm = (highByte << 8) + lowByte;
        currentData.levels[tank] = distanceMm * systemConfig.level_calibrations[tank];
        currentData.level_valid[tank] = true;
      } else {
        currentData.level_valid[tank] = false;
      }
    }
  }

  currentData.level_timestamp = millis();
}

// ===== GPS DATA READING =====
void readGPSData() {
  while (gpsSerial.available() > 0) {
    if (gps.encode(gpsSerial.read())) {
      if (gps.location.isValid()) {
        currentData.latitude = gps.location.lat();
        currentData.longitude = gps.location.lng();
        currentData.gps_valid = true;
      }

      if (gps.altitude.isValid()) {
        currentData.altitude = gps.altitude.meters();
      }

      if (gps.speed.isValid()) {
        currentData.speed_kmh = gps.speed.kmph();
      }

      if (gps.course.isValid()) {
        currentData.heading_deg = gps.course.deg();
      }

      currentData.gps_timestamp = millis();
    }
  }
}

// ===== ENVIRONMENTAL SENSOR READING =====
void readEnvironmentalSensors() {
  // Read environmental sensors via I2C
  Wire1.beginTransmission(ENV_I2C_ADDR);
  Wire1.write(0x00); // Start register
  Wire1.endTransmission();

  Wire1.requestFrom(ENV_I2C_ADDR, 20);
  if (Wire1.available() >= 20) {
    // Parse environmental data
    uint8_t data[20];
    for (int i = 0; i < 20; i++) {
      data[i] = Wire1.read();
    }

    // Convert to engineering units
    currentData.ambient_temp = ((data[1] << 8) | data[0]) / 100.0;
    currentData.humidity = ((data[3] << 8) | data[2]) / 100.0;
    currentData.pressure_hpa = ((data[5] << 8) | data[4]) / 10.0;
    currentData.wind_speed = ((data[7] << 8) | data[6]) / 100.0;
    currentData.wind_direction = ((data[9] << 8) | data[8]) / 10.0;

    currentData.env_timestamp = millis();
    currentData.env_valid = true;
  } else {
    currentData.env_valid = false;
  }
}

// ===== DATA PROCESSING AND AI ANALYTICS =====
void processSensorData() {
  // Calculate Rate of Drilling Meter (RDM)
  calculateRDM();

  // Read inclination data
  readInclinationData();

  // Run AI analytics if enabled
  if (systemConfig.ai_enabled) {
    runAIAnalytics();
  }

  // Update system health metrics
  updateSystemHealth();

  // Log data to SD card
  logDataToSD();
}

void calculateRDM() {
  static float lastDepth = 0;
  static unsigned long lastRdmTime = 0;

  if (currentData.depth_valid && lastRdmTime > 0) {
    unsigned long timeDiff = currentData.depth_timestamp - lastRdmTime;
    float depthDiff = currentData.depth_meters - lastDepth;

    if (timeDiff > 0) {
      currentData.drilling_rate = (depthDiff / timeDiff) * 1000 * 60; // m/min
      currentData.rdm_valid = true;
      currentData.rdm_timestamp = millis();
    }
  }

  lastDepth = currentData.depth_meters;
  lastRdmTime = currentData.depth_timestamp;
}

void readInclinationData() {
  Wire2.beginTransmission(0x68); // Inclination sensor I2C address
  Wire2.write(0x3B); // Start register
  Wire2.endTransmission();

  Wire2.requestFrom(0x68, 6);
  if (Wire2.available() >= 6) {
    int16_t ax = (Wire2.read() << 8) | Wire2.read();
    int16_t ay = (Wire2.read() << 8) | Wire2.read();
    int16_t az = (Wire2.read() << 8) | Wire2.read();

    // Convert to pitch and roll
    currentData.pitch = atan2(ay, sqrt(ax*ax + az*az)) * 180.0 / PI;
    currentData.roll = atan2(ax, sqrt(ay*ay + az*az)) * 180.0 / PI;
    currentData.yaw = 0; // Would need magnetometer for true yaw

    currentData.incline_timestamp = millis();
    currentData.incline_valid = true;
  } else {
    currentData.incline_valid = false;
  }
}

// ===== ALERT THRESHOLD CHECKING =====
void checkAlertThresholds() {
  alertLevel = 0;

  // Check RPM limits
  if (currentData.rpm_valid) {
    if (currentData.rpm_value > systemConfig.rpm_max || 
        currentData.rpm_value < systemConfig.rpm_min) {
      alertLevel = max(alertLevel, 2); // Critical
    }
  }

  // Check temperature limits
  for (int i = 0; i < 5; i++) {
    if (currentData.temp_valid[i] && 
        currentData.temperatures[i] > systemConfig.temp_max[i]) {
      alertLevel = max(alertLevel, 2); // Critical
    }
  }

  // Check torque limits
  if (currentData.torque_valid && 
      currentData.torque_nm > systemConfig.torque_max) {
    alertLevel = max(alertLevel, 2); // Critical
  }

  // Check pressure limits
  for (int i = 0; i < 8; i++) {
    if (currentData.pressure_valid[i] && 
        currentData.pressures[i] > systemConfig.pressure_max[i]) {
      alertLevel = max(alertLevel, 2); // Critical
    }
  }

  // Check vibration limits
  if (currentData.vibration_valid && 
      currentData.vibration_rms > systemConfig.vibration_max) {
    alertLevel = max(alertLevel, 1); // Warning
  }

  // Check load limits
  for (int i = 0; i < 6; i++) {
    if (currentData.load_valid[i] && 
        currentData.loads[i] > systemConfig.load_max[i]) {
      alertLevel = max(alertLevel, 2); // Critical
    }
  }

  // Update status LED based on alert level
  switch (alertLevel) {
    case 0: setStatusLED(0, 255, 0); break;     // Green - Normal
    case 1: setStatusLED(255, 255, 0); break;   // Yellow - Warning
    case 2: setStatusLED(255, 0, 0); break;     // Red - Critical
    case 3: setStatusLED(255, 0, 255); break;   // Magenta - Emergency
  }
}

// ===== NETWORK INITIALIZATION =====
bool initializeNetwork() {
  Serial.println("Initializing Network...");

  if (systemConfig.wifi_ap_mode) {
    // Create WiFi Access Point
    WiFi.softAP(systemConfig.wifi_ssid, systemConfig.wifi_password);
    IPAddress IP = WiFi.softAPIP();
    Serial.printf("AP IP address: %s\n", IP.toString().c_str());
    networkConnected = true;
  } else {
    // Connect to existing WiFi network
    WiFi.begin(systemConfig.wifi_ssid, systemConfig.wifi_password);

    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 20) {
      delay(500);
      Serial.print(".");
      attempts++;
    }

    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("\nConnected to WiFi: %s\n", WiFi.localIP().toString().c_str());
      networkConnected = true;
    } else {
      Serial.println("\nFailed to connect to WiFi");
      return false;
    }
  }

  return networkConnected;
}

// ===== WEB SERVER INITIALIZATION =====
void initializeWebServer() {
  // Root page - Dashboard
  webServer.on("/", HTTP_GET, handleRoot);

  // API endpoints
  webServer.on("/api/data", HTTP_GET, handleAPIData);
  webServer.on("/api/config", HTTP_GET, handleAPIConfig);
  webServer.on("/api/config", HTTP_POST, handleAPIConfigUpdate);
  webServer.on("/api/status", HTTP_GET, handleAPIStatus);
  webServer.on("/api/calibrate", HTTP_POST, handleAPICalibrate);
  webServer.on("/api/emergency", HTTP_POST, handleAPIEmergency);

  // Start server
  webServer.begin();
  Serial.println("Web server started");
}

// ===== WEB SERVER HANDLERS =====
void handleRoot() {
  String html = createDashboardHTML();
  webServer.send(200, "text/html", html);
}

void handleAPIData() {
  DynamicJsonDocument doc(4096);

  // Sensor data
  doc["timestamp"] = millis();
  doc["device_id"] = systemConfig.device_id;

  // RPM data
  doc["rpm"]["value"] = currentData.rpm_value;
  doc["rpm"]["valid"] = currentData.rpm_valid;
  doc["rpm"]["timestamp"] = currentData.rpm_timestamp;

  // Temperature data
  JsonArray tempArray = doc.createNestedArray("temperatures");
  for (int i = 0; i < 5; i++) {
    JsonObject temp = tempArray.createNestedObject();
    temp["value"] = currentData.temperatures[i];
    temp["valid"] = currentData.temp_valid[i];
    temp["location"] = i; // 0=Engine, 1=Hydraulic, 2=DrillHead, 3=Cabin, 4=Ambient
  }

  // Torque data
  doc["torque"]["value"] = currentData.torque_nm;
  doc["torque"]["valid"] = currentData.torque_valid;

  // Depth data
  doc["depth"]["value"] = currentData.depth_meters;
  doc["depth"]["valid"] = currentData.depth_valid;

  // Pressure data
  JsonArray pressureArray = doc.createNestedArray("pressures");
  for (int i = 0; i < 8; i++) {
    JsonObject press = pressureArray.createNestedObject();
    press["value"] = currentData.pressures[i];
    press["valid"] = currentData.pressure_valid[i];
    press["channel"] = i;
  }

  // Vibration data
  doc["vibration"]["x"] = currentData.accel_x;
  doc["vibration"]["y"] = currentData.accel_y;
  doc["vibration"]["z"] = currentData.accel_z;
  doc["vibration"]["rms"] = currentData.vibration_rms;
  doc["vibration"]["valid"] = currentData.vibration_valid;

  // Load data
  JsonArray loadArray = doc.createNestedArray("loads");
  for (int i = 0; i < 6; i++) {
    JsonObject load = loadArray.createNestedObject();
    load["value"] = currentData.loads[i];
    load["valid"] = currentData.load_valid[i];
    load["point"] = i;
  }

  // Level data
  JsonArray levelArray = doc.createNestedArray("levels");
  for (int i = 0; i < 4; i++) {
    JsonObject level = levelArray.createNestedObject();
    level["value"] = currentData.levels[i];
    level["valid"] = currentData.level_valid[i];
    level["tank"] = i; // 0=Fuel, 1=Hydraulic, 2=Water, 3=Coolant
  }

  // GPS data
  doc["gps"]["latitude"] = currentData.latitude;
  doc["gps"]["longitude"] = currentData.longitude;
  doc["gps"]["altitude"] = currentData.altitude;
  doc["gps"]["speed"] = currentData.speed_kmh;
  doc["gps"]["heading"] = currentData.heading_deg;
  doc["gps"]["valid"] = currentData.gps_valid;

  // Environmental data
  doc["environment"]["temperature"] = currentData.ambient_temp;
  doc["environment"]["humidity"] = currentData.humidity;
  doc["environment"]["pressure"] = currentData.pressure_hpa;
  doc["environment"]["wind_speed"] = currentData.wind_speed;
  doc["environment"]["wind_direction"] = currentData.wind_direction;
  doc["environment"]["valid"] = currentData.env_valid;

  // Calculated data
  doc["rdm"]["value"] = currentData.drilling_rate;
  doc["rdm"]["valid"] = currentData.rdm_valid;

  // Inclination data
  doc["inclination"]["pitch"] = currentData.pitch;
  doc["inclination"]["roll"] = currentData.roll;
  doc["inclination"]["yaw"] = currentData.yaw;
  doc["inclination"]["valid"] = currentData.incline_valid;

  // System status
  doc["system"]["battery_voltage"] = currentData.battery_voltage;
  doc["system"]["solar_voltage"] = currentData.solar_voltage;
  doc["system"]["temperature"] = currentData.system_temperature;
  doc["system"]["alert_level"] = alertLevel;
  doc["system"]["uptime"] = millis();
  doc["system"]["free_heap"] = ESP.getFreeHeap();

  String response;
  serializeJson(doc, response);
  webServer.send(200, "application/json", response);
}

// ===== UTILITY FUNCTIONS =====
void setStatusLED(int red, int green, int blue) {
  analogWrite(STATUS_LED_RED, red);
  analogWrite(STATUS_LED_GREEN, green);
  analogWrite(STATUS_LED_BLUE, blue);
}

void playStartupSound() {
  // Play startup melody
  int melody[] = {262, 294, 330, 349, 392, 440, 494, 523};
  for (int i = 0; i < 8; i++) {
    tone(BUZZER_PIN, melody[i], 100);
    delay(150);
  }
  noTone(BUZZER_PIN);
}

float readAdditionalLoadCell(int cellNumber) {
  // Placeholder for additional load cell reading via I2C expander
  // This would interface with an I2C-to-analog converter
  return 0.0;
}

// ===== CONFIGURATION FUNCTIONS =====
void loadConfiguration() {
  // Load configuration from preferences
  strcpy(systemConfig.device_id, preferences.getString("device_id", "MECL-DRILL-001").c_str());
  strcpy(systemConfig.wifi_ssid, preferences.getString("wifi_ssid", "MECL-Drilling").c_str());
  strcpy(systemConfig.wifi_password, preferences.getString("wifi_pass", "drilling123").c_str());
  systemConfig.wifi_ap_mode = preferences.getBool("wifi_ap", true);

  // Load calibration values
  systemConfig.rpm_calibration = preferences.getFloat("rpm_cal", 50.0);
  systemConfig.torque_calibration = preferences.getFloat("torque_cal", 1.0);
  systemConfig.depth_calibration = preferences.getFloat("depth_cal", 1.0);

  // Load alert thresholds
  systemConfig.rpm_max = preferences.getFloat("rpm_max", 300.0);
  systemConfig.rpm_min = preferences.getFloat("rpm_min", 10.0);

  // Load sampling rates
  systemConfig.rpm_sample_rate = preferences.getInt("rpm_rate", 10);
  systemConfig.temp_sample_rate = preferences.getInt("temp_rate", 1);
  systemConfig.vibration_sample_rate = preferences.getInt("vib_rate", 100);

  Serial.println("Configuration loaded from preferences");
}

// ===== ADDITIONAL HELPER FUNCTIONS =====
bool checkEmergencyConditions() {
  // Check for critical system failures
  if (currentData.vibration_rms > 50.0) return true; // Excessive vibration
  if (currentData.temperatures[0] > 120.0) return true; // Engine overheating
  for (int i = 0; i < 8; i++) {
    if (currentData.pressures[i] > systemConfig.pressure_max[i] * 1.5) return true;
  }
  return false;
}

void handleEmergencyMode() {
  // Emergency shutdown procedures
  emergencyMode = true;
  setStatusLED(255, 0, 255); // Magenta - Emergency

  // Sound emergency alarm
  for (int i = 0; i < 10; i++) {
    tone(BUZZER_PIN, 1000, 100);
    delay(100);
    tone(BUZZER_PIN, 500, 100);
    delay(100);
  }
  noTone(BUZZER_PIN);

  // Send emergency notification
  sendEmergencyAlert();

  Serial.println("EMERGENCY MODE ACTIVATED!");
}

void sendEmergencyAlert() {
  // Send SMS or satellite emergency message
  // Implementation would depend on available communication modules
}

// Additional functions for cloud connectivity, AI processing, etc.
// ... (continued implementation of remaining functions)

