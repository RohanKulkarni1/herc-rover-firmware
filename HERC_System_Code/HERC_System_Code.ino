#include <Arduino.h>
#include <Servo.h>
#include <SD.h>
#include <SPI.h>
#include <Wire.h>
#include <SensirionI2cScd4x.h>


// =========================
// SOIL MODE SERVOS
// =========================
Servo soilLiftServo;        // pin 28, continuous
Servo soilClawServo;        // pin 10, positional
Servo soilAuxServo;         // pin 11, continuous


// =========================
// PH MODE SERVOS
// =========================
Servo phRotateServo;        // pin 19, positional
Servo phContinuousServo;    // pin 18, continuous


// =========================
// DRIVE MODE HARDWARE
// =========================
Servo steerServo;           // pin 33
static constexpr uint8_t PIN_STEER_SERVO = 33;
static constexpr uint8_t PIN_RPWM = 36;
static constexpr uint8_t PIN_LPWM = 37;


// =========================
// RECEIVER PIN MAPPING
// =========================
// CH1 = steering  (pin 7)
// CH3 = motor     (pin 5)
// CH5 = mode      (pin 3)
const uint8_t CH1_PIN = 7;
const uint8_t CH2_PIN = 6;
const uint8_t CH3_PIN = 5;
const uint8_t CH4_PIN = 4;
const uint8_t CH5_PIN = 3;
const uint8_t CH6_PIN = 2;
const uint8_t CH7_PIN = 1;
const uint8_t CH8_PIN = 0;


const uint8_t RC_PINS[8] = {
  CH1_PIN, CH2_PIN, CH3_PIN, CH4_PIN,
  CH5_PIN, CH6_PIN, CH7_PIN, CH8_PIN
};


// =========================
// SERVO PINS
// =========================
const int SOIL_LIFT_SERVO_PIN = 28;
const int SOIL_CLAW_SERVO_PIN = 10;
const int SOIL_AUX_SERVO_PIN  = 11;


const int PH_POSITIONAL_SERVO_PIN = 19;
const int PH_CONTINUOUS_SERVO_PIN = 18;


// =========================
// SENSOR PINS
// =========================
const int SOIL_MOISTURE_PIN = 27;
const int PH_SENSOR_PIN     = 23;


// CO2 sensor on Wire1
const int CO2_SDA_PIN = 17;
const int CO2_SCL_PIN = 16;


// =========================
// SD LOGGING
// =========================
const char* LOG_FILE_NAME = "log.csv";
bool sdReady = false;
bool headerWritten = false;


const int CH7_SAVE_MIN = 950;
const int CH7_SAVE_MAX = 1700;
bool lastCH7Pressed = false;


// =========================
// SOIL MOISTURE CALIBRATION
// =========================
const int SOIL_DRY_RAW = 1944;
const int SOIL_WET_RAW = 1021;


// =========================
// MODE THRESHOLDS (CH5)
// =========================
const int CH5_DRIVE_ENTER = 1750;
const int CH5_DRIVE_EXIT  = 1650;
const int CH5_PH_ENTER    = 1250;
const int CH5_PH_EXIT     = 1350;


// =========================
// SOIL MODE SETTINGS
// =========================
const int SOIL_STOP_US = 1500;
const int SOIL_UP_US   = 1200;
const int SOIL_DOWN_US = 1800;


const int CH3_DOWN_MAX   = 1200;
const int CH3_UP_MIN     = 1800;


const int SOIL_OPEN_POS = 60;
const int SOIL_CLOSED_POS = 0;
const int CH6_PRESSED_MIN = 1800;


const int SOIL_AUX_STOP_US = 1500;
const int SOIL_AUX_DIR1_US = 1200;
const int SOIL_AUX_DIR2_US = 1800;


const int CH2_DOWN_MAX   = 1200;
const int CH2_UP_MIN     = 1800;


// =========================
// PH MODE SETTINGS
// =========================
const int PH_START_DEG = 180;
const int PH_PRESET_DEG = 180;


const int PH_CONT_STOP = 1500;
const int PH_CONT_ONE  = 1200;
const int PH_CONT_TWO  = 1800;
const int CH8_LOW_THRESHOLD  = 1100;
const int CH8_HIGH_THRESHOLD = 1800;


// =========================
// DRIVE MODE SETTINGS
// =========================
static constexpr uint16_t PWM_MAX = 4095;
static constexpr float PWM_FREQ_HZ = 20000.0f;


static constexpr int RC_MIN_US = 1000;
static constexpr int RC_MID_US = 1500;
static constexpr int RC_MAX_US = 2000;
static constexpr int RC_DEADBAND_US = 40;


static constexpr int MIN_START_PERCENT = 12;
static constexpr int SLEW_STEP_PERCENT = 10;


// Steering range from working code
static constexpr int SERVO_OUT_MIN_DEG = 30;
static constexpr int SERVO_OUT_MAX_DEG = 110;


static constexpr int MOTOR_SENSITIVITY_PERCENT = 100;
static constexpr int STEER_SENSITIVITY_PERCENT = 70;


// RC timing robustness
static constexpr uint32_t RC_VALID_MIN_US = 800;
static constexpr uint32_t RC_VALID_MAX_US = 2200;
static constexpr uint32_t RC_STALE_US = 120000;
static constexpr uint32_t DRIVE_HOLD_TIMEOUT_MS = 250;


// =========================
// STATE
// =========================
bool soilClawOpen = false;
bool lastButtonPressed = false;


int phPositionalDeg = PH_START_DEG;
int appliedMotorPercent = 0;
int steerDeg = (SERVO_OUT_MIN_DEG + SERVO_OUT_MAX_DEG) / 2;


unsigned long lastPrint = 0;
const unsigned long PRINT_INTERVAL_MS = 250;


int soilRaw = 0;
float soilPercent = 0.0;


int phAnalogRaw = 0;
float phVoltage = 0.0;
float phValue = 0.0;


SensirionI2cScd4x scd4x;
bool co2SensorOK = false;
uint16_t co2ppm = 0;
float temperatureC = 0.0;
float humidityRH = 0.0;
// CO2 sensor status.
// Previously an Arduino String rebuilt on every error. String concatenation
// heap-allocates, and this path can fire every CO2_INTERVAL_MS for the length
// of a run, so a long mission risked heap fragmentation. An enum plus the raw
// Sensirion error code carries the same information with no allocation and no
// string comparison in the logging path.
enum Co2Status : uint8_t {
  CO2_NOT_READY,
  CO2_WARMING_UP,
  CO2_OK,
  CO2_HOLDING,
  CO2_ERR_START,
  CO2_ERR_READY,
  CO2_ERR_READ
};

Co2Status co2Status = CO2_NOT_READY;
uint16_t co2ErrorCode = 0;   // last Sensirion error code, 0 = none

static const char* co2StatusToString(Co2Status status) {
  switch (status) {
    case CO2_NOT_READY:  return "NOT READY";
    case CO2_WARMING_UP: return "WARMING UP";
    case CO2_OK:         return "OK";
    case CO2_HOLDING:    return "HOLDING";
    case CO2_ERR_START:  return "START ERR";
    case CO2_ERR_READY:  return "READY ERR";
    case CO2_ERR_READ:   return "READ ERR";
    default:             return "UNKNOWN";
  }
}

// CO2 readings are only trusted once the sensor has produced a measurement.
static inline bool co2DataValid(Co2Status status) {
  return (status == CO2_OK || status == CO2_HOLDING);
}


unsigned long lastCO2Read = 0;
const unsigned long CO2_INTERVAL_MS = 6000;


enum Mode {
  MODE_DRIVE,
  MODE_SOIL,
  MODE_PH,
  MODE_UNKNOWN
};


Mode currentMode = MODE_UNKNOWN;


// Track last direction so we only re-configure PWM pins when direction changes
static int lastMotorDir = 0; // -1, 0, +1


// Hold last-good RC values
int lastGoodUs[8] = {
  RC_MID_US, RC_MID_US, RC_MID_US, RC_MID_US,
  RC_MID_US, RC_MID_US, RC_MID_US, RC_MID_US
};


unsigned long lastGoodMs[8] = {0};


// =========================
// RC INTERRUPT CAPTURE
// =========================
volatile uint32_t rcRiseUs[8] = {0};
volatile uint16_t rcPulseUs[8] = {
  RC_MID_US, RC_MID_US, RC_MID_US, RC_MID_US,
  RC_MID_US, RC_MID_US, RC_MID_US, RC_MID_US
};
volatile uint32_t rcLastUpdateUs[8] = {0};
volatile bool rcSeen[8] = {false};


static inline void handleRcInterrupt(uint8_t idx) {
  if (digitalReadFast(RC_PINS[idx])) {
    rcRiseUs[idx] = micros();
  } else {
    uint32_t now = micros();
    uint32_t width = now - rcRiseUs[idx];
    if (width >= RC_VALID_MIN_US && width <= RC_VALID_MAX_US) {
      rcPulseUs[idx] = (uint16_t)width;
      rcLastUpdateUs[idx] = now;
      rcSeen[idx] = true;
    }
  }
}


void isrCh1() { handleRcInterrupt(0); }
void isrCh2() { handleRcInterrupt(1); }
void isrCh3() { handleRcInterrupt(2); }
void isrCh4() { handleRcInterrupt(3); }
void isrCh5() { handleRcInterrupt(4); }
void isrCh6() { handleRcInterrupt(5); }
void isrCh7() { handleRcInterrupt(6); }
void isrCh8() { handleRcInterrupt(7); }


int readRcChannelStable(uint8_t idx) {
  uint16_t pulse;
  uint32_t lastUs;
  bool seen;


  noInterrupts();
  pulse = rcPulseUs[idx];
  lastUs = rcLastUpdateUs[idx];
  seen = rcSeen[idx];
  interrupts();


  uint32_t nowUs = micros();
  bool fresh = seen && ((nowUs - lastUs) <= RC_STALE_US);


  if (fresh) {
    lastGoodUs[idx] = pulse;
    lastGoodMs[idx] = millis();
    return (int)pulse;
  }


  if ((millis() - lastGoodMs[idx]) <= DRIVE_HOLD_TIMEOUT_MS) {
    return lastGoodUs[idx];
  }


  return -1;
}


// =========================
// MODE LOGIC
// =========================
Mode decodeModeFromCH5(int ch5, Mode previousMode) {
  if (ch5 == -1) return previousMode;


  switch (previousMode) {
    case MODE_DRIVE:
      if (ch5 >= CH5_DRIVE_EXIT) return MODE_DRIVE;
      if (ch5 <= CH5_PH_ENTER) return MODE_PH;
      return MODE_SOIL;


    case MODE_PH:
      if (ch5 <= CH5_PH_EXIT) return MODE_PH;
      if (ch5 >= CH5_DRIVE_ENTER) return MODE_DRIVE;
      return MODE_SOIL;


    case MODE_SOIL:
    case MODE_UNKNOWN:
    default:
      if (ch5 >= CH5_DRIVE_ENTER) return MODE_DRIVE;
      if (ch5 <= CH5_PH_ENTER) return MODE_PH;
      return MODE_SOIL;
  }
}


const char* modeToString(Mode mode) {
  switch (mode) {
    case MODE_DRIVE: return "DRIVE";
    case MODE_SOIL:  return "SOIL";
    case MODE_PH:    return "PH";
    default:         return "UNKNOWN";
  }
}


// =========================
// SENSOR HELPERS
// =========================
float computeSoilPercent(int rawValue) {
  float percent = 100.0f * (float)(SOIL_DRY_RAW - rawValue) / (float)(SOIL_DRY_RAW - SOIL_WET_RAW);
  if (percent < 0.0f) percent = 0.0f;
  if (percent > 100.0f) percent = 100.0f;
  return percent;
}


void readSoilSensor() {
  soilRaw = analogRead(SOIL_MOISTURE_PIN);
  soilPercent = computeSoilPercent(soilRaw);
}


void readPHSensor() {
  phAnalogRaw = analogRead(PH_SENSOR_PIN);
  phVoltage = phAnalogRaw * (3.3f / 4095.0f);
  phValue = (-9.42634f * phVoltage * phVoltage) + (36.19669f * phVoltage) - 23.74706f;
}


// =========================
// DRIVE HELPERS
// =========================
static inline uint16_t percentToPwm(int percent) {
  percent = constrain(percent, 0, 100);
  return (uint16_t)((percent * (uint32_t)PWM_MAX + 50) / 100);
}


static inline void motorCoast() {
  analogWrite(PIN_RPWM, 0);
  analogWrite(PIN_LPWM, 0);
  lastMotorDir = 0;
}


static inline void motorSetPercent(int percent) {
  percent = constrain(percent, -100, 100);


  if (percent == 0) {
    motorCoast();
    return;
  }


  uint16_t pwm = percentToPwm(abs(percent));
  int newDir = (percent > 0) ? 1 : -1;


  if (newDir != lastMotorDir) {
    analogWrite(PIN_RPWM, 0);
    analogWrite(PIN_LPWM, 0);
    delayMicroseconds(50);
    lastMotorDir = newDir;
  }


  if (newDir > 0) {
    analogWrite(PIN_LPWM, 0);
    analogWrite(PIN_RPWM, pwm);
  } else {
    analogWrite(PIN_RPWM, 0);
    analogWrite(PIN_LPWM, pwm);
  }
}


static inline int applyMinStart(int percent) {
  if (percent == 0) return 0;
  int sign = (percent > 0) ? 1 : -1;
  int mag = abs(percent);
  if (mag < MIN_START_PERCENT) mag = MIN_START_PERCENT;
  return sign * constrain(mag, 0, 100);
}


static inline int slewToward(int current, int target, int step) {
  if (current < target) current = min(current + step, target);
  else if (current > target) current = max(current - step, target);
  return current;
}


int pulseToMotorPercent(int us) {
  us = constrain(us, RC_MIN_US, RC_MAX_US);
  int delta = us - RC_MID_US;


  if (abs(delta) <= RC_DEADBAND_US) return 0;


  int out = 0;


  if (delta > 0) {
    long num = (long)(us - (RC_MID_US + RC_DEADBAND_US)) * 100L;
    long den = (RC_MAX_US - (RC_MID_US + RC_DEADBAND_US));
    out = (den > 0) ? (int)(num / den) : 0;
    out = constrain(out, 0, 100);
  } else {
    long num = (long)((RC_MID_US - RC_DEADBAND_US) - us) * 100L;
    long den = ((RC_MID_US - RC_DEADBAND_US) - RC_MIN_US);
    out = (den > 0) ? (int)(num / den) : 0;
    out = -constrain(out, 0, 100);
  }


  out = (out * MOTOR_SENSITIVITY_PERCENT) / 100;
  return constrain(out, -100, 100);
}


// Restored from working code: reversed mapping + sensitivity around center
int pulseToSteerDeg(int us) {
  us = constrain(us, RC_MIN_US, RC_MAX_US);


  int fullSteer = map(us, RC_MIN_US, RC_MAX_US, SERVO_OUT_MAX_DEG, SERVO_OUT_MIN_DEG);
  fullSteer = constrain(fullSteer, SERVO_OUT_MIN_DEG, SERVO_OUT_MAX_DEG);


  int center = (SERVO_OUT_MIN_DEG + SERVO_OUT_MAX_DEG) / 2;
  int offset = fullSteer - center;


  offset = (offset * STEER_SENSITIVITY_PERCENT) / 100;


  return constrain(center + offset, SERVO_OUT_MIN_DEG, SERVO_OUT_MAX_DEG);
}


int pulseToPhDeg(int us) {
  us = constrain(us, RC_MIN_US, RC_MAX_US);
  long out = map(us, RC_MIN_US, RC_MAX_US, 0, 180);
  return constrain((int)out, 0, 180);
}


// =========================
// SD HELPERS
// =========================
bool testSDWrite() {
  File f = SD.open(LOG_FILE_NAME, FILE_WRITE);
  if (!f) return false;


  if (f.size() == 0) {
    f.println("millis,mode,sensor_type,soil_raw,soil_percent,ph_raw,ph_voltage,ph_value,co2_ppm,temp_c,humidity_rh");
  }
  f.println("0,BOOT,BOOT,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A");
  f.flush();
  f.close();
  return true;
}


void initSDCard() {
  Serial.println("Initializing built-in SD card...");
  sdReady = false;
  headerWritten = false;


  delay(300);


  if (!SD.begin(BUILTIN_SDCARD)) {
    Serial.println("SD INIT FAILED. Logging disabled.");
    return;
  }


  delay(100);


  if (!testSDWrite()) {
    Serial.println("SD INIT OK, but write test failed. Logging disabled.");
    sdReady = false;
    return;
  }


  sdReady = true;
  headerWritten = true;
  Serial.println("SD INIT OK. Write test passed.");
}


void writeHeaderIfNeeded() {
  if (!sdReady || headerWritten) return;


  File f = SD.open(LOG_FILE_NAME, FILE_WRITE);
  if (!f) {
    Serial.println("SD ERROR: could not open log file for header.");
    sdReady = false;
    return;
  }


  if (f.size() == 0) {
    f.println("millis,mode,sensor_type,soil_raw,soil_percent,ph_raw,ph_voltage,ph_value,co2_ppm,temp_c,humidity_rh");
    Serial.println("SD: header written.");
  }


  f.flush();
  f.close();
  headerWritten = true;
}


void appendModeLog(Mode mode) {
  if (!sdReady) {
    Serial.println("SD not ready, save skipped.");
    return;
  }


  writeHeaderIfNeeded();


  File f = SD.open(LOG_FILE_NAME, FILE_WRITE);
  if (!f) {
    Serial.println("SD ERROR: failed to open log file for append.");
    sdReady = false;
    return;
  }


  unsigned long nowMs = millis();


  f.print(nowMs);
  f.print(",");
  f.print(modeToString(mode));
  f.print(",");


  if (mode == MODE_SOIL) {
    f.print("SOIL,");
    f.print(soilRaw);
    f.print(",");
    f.print(soilPercent, 1);
    f.print(",N/A,N/A,N/A,N/A,N/A,N/A");
  } else if (mode == MODE_PH) {
    f.print("PH,");
    f.print("N/A,N/A,");
    f.print(phAnalogRaw);
    f.print(",");
    f.print(phVoltage, 4);
    f.print(",");
    f.print(phValue, 2);
    f.print(",N/A,N/A,N/A");
  } else if (mode == MODE_DRIVE) {
    f.print("CO2,");
    f.print("N/A,N/A,N/A,N/A,N/A,");
     if (co2DataValid(co2Status)) {
      f.print(co2ppm);
      f.print(",");
      f.print(temperatureC, 1);
      f.print(",");
      f.print(humidityRH, 1);
    } else {
      f.print("N/A,N/A,N/A");
    }
  } else {
    f.print("UNKNOWN,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A,N/A");
  }


  f.println();
  f.flush();
  f.close();


  Serial.print("Saved to SD: ");
  Serial.println(modeToString(mode));
}


bool isCH7SavePressed(int ch7) {
  if (ch7 == -1) return false;
  return (ch7 >= CH7_SAVE_MIN && ch7 <= CH7_SAVE_MAX);
}


// =========================
// CO2
// =========================
void setupCO2Sensor() {
  uint16_t error;
  char errorMessage[256];


  Wire1.setSDA(CO2_SDA_PIN);
  Wire1.setSCL(CO2_SCL_PIN);
  Wire1.begin();
  Wire1.setClock(100000);
  delay(500);


  scd4x.begin(Wire1, SCD41_I2C_ADDR_62);
  delay(500);


  error = scd4x.stopPeriodicMeasurement();
  if (error) {
    errorToString(error, errorMessage, sizeof(errorMessage));
    Serial.print("SCD4x stopPeriodicMeasurement warning: ");
    Serial.println(errorMessage);
  }


  delay(1000);


  error = scd4x.startPeriodicMeasurement();
  if (error) {
    co2SensorOK = false;
    errorToString(error, errorMessage, sizeof(errorMessage));
    co2Status = String("START ERR: ") + errorMessage;
    Serial.print("SCD4x startPeriodicMeasurement error: ");
    Serial.println(errorMessage);
    return;
  }


  co2SensorOK = true;
  co2Status = CO2_WARMING_UP;
  co2ErrorCode = 0;
  lastCO2Read = millis();
  Serial.println("SCD4x CO2 sensor initialized on Wire1 (SDA=17, SCL=16)");
}


void readCO2Sensor() {
  if (!co2SensorOK) return;
  if (millis() - lastCO2Read < CO2_INTERVAL_MS) return;


  lastCO2Read = millis();


  uint16_t error;
  char errorMessage[256];
  bool dataReady = false;


  error = scd4x.getDataReadyStatus(dataReady);
  if (error) {
    errorToString(error, errorMessage, sizeof(errorMessage));
    co2Status = String("READY ERR: ") + errorMessage;
    Serial.print("SCD4x getDataReadyStatus error: ");
    Serial.println(errorMessage);
    return;
  }


  if (dataReady) {
    error = scd4x.readMeasurement(co2ppm, temperatureC, humidityRH);
    if (error) {
      errorToString(error, errorMessage, sizeof(errorMessage));
      co2Status = CO2_ERR_START;
      co2ErrorCode = error;
      Serial.print("SCD4x readMeasurement error: ");
      Serial.println(errorMessage);
      return;
    }


    if (co2ppm != 0) co2Status = "OK";
    else co2Status = "HOLDING";
  } else {
    co2Status = "HOLDING";
  }
}


// =========================
// SETUP
// =========================
void setup() {
  Serial.begin(115200);
  delay(1500);


  for (uint8_t i = 0; i < 8; i++) {
    pinMode(RC_PINS[i], INPUT);
    lastGoodMs[i] = millis();
  }


  attachInterrupt(digitalPinToInterrupt(CH1_PIN), isrCh1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(CH2_PIN), isrCh2, CHANGE);
  attachInterrupt(digitalPinToInterrupt(CH3_PIN), isrCh3, CHANGE);
  attachInterrupt(digitalPinToInterrupt(CH4_PIN), isrCh4, CHANGE);
  attachInterrupt(digitalPinToInterrupt(CH5_PIN), isrCh5, CHANGE);
  attachInterrupt(digitalPinToInterrupt(CH6_PIN), isrCh6, CHANGE);
  attachInterrupt(digitalPinToInterrupt(CH7_PIN), isrCh7, CHANGE);
  attachInterrupt(digitalPinToInterrupt(CH8_PIN), isrCh8, CHANGE);


  analogReadResolution(12);
  pinMode(SOIL_MOISTURE_PIN, INPUT);
  pinMode(PH_SENSOR_PIN, INPUT);


  // Attach ALL servos FIRST, then configure motor PWM frequency LAST.
  soilLiftServo.attach(SOIL_LIFT_SERVO_PIN);
  soilClawServo.attach(SOIL_CLAW_SERVO_PIN);
  soilAuxServo.attach(SOIL_AUX_SERVO_PIN);
  phRotateServo.attach(PH_POSITIONAL_SERVO_PIN);
  phContinuousServo.attach(PH_CONTINUOUS_SERVO_PIN);
  steerServo.attach(PIN_STEER_SERVO);


  // Set servo defaults
  soilLiftServo.writeMicroseconds(SOIL_STOP_US);
  soilAuxServo.writeMicroseconds(SOIL_AUX_STOP_US);
  soilClawServo.write(SOIL_CLOSED_POS);
  phRotateServo.write(PH_START_DEG);
  phContinuousServo.writeMicroseconds(PH_CONT_STOP);
  steerServo.write(steerDeg);


  // NOW configure motor PWM pins (after all servo attaches)
  pinMode(PIN_RPWM, OUTPUT);
  pinMode(PIN_LPWM, OUTPUT);
  analogWriteResolution(12);
  analogWriteFrequency(PIN_RPWM, PWM_FREQ_HZ);
  analogWriteFrequency(PIN_LPWM, PWM_FREQ_HZ);
  motorCoast();


  Serial.println("Combined DRIVE + SOIL + PH control started");
  Serial.println("CH5 high = DRIVE | middle = SOIL | low = PH");
  Serial.println("CH7 pressed down = save current mode sensor data to SD");
  Serial.println("Drive motor PWM: RPWM=36 LPWM=37");
  Serial.println("Drive steering servo: pin 33");
  Serial.println("Drive: CH1(pin7)=steering, CH3(pin5)=motor");
  Serial.println("CO2 sensor on Wire1: SDA=17, SCL=16");


  initSDCard();
  setupCO2Sensor();


  soilClawOpen = false;
}


// =========================
// LOOP
// =========================
void loop() {
  int ch1 = readRcChannelStable(0);  // steering
  int ch2 = readRcChannelStable(1);
  int ch3 = readRcChannelStable(2);  // motor
  int ch4 = readRcChannelStable(3);
  int ch5 = readRcChannelStable(4);  // mode
  int ch6 = readRcChannelStable(5);
  int ch7 = readRcChannelStable(6);
  int ch8 = readRcChannelStable(7);


  currentMode = decodeModeFromCH5(ch5, currentMode);


  readSoilSensor();
  readPHSensor();
  readCO2Sensor();


  int targetMotorPercent = 0;
  const char* phContState = "STOP";


  // =====================================================
  // MODE_SOIL
  // =====================================================
  if (currentMode == MODE_SOIL) {
    // Claw toggle on CH6 rising edge
    bool buttonPressed = (ch6 != -1 && ch6 >= CH6_PRESSED_MIN);
    if (buttonPressed && !lastButtonPressed) {
      soilClawOpen = !soilClawOpen;
    }
    lastButtonPressed = buttonPressed;


    soilClawServo.write(soilClawOpen ? SOIL_OPEN_POS : SOIL_CLOSED_POS);


    // Lift servo
    int soilLiftCommand = SOIL_STOP_US;
    if (ch3 != -1) {
      if (ch3 >= CH3_UP_MIN) soilLiftCommand = SOIL_UP_US;
      else if (ch3 <= CH3_DOWN_MAX) soilLiftCommand = SOIL_DOWN_US;
    }
    soilLiftServo.writeMicroseconds(soilLiftCommand);


    // Aux servo
    int soilAuxCommand = SOIL_AUX_STOP_US;
    if (ch2 != -1) {
      if (ch2 >= CH2_UP_MIN) soilAuxCommand = SOIL_AUX_DIR1_US;
      else if (ch2 <= CH2_DOWN_MAX) soilAuxCommand = SOIL_AUX_DIR2_US;
    }
    soilAuxServo.writeMicroseconds(soilAuxCommand);


    // Park non-soil actuators
    phRotateServo.write(PH_START_DEG);
    phContinuousServo.writeMicroseconds(PH_CONT_STOP);
    motorCoast();
    appliedMotorPercent = 0;
    steerDeg = (SERVO_OUT_MIN_DEG + SERVO_OUT_MAX_DEG) / 2;
    steerServo.write(steerDeg);
  }
  // =====================================================
  // MODE_PH
  // =====================================================
  else if (currentMode == MODE_PH) {
    lastButtonPressed = false;


    bool phPresetPressed = (ch6 != -1 && ch6 >= CH6_PRESSED_MIN);
    if (phPresetPressed) {
      phPositionalDeg = PH_PRESET_DEG;
    } else if (ch1 != -1) {
      phPositionalDeg = pulseToPhDeg(ch1);
    }
    phRotateServo.write(phPositionalDeg);


    if (ch8 != -1) {
      if (ch8 < CH8_LOW_THRESHOLD) {
        phContinuousServo.writeMicroseconds(PH_CONT_ONE);
        phContState = "DIR1";
      } else if (ch8 > CH8_HIGH_THRESHOLD) {
        phContinuousServo.writeMicroseconds(PH_CONT_TWO);
        phContState = "DIR2";
      } else {
        phContinuousServo.writeMicroseconds(PH_CONT_STOP);
        phContState = "STOP";
      }
    } else {
      phContinuousServo.writeMicroseconds(PH_CONT_STOP);
      phContState = "NO SIGNAL";
    }


    // Park non-PH actuators
    soilLiftServo.writeMicroseconds(SOIL_STOP_US);
    soilAuxServo.writeMicroseconds(SOIL_AUX_STOP_US);
    soilClawServo.write(soilClawOpen ? SOIL_OPEN_POS : SOIL_CLOSED_POS);
    motorCoast();
    appliedMotorPercent = 0;
    steerDeg = (SERVO_OUT_MIN_DEG + SERVO_OUT_MAX_DEG) / 2;
    steerServo.write(steerDeg);
  }
  // =====================================================
  // MODE_DRIVE
  // =====================================================
  else if (currentMode == MODE_DRIVE) {
    lastButtonPressed = false;


    // Park non-drive actuators
    soilLiftServo.writeMicroseconds(SOIL_STOP_US);
    soilAuxServo.writeMicroseconds(SOIL_AUX_STOP_US);
    soilClawServo.write(soilClawOpen ? SOIL_OPEN_POS : SOIL_CLOSED_POS);
    phRotateServo.write(PH_START_DEG);
    phContinuousServo.writeMicroseconds(PH_CONT_STOP);


    // Motor on CH3
    if (ch3 != -1) {
      targetMotorPercent = pulseToMotorPercent(ch3);
      targetMotorPercent = applyMinStart(targetMotorPercent);
      appliedMotorPercent = slewToward(appliedMotorPercent, targetMotorPercent, SLEW_STEP_PERCENT);
      motorSetPercent(appliedMotorPercent);
    } else {
      targetMotorPercent = 0;
      appliedMotorPercent = 0;
      motorCoast();
    }


    // Steering on CH1 (restored from working code)
    if (ch1 != -1) {
      steerDeg = pulseToSteerDeg(ch1);
    } else {
      steerDeg = (SERVO_OUT_MIN_DEG + SERVO_OUT_MAX_DEG) / 2;
    }
    steerServo.write(steerDeg);


    phContState = "DISABLED";
  }
  // =====================================================
  // MODE_UNKNOWN fallback
  // =====================================================
  else {
    lastButtonPressed = false;
    soilLiftServo.writeMicroseconds(SOIL_STOP_US);
    soilAuxServo.writeMicroseconds(SOIL_AUX_STOP_US);
    soilClawServo.write(SOIL_CLOSED_POS);
    phRotateServo.write(PH_START_DEG);
    phContinuousServo.writeMicroseconds(PH_CONT_STOP);
    motorCoast();
    appliedMotorPercent = 0;
    steerDeg = (SERVO_OUT_MIN_DEG + SERVO_OUT_MAX_DEG) / 2;
    steerServo.write(steerDeg);
  }


  // SD save on CH7 rising edge
  bool ch7Pressed = isCH7SavePressed(ch7);
  if (ch7Pressed && !lastCH7Pressed) {
    appendModeLog(currentMode);
  }
  lastCH7Pressed = ch7Pressed;


  // Debug print
  if (millis() - lastPrint >= PRINT_INTERVAL_MS) {
    lastPrint = millis();


    Serial.print("Mode: ");
    Serial.print(modeToString(currentMode));


    Serial.print(" | MotorTarget: ");
    Serial.print(targetMotorPercent);
    Serial.print("%");


    Serial.print(" | MotorApplied: ");
    Serial.print(appliedMotorPercent);
    Serial.print("%");


    Serial.print(" | Steer: ");
    Serial.print(steerDeg);


    Serial.print(" | CH1: ");
    Serial.print(ch1);
    Serial.print(" CH3: ");
    Serial.print(ch3);
    Serial.print(" CH5: ");
    Serial.print(ch5);


    Serial.print(" | CH3seen:");
    Serial.print(rcSeen[2] ? "Y" : "N");
    Serial.print(" age:");
    Serial.print(micros() - rcLastUpdateUs[2]);
    Serial.print("us");


    Serial.print(" | dir:");
    Serial.println(lastMotorDir);
  }
}



