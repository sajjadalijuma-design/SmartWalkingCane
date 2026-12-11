#include <Wire.h>
#include <DHT.h>
#include <math.h>
#include <SoftwareSerial.h> 

// PIN CONFIGURATION
#define TRIG_PIN 2
#define ECHO_PIN 3
#define BUZZER_PIN 4
#define BUTTON_PIN 5
#define RED_PIN 6
#define DHT_PIN 7
#define GREEN_PIN 9
#define BLUE_PIN 10
#define DARK_LED_PIN 13
#define WATER_PIN A0
#define LDR_PIN A1
#define GAS_PIN A2
#define VIBRATION_PIN 11

// Sensor CONFIGURATION
#define DHT_TYPE DHT22
#define MPU_ADDRESS 0x68

DHT dht(DHT_PIN, DHT_TYPE);
SoftwareSerial link(12, 8);

// THRESHOLDS

// Ultrasonic Thresholds
const int OBSTACLE_WARNING = 150;  // in cm
const int OBSTACLE_DANGER = 100;  // in cm

// High Temp Threshold
const float HIGH_TEMPERATURE = 35.0;  // in deg C

// Water, Gas and LDR Threshold
const int WATER_THRESHOLD = 400;
const int GAS_THRESHOLD = 400;
const int DARK_THRESHOLD = 700;
const unsigned long GAS_WARMUP_MS = 30000;

// Fall detection thresholds
const float IMPACT_THRESHOLD = 2.5; // in g
const float TILT_THRESHOLD = 65.0; // in deg
const unsigned long TILT_DURATION = 2000;
const unsigned long IMPACT_TIMEOUT = 4000;

// TIMINGS FOR ALERTS 
const unsigned long DISTANCE_INTERVAL = 300;
const unsigned long DHT_INTERVAL = 2000;
const unsigned long ANALOG_INTERVAL = 50;
const unsigned long PRINT_INTERVAL = 1000;
const unsigned long DEBOUNCE_DELAY = 50;

// ALERT DEFINITIONS

// List of Alert Identifiers
enum AlertId : uint8_t {
  ALERT_EMERGENCY = 0,
  ALERT_FALL,
  ALERT_GAS,
  ALERT_OBSTACLE_DANGER,
  ALERT_WATER,
  ALERT_TEMP,
  ALERT_OBSTACLE_WARNING,
  ALERT_DARK,
  ALERT_COUNT
};

// No Alert Identifier which has the value 255
const uint8_t NO_ALERT = 0xFF;

// Create a bitmask for each alert, allowing to track multiple active alerts using individual bits
#define ALERT_BIT(id) ((uint8_t)(1 << (id)))

// Identifying 3 most critical alerts 
const uint8_t CRITICAL_MASK = ALERT_BIT(ALERT_EMERGENCY) | ALERT_BIT(ALERT_FALL) | ALERT_BIT(ALERT_GAS);

// When several alerts are active, each one will have the following duration for LED and buzzer
const unsigned long ALERT_SLOT_MS = 1500;
const unsigned long LED_FLASH_MS  = 250;

// Types of Buzzer Sounds
enum ToneMode : uint8_t {
  TONE_BEEP, // Plays one frequency repeatedly, switching between ON and OFF
  TONE_ALTERNATE, // Alternates between 2 different frequencies
  TONE_SWEEP // Gradually changes the frequency from Frequency A to Frequency B
};

// AlertProfile Structure
struct AlertProfile {
  const char* name;
  uint8_t r, g, b; // Main LED Colour
  uint8_t r2, g2, b2; // Second colour, that is only used when flash is true
  bool flash; // Alternate between colour 1 and colour 2
  uint16_t freqA, freqB; // First and Second buzzer frequency
  uint16_t onMs, offMs; // How long the buzzer stays on or off
  ToneMode mode; // Buzzer sound pattern
};

// Defining LED and Buzzer Pattern for each alert
// name, colour1, colour2, flash, freqA, freqB, on, off, mode
AlertProfile profiles[ALERT_COUNT] = {
  {"EMERGENCY", 255, 0, 0, 0, 0, 255, true, 900, 1500, 300, 0, TONE_ALTERNATE},  // red/blue, siren
  {"FALL", 255, 0, 255, 0, 0, 0, true, 2000, 600, 800, 400, TONE_SWEEP},  // magenta flash, falling tone
  {"GAS", 255, 200, 0, 0, 0, 0, false, 2800, 0, 100, 100, TONE_BEEP},  // yellow, rapid high beeps
  {"OBSTACLE_DANGER", 255, 0, 0, 0, 0, 0, false, 2000,  0, 80, 150, TONE_BEEP},  // red, speeds up when closer
  {"WATER", 0, 0, 255, 0, 0, 0, false,  500,  900, 400, 400, TONE_SWEEP},  // blue, rising "bubble"
  {"HIGH_TEMP", 255, 60, 0, 0, 0, 0, false, 1200, 0, 700, 700, TONE_BEEP},  // orange, long slow beeps
  {"OBSTACLE_WARNING", 0, 255, 255, 0, 0, 0, false, 1500, 0, 100, 500, TONE_BEEP},  // cyan, slow short beeps
  {"DARK", 255, 255, 255, 0, 0, 0, false, 0, 0, 1, 1, TONE_BEEP}   // white, silent
};

// VIBRATION PATTERNS
struct VibPattern {
  uint16_t t[6];
  uint8_t  n;     // number of steps used
};

const VibPattern vibPatterns[ALERT_COUNT] = {
  {{600, 100, 0, 0, 0, 0}, 2},  // EMERGENCY: almost continuous
  {{150, 100, 150, 100, 150, 500}, 6},  // FALL: three quick pulses, pause
  {{100, 100, 0, 0, 0, 0}, 2},  // GAS: rapid pulses
  {{0, 0, 0, 0, 0, 0}, 0},  // OBSTACLE_DANGER: handled separately (follows buzzer)
  {{400, 150, 150, 600, 0, 0}, 4},  // WATER: long-short "bubble"
  {{800, 800, 0, 0, 0, 0}, 2},  // HIGH_TEMP: long slow pulses
  {{80, 700, 0, 0, 0, 0}, 2},  // OBSTACLE_WARNING: single light tap
  {{0, 0, 0, 0, 0, 0}, 0}   // DARK: no vibration
};

// SYSTEM VARIABLES

// Sensor readings
float temperature = 0.0;
int distance = 999;
int waterValue = 0;
int lightValue = 0;
int gasValue = 0;

// Sensor status
bool obstacleDetected = false;
bool dangerousObstacle = false;
bool waterDetected = false;
bool gasDetected = false;
bool darkEnvironment = false;
bool highTemperature = false;

// Emergency/Fall and MPU6050 status
bool emergencyMode = false;
bool fallDetected = false;
bool mpuConnected = false;
bool impactDetected = false;

// Timing variables
unsigned long impactTime = 0;
unsigned long tiltStartTime = 0;

unsigned long lastDHTRead = 0;
unsigned long lastDistanceRead = 0;
unsigned long lastAnalogRead = 0;
unsigned long lastPrint = 0;
unsigned long lastButtonTime = 0;

// Cloud Link
const unsigned long CLOUD_INTERVAL = 2000;
unsigned long lastCloudSend = 0;
uint8_t lastSentMask = 0;

// Button variables
bool buttonState = LOW;
bool lastButtonReading = LOW;

// System on/off (toggled by holding the button)
uint8_t ON_OFF_variable = 0;  // 0 = off, 1 = on
const unsigned long LONG_PRESS_MS = 3000;  // hold time to toggle on/off
unsigned long buttonPressStart = 0;
bool longPressHandled = false;

// Alert Display State
uint8_t activeMask = 0;
uint8_t lastMask = 0;
uint8_t currentAlert = NO_ALERT;
unsigned long slotStart = 0;
unsigned long patternStart = 0;
uint16_t currentFreq = 0;

// Function to set RGB
void setRGB(int red, int green, int blue) {
  analogWrite(RED_PIN, red);
  analogWrite(GREEN_PIN, green);
  analogWrite(BLUE_PIN, blue);
}

// FUNCTIONS TO READ SENSORS

// Read Ultrasonic Sensor
void readUltrasonic() {

  if (millis() - lastDistanceRead < DISTANCE_INTERVAL) return;
  lastDistanceRead = millis();

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 25000);   // 25 ms timeout (~4 m)

  distance = (duration == 0) ? 999 : (int)(duration * 0.0343 / 2);

  obstacleDetected  = (distance <= OBSTACLE_WARNING);
  dangerousObstacle = (distance <= OBSTACLE_DANGER);
}

// Read DHT22, Water, LDR and Gas Sensors
void readOtherSensors() {

  // DHT22 (every 2s)
  if (millis() - lastDHTRead >= DHT_INTERVAL) {
    lastDHTRead = millis();

    float newTemperature = dht.readTemperature();

    if (!isnan(newTemperature)) {
      temperature = newTemperature;
      highTemperature = (temperature > HIGH_TEMPERATURE);
    } else {
      Serial.println(F("DHT22 reading failed!"));
    }
  }

  // Analog sensors (every 50 ms)
  if (millis() - lastAnalogRead < ANALOG_INTERVAL) return;
  lastAnalogRead = millis();

  waterValue = analogRead(WATER_PIN);
  lightValue = analogRead(LDR_PIN);
  gasValue   = analogRead(GAS_PIN);

  waterDetected = (waterValue > WATER_THRESHOLD);

  // Ignore the gas sensor while it warms up
  gasDetected = (millis() >= GAS_WARMUP_MS) && (gasValue > GAS_THRESHOLD);

  // Dark = LOW light reading. Keep the LDR shielded from the RGB LED,
  // otherwise the white "dark" LED lights the LDR and the alert flickers.
  darkEnvironment = (lightValue < DARK_THRESHOLD);
  digitalWrite(DARK_LED_PIN, darkEnvironment ? HIGH : LOW);
}

// MPU6050 Fall Detection
void readAccelerometer() {

  if (!mpuConnected) return;

  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return;

  if (Wire.requestFrom((uint8_t)MPU_ADDRESS, (uint8_t)6) != 6) return;

  int16_t rawX = (int16_t)(((uint16_t)Wire.read() << 8) | (uint16_t)Wire.read());
  int16_t rawY = (int16_t)(((uint16_t)Wire.read() << 8) | (uint16_t)Wire.read());
  int16_t rawZ = (int16_t)(((uint16_t)Wire.read() << 8) | (uint16_t)Wire.read());

  float ax = rawX / 16384.0;
  float ay = rawY / 16384.0;
  float az = rawZ / 16384.0;

  float totalAcceleration = sqrt(ax * ax + ay * ay + az * az);
  float tiltAngle = atan2(sqrt(ax * ax + ay * ay), fabs(az)) * 180.0 / PI;

  // Sudden impact starts a 4 s window
  if (totalAcceleration > IMPACT_THRESHOLD) {
    impactDetected = true;
    impactTime = millis();
    tiltStartTime = 0;
  }

  if (!impactDetected) return;

  if (millis() - impactTime > IMPACT_TIMEOUT) {
    // Window expired without a sustained tilt
    impactDetected = false;
    tiltStartTime = 0;

  } else if (tiltAngle > TILT_THRESHOLD) {

    if (tiltStartTime == 0) tiltStartTime = millis();

    // Tilt must last 2 s after the impact
    if (millis() - tiltStartTime >= TILT_DURATION) {
      fallDetected = true;
      impactDetected = false;
      tiltStartTime = 0;
      Serial.println(F("*** POSSIBLE FALL DETECTED! ***"));
    }

  } else {
    tiltStartTime = 0;   // tilt returned to normal
  }
}

// Read Emergency Push Button
// Short press (< 3 s): toggle emergency / cancel alarm (only when system is ON)
// Long press (>= 3 s): toggle system ON/OFF
void readButton() {

  bool reading = digitalRead(BUTTON_PIN);

  if (reading != lastButtonReading) lastButtonTime = millis();

  if ((millis() - lastButtonTime) > DEBOUNCE_DELAY && reading != buttonState) {

    buttonState = reading;

    if (buttonState == HIGH) {
      // Button just pressed: start timing
      buttonPressStart = millis();
      longPressHandled = false;

    } else {
      // Button just released: if it wasn't a long press, treat it as a short press
      if (!longPressHandled && ON_OFF_variable == 1) {
        if (emergencyMode || fallDetected) {
          emergencyMode = false;
          fallDetected  = false;
          Serial.println(F("Emergency / fall alarm cancelled."));
        } else {
          emergencyMode = true;
          Serial.println(F("EMERGENCY ACTIVATED!"));
        }
      }
    }
  }

  // Still held: check for the 3 second long press (fires once per hold)
  if (buttonState == HIGH && !longPressHandled &&
      (millis() - buttonPressStart >= LONG_PRESS_MS)) {

    longPressHandled = true;
    ON_OFF_variable = !ON_OFF_variable;

    if (ON_OFF_variable == 1) {
      Serial.println(F("SYSTEM ON"));
    } else {
      Serial.println(F("SYSTEM OFF"));
      shutDownOutputs();
    }
  }

  lastButtonReading = reading;
}

// Turns every output off and clears alert state when the system is switched off
void shutDownOutputs() {
  emergencyMode = false;
  fallDetected  = false;
  impactDetected = false;
  tiltStartTime = 0;

  setRGB(0, 0, 0);
  stopTone();
  digitalWrite(VIBRATION_PIN, LOW);
  digitalWrite(DARK_LED_PIN, LOW);

  activeMask = 0;
  lastMask = 0;
  currentAlert = NO_ALERT;
}


// Identifying which alerts are currently active
uint8_t buildAlertMask() {
  uint8_t mask = 0;

  if (emergencyMode)                         
    mask |= ALERT_BIT(ALERT_EMERGENCY);
  if (fallDetected)                          
    mask |= ALERT_BIT(ALERT_FALL);
  if (gasDetected)                           
    mask |= ALERT_BIT(ALERT_GAS);
  if (dangerousObstacle)                     
    mask |= ALERT_BIT(ALERT_OBSTACLE_DANGER);
  if (waterDetected)                         
    mask |= ALERT_BIT(ALERT_WATER);
  if (highTemperature)                       
    mask |= ALERT_BIT(ALERT_TEMP);
  if (obstacleDetected && !dangerousObstacle) 
    mask |= ALERT_BIT(ALERT_OBSTACLE_WARNING);
  if (darkEnvironment)                       
    mask |= ALERT_BIT(ALERT_DARK);

  return mask;
}

// Decides which alert should be communicated to the user via the LED and Buzzer
uint8_t selectAlertToShow(uint8_t mask) {

  uint8_t pool = (mask & CRITICAL_MASK) ? (mask & CRITICAL_MASK) : mask;

  if (pool == 0) {
    currentAlert = NO_ALERT;
    return NO_ALERT;
  }

  unsigned long now = millis();

  bool currentValid = (currentAlert != NO_ALERT) && (pool & ALERT_BIT(currentAlert));

  if (!currentValid) {
    // Start with the highest-priority active alert
    for (uint8_t i = 0; i < ALERT_COUNT; i++) {
      if (pool & ALERT_BIT(i)) {
        currentAlert = i;
        break;
      }
    }
    slotStart = now;
    patternStart = now;

  } else if (now - slotStart >= ALERT_SLOT_MS) {
    // Move on to the next active alert (wraps around)
    slotStart = now;
    for (uint8_t i = 1; i < ALERT_COUNT; i++) {
      uint8_t candidate = (currentAlert + i) % ALERT_COUNT;
      if (pool & ALERT_BIT(candidate)) {
        currentAlert = candidate;
        patternStart = now;
        break;
      }
    }
  }

  return currentAlert;
}

// Controlling the RGB LED Behaviour 
void updateLED(uint8_t id) {

  if (id == NO_ALERT) {
    setRGB(0, 0, 0);
    return;
  }

  // Retrieving the alert configuration
  const AlertProfile &p = profiles[id];

  if (p.flash && ((millis() / LED_FLASH_MS) % 2 == 1)) {
    setRGB(p.r2, p.g2, p.b2);
  } else {
    setRGB(p.r, p.g, p.b);
  }
}

// Controlling the Buzzer
void playTone(uint16_t freq) {
  if (freq != currentFreq) {
    tone(BUZZER_PIN, freq);
    currentFreq = freq;
  }
}

// Stops the buzzer from producing sound
void stopTone() {
  if (currentFreq != 0) {
    noTone(BUZZER_PIN);
    currentFreq = 0;
  }
}

// Controlling when the buzzer should beep, stop, aternate bet frequencies or change it's pitch
void updateBuzzer(uint8_t id) {

  if (id == NO_ALERT || profiles[id].freqA == 0) {
    stopTone();
    return;
  }

  // Parking-sensor effect: the closer the obstacle, the faster the beeps
  if (id == ALERT_OBSTACLE_DANGER) {
    profiles[id].offMs = constrain(map(distance, 0, OBSTACLE_DANGER, 40, 300), 40, 300);
  }

  const AlertProfile &p = profiles[id];

  unsigned long period = p.onMs + p.offMs;
  if (period == 0) period = 1;

  unsigned long elapsed = millis() - patternStart;
  unsigned long phase   = elapsed % period;

  if (phase >= p.onMs) {
    stopTone();
    return;
  }

  uint16_t freq = p.freqA;

  if (p.mode == TONE_ALTERNATE) {
    freq = (((elapsed / period) % 2) == 0) ? p.freqA : p.freqB;

  } else if (p.mode == TONE_SWEEP) {
    long span = (long)p.freqB - (long)p.freqA;
    freq = (uint16_t)((long)p.freqA + span * (long)phase / (long)p.onMs);
  }

  playTone(freq);
}

// Controls the vibration motor. Only vibrates when the buzzer would be sounding.
void updateVibration(uint8_t id) {

  // No alert, or a silent alert (e.g. DARK) -> no vibration
  if (id == NO_ALERT || profiles[id].freqA == 0) {
    digitalWrite(VIBRATION_PIN, LOW);
    return;
  }

  unsigned long elapsed = millis() - patternStart;
  bool on = false;

  if (id == ALERT_OBSTACLE_DANGER) {
    // Same timing as the buzzer: vibrates faster the closer the obstacle is
    const AlertProfile &p = profiles[id];
    unsigned long period = p.onMs + p.offMs;
    if (period == 0) period = 1;
    on = (elapsed % period) < p.onMs;

  } else {
    const VibPattern &v = vibPatterns[id];

    unsigned long total = 0;
    for (uint8_t i = 0; i < v.n; i++) total += v.t[i];

    if (total > 0) {
      unsigned long phase = elapsed % total;
      for (uint8_t i = 0; i < v.n; i++) {
        if (phase < v.t[i]) {
          on = (i % 2 == 0);   // even steps = ON, odd steps = OFF
          break;
        }
        phase -= v.t[i];
      }
    }
  }

  digitalWrite(VIBRATION_PIN, on ? HIGH : LOW);
}

// Checks which alerts are active display active alerts and selects which alert should be handled first and updates the LED and buzzer accordingly
void updateAlerts() {

  activeMask = buildAlertMask();

  // Print the full list of active alerts whenever it changes
  if (activeMask != lastMask) {
    printActiveAlerts(activeMask);
    lastMask = activeMask;
  }

  uint8_t id = selectAlertToShow(activeMask);

  updateLED(id);
  updateBuzzer(id);
  updateVibration(id);
}

// Print Active Alerts in Serial Monitor
void printActiveAlerts(uint8_t mask) {

  Serial.print(F("ACTIVE ALERTS: "));

  if (mask == 0) {
    Serial.println(F("none"));
    return;
  }

  bool first = true;

  for (uint8_t i = 0; i < ALERT_COUNT; i++) {
    if (mask & ALERT_BIT(i)) {
      if (!first) Serial.print(F(", "));
      Serial.print(profiles[i].name);
      first = false;
    }
  }

  Serial.println();
}

// Print Sensor Values in Serial Monitor
void printSensorValues() {

  if (millis() - lastPrint < PRINT_INTERVAL) return;
  lastPrint = millis();

  Serial.println(F("------------------------------"));

  Serial.print(F("Distance: "));    Serial.print(distance);      Serial.println(F(" cm"));
  Serial.print(F("Temperature: ")); Serial.print(temperature);   Serial.println(F(" C"));
  Serial.print(F("Water: "));       Serial.println(waterValue);
  Serial.print(F("Light: "));       Serial.println(lightValue);
  Serial.print(F("Gas: "));         Serial.print(gasValue);
  Serial.println(millis() < GAS_WARMUP_MS ? F(" (warming up)") : F(""));
  Serial.print(F("MPU6050: "));     Serial.println(mpuConnected ? F("CONNECTED") : F("NOT CONNECTED"));
  Serial.print(F("Emergency: "));   Serial.println(emergencyMode ? F("YES") : F("NO"));
  Serial.print(F("Possible fall: ")); Serial.println(fallDetected ? F("YES") : F("NO"));

  printActiveAlerts(activeMask);
}

// Send a status line to the MKR every 2 seconds, or immediately when an alert changes
void sendToCloud() {
  bool changed = (activeMask != lastSentMask);
  if (!changed && millis() - lastCloudSend < CLOUD_INTERVAL) return;
  lastCloudSend = millis();
  lastSentMask = activeMask;

  link.print(distance);       link.print(',');
  link.print(temperature, 1); link.print(',');
  link.print(waterValue);     link.print(',');
  link.print(lightValue);     link.print(',');
  link.print(gasValue);       link.print(',');
  link.println(activeMask);
}

// activate/Cancel alarm command coming back from the blynk app
void readCloudCommands() {
  while (link.available()) {
    char c = link.read();
    if (c == 'C') {
      emergencyMode = false;
      fallDetected  = false;
      Serial.println(F("Alarm cancelled from app."));
    } else if (c == 'E') {
      emergencyMode = true;
      Serial.println(F("Emergency activated from app."));
    }
  }
}

// SETUP

void setup() {

  Serial.begin(115200);
  link.begin(9600);

  // Extra LEDs for dark environments
  pinMode(DARK_LED_PIN, OUTPUT);
  digitalWrite(DARK_LED_PIN, LOW);

  // RGB LED pins
  pinMode(RED_PIN, OUTPUT);
  pinMode(GREEN_PIN, OUTPUT);
  pinMode(BLUE_PIN, OUTPUT);
  setRGB(0, 0, 0);

  // Ultrasonic sensor
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  // Buzzer
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  // Vibration Motor
  pinMode(VIBRATION_PIN, OUTPUT);
  digitalWrite(VIBRATION_PIN, LOW);

  // Emergency button
  pinMode(BUTTON_PIN, INPUT);

  // DHT22
  dht.begin();

  // Initialise I2C and setting a timeout of 3ms, preventing the program from getting stuck while connecting to the sensor
  Wire.begin();
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);  // never hang forever on a bad I2C bus
#endif

  // Initialise MPU6050
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(0x6B);  // Power management register
  Wire.write(0x00);  // Wake up MPU6050
  mpuConnected = (Wire.endTransmission() == 0);

  Serial.println(mpuConnected ? F("MPU6050 Connected!") : F("MPU6050 not detected!"));
  Serial.println(F("=============================="));
  Serial.println(F("SMART WALKING CANE STARTED"));
  Serial.println(F("Gas sensor warming up..."));
  Serial.println(F("=============================="));
}

// MAIN LOOP

void loop() {
  readButton();  // always running so you can switch it back on

  if (ON_OFF_variable == 0) return;

  readCloudCommands();
  readUltrasonic();
  readOtherSensors();
  readAccelerometer();
  updateAlerts();
  sendToCloud();
  printSensorValues();
}