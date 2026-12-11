// Identifying the Blynk Project Template and authenticating the device with the Blynk Cloud
#define BLYNK_TEMPLATE_ID "TMPL2lcVOP6QL"
#define BLYNK_TEMPLATE_NAME "Smart Walking Cane"
#define BLYNK_AUTH_TOKEN "xCPkRR4qcczkC01Fj9BJGVYeeztETSIV"

// Load WiFinetworking for MKR1010 and connect it to Blynk
#include <WiFiNINA.h>
#include <BlynkSimpleWiFiNINA.h>

// Store the WiFi network name and password used
char ssid[] = "SJ";
char pass[] = "11111111";

// Assigning bit indices to each alert to match the Uno's AlertId bitmask
enum { A_EMERGENCY = 0, A_FALL, A_GAS, A_OBS_DANGER, A_WATER, A_TEMP, A_OBS_WARN, A_DARK, A_COUNT };

// Storing readable names of all possible alerts
const char* ALERT_NAMES[A_COUNT] = {
  "EMERGENCY", "FALL", "GAS", "OBSTACLE DANGER", "WATER", "HIGH TEMP", "OBSTACLE WARNING", "DARK"
};

// Storing the event codes used by Blynk.
const char* EVENT_CODES[A_COUNT] = {
  "emergency", "fall_detected", "gas_alert", "obstacle_danger", "water_detected", "high_temp", nullptr, nullptr
};

// Storing the actual messages that will appear in the Notifications
const char* EVENT_TEXT[A_COUNT] = {
  "Emergency button pressed!", "Possible fall detected!", "Gas detected!", "Obstacle very close!",
  "Water detected!", "High temperature!", "", ""
};

uint8_t lastMask = 0;
char lineBuf[64];
uint8_t lineLen = 0;

// Takes the info received from Uno, separates the sensor readings and sends them to Blynk
void handleLine(char* line) {
  // Creating the array that will store the 6 separate values as text
  char* tok[6];
  
  // Creating a counter that will start at 0 that will count how many values have been separated
  uint8_t n = 0;
  
  // Separating the incoming info wherever it finds a comma sign
  for (char* t = strtok(line, ","); t != NULL && n < 6; t = strtok(NULL, ",")) tok[n++] = t;
  
  // Ignore an incomplete line
  if (n < 6) return;

  // Conversion to integer/float
  int dist = atoi(tok[0]);
  float temp = atof(tok[1]);
  int water = atoi(tok[2]);
  int light = atoi(tok[3]);
  int gas = atoi(tok[4]);
  uint8_t mask = (uint8_t)atoi(tok[5]);

  // Sending sensor readings to Blynk
  Blynk.virtualWrite(V0, constrain(dist, 0, 400));
  Blynk.virtualWrite(V1, temp);
  Blynk.virtualWrite(V2, water);
  Blynk.virtualWrite(V3, light);
  Blynk.virtualWrite(V4, gas);

  // Creating an empty text variable that will store the names of active alerts
  char text[96] = "";
  
  // Checking all 8 possible alerts if they are active and adding them to text
  for (uint8_t i = 0; i < A_COUNT; i++) {
    if (mask & (1 << i)) {
      if (text[0]) strcat(text, ", ");
      strcat(text, ALERT_NAMES[i]);
    }
  }

  // If no alerts, displays the message "All clear"
  if (!text[0]) strcpy(text, "All clear");
  
  // Send the alert message to Blynk through V5
  Blynk.virtualWrite(V5, text);

  // Turning the LEDs on/off based on existence of an emergency, fall or gas
  Blynk.virtualWrite(V6, (mask & (1 << A_EMERGENCY)) ? 255 : 0);
  Blynk.virtualWrite(V7, (mask & (1 << A_FALL)) ? 255 : 0);
  Blynk.virtualWrite(V8, (mask & (1 << A_GAS)) ? 255 : 0);

  // Push notifications only for alerts that just turned ON 
  // Checking which alerts have become active compared to the previous reading
  uint8_t rising = mask & ~lastMask;
  
  // Checking all 8 possible alerts and if they have a notification event code then send a push notification
  for (uint8_t i = 0; i < A_COUNT; i++) {
    if ((rising & (1 << i)) && EVENT_CODES[i] != nullptr) {
      Blynk.logEvent(EVENT_CODES[i], EVENT_TEXT[i]);
    }
  }
  // Updates the previous alert info so the program can identify new alerts
  lastMask = mask;
}

// Receives info sent by Arduino Uno and passes it to handleLine()
void readUno() {
  // Ensuring that info is available
  while (Serial1.available()) {
    char c = Serial1.read();
    if (c == '\n') {
      lineBuf[lineLen] = 0;
      if (lineLen > 0) handleLine(lineBuf);
      lineLen = 0;
    } else if (c != '\r' && lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    }
  }
}

// Emergency Activate/Cancel in Blynk
BLYNK_WRITE(V9) {
  Serial1.println(param.asInt() ? "E" : "C");
}

void setup() {
  Serial.begin(115200);
  
  // Serial communication with Arduino Uno
  Serial1.begin(9600); 
  
  // Connecting the board to a network and log into Blynk Cloud
  Blynk.begin(BLYNK_AUTH_TOKEN, ssid, pass);
}

void loop() {
  Blynk.run();
  readUno();
}