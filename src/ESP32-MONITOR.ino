/*
  ================================================================
       MECHCIRCUITS ESP32-C3 ENVIRONMENT MONITOR  (updated)
  ================================================================

  MCU:      ESP32-C3 WROOM-02
  SENSORS:  Senseair S8 (CO2), SHT30 (Temp/Hum), SGP40 (VOC Index)
  DISPLAY:  16x2 I2C LCD with PCF8574 backpack

  I2C:      SDA = GPIO4, SCL = GPIO5
  S8 UART:  ESP32 RX = GPIO6, ESP32 TX = GPIO7
  LED:      GPIO3 -> LED -> resistor -> GND
  BUTTON:   GPIO10 -> button -> 3.3V

  WiFi Setup AP:  SSID = ESP32-Setup, Password = 12345678, IP = 192.168.4.1

  CHANGES IN THIS VERSION:
    - WiFi.mode(WIFI_STA) is called BEFORE server.begin()
      (starts the TCP/IP stack; fixes reboot loop on "Starting...")
    - Extra Serial "[BOOT]" messages so you can see which step is running
    - Arduino IDE: Tools -> USB CDC On Boot -> Enabled, baud 115200
    - ESP32 keeps its own WiFi (MechCircuits-Monitor) ON after setup
    - Phone page /custom: add birthdays + events, shown on the LCD on their date
    - Time can be synced from the phone when there is no internet
  ================================================================
*/

#include <Arduino.h>

#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <DNSServer.h>
#include <time.h>
#include <sys/time.h>

#include <LiquidCrystal_I2C.h>
#include <Adafruit_SHT31.h>

#include <SensirionI2CSgp40.h>
#include <SensirionGasIndexAlgorithm.h>


// ================================================================
// PIN DEFINITIONS
// ================================================================

#define I2C_SDA             4
#define I2C_SCL             5

#define S8_RX_PIN           6
#define S8_TX_PIN           7

#define STATUS_LED_PIN      3
#define SETUP_BUTTON_PIN    10


// ================================================================
// WIFI SETUP
// ================================================================

const char* SETUP_AP_NAME = "ESP32-Setup";
const char* SETUP_AP_PASSWORD = "12345678";

IPAddress setupIP(192, 168, 4, 1);
IPAddress setupGateway(192, 168, 4, 1);
IPAddress setupSubnet(255, 255, 255, 0);

// Access point that stays ON after setup
// Connect phone to it, then open http://192.168.4.1
const char* CONTROL_AP_NAME = "MechCircuits-Monitor";
const char* CONTROL_AP_PASSWORD = "12345678";

bool controlAPRunning = false;


// ================================================================
// NTP
// ================================================================

const long GMT_OFFSET_SECONDS = 19800;   // India UTC+5:30
const int DAYLIGHT_OFFSET_SECONDS = 0;


// ================================================================
// OBJECTS
// ================================================================

WebServer server(80);
DNSServer dnsServer;
Preferences preferences;

HardwareSerial S8Serial(1);

Adafruit_SHT31 sht30 = Adafruit_SHT31();

SensirionI2CSgp40 sgp40;
GasIndexAlgorithmParams vocAlgorithm;


// ================================================================
// LCD
// ================================================================

LiquidCrystal_I2C* lcd = nullptr;
uint8_t lcdAddress = 0;
bool lcdAvailable = false;


// ================================================================
// SENSOR VARIABLES
// ================================================================

uint16_t co2ppm = 0;

float temperature = NAN;
float humidity = NAN;

int32_t vocIndex = 0;

bool s8OK = false;
bool sht30OK = false;
bool sgp40OK = false;


// ================================================================
// TIMERS
// ================================================================

unsigned long lastSensorRead = 0;
const unsigned long SENSOR_INTERVAL = 3000;

unsigned long lastLCDUpdate = 0;
const unsigned long LCD_PAGE_INTERVAL = 3000;

uint8_t lcdPage = 0;


// ================================================================
// SETUP MODE
// ================================================================

bool setupMode = false;
bool setupClientDetected = false;
bool setupReceived = false;
bool pendingSetupExit = false;
unsigned long setupExitTime = 0;


// ================================================================
// BUTTON
// ================================================================

bool lastButtonState = LOW;
unsigned long lastButtonChange = 0;
const unsigned long BUTTON_DEBOUNCE = 80;


// ================================================================
// LED
// ================================================================

unsigned long lastLEDBlink = 0;
bool ledState = false;


// ================================================================
// WIFI STORAGE
// ================================================================

const uint8_t MAX_WIFI_NETWORKS = 5;

String wifiSSID[MAX_WIFI_NETWORKS];
String wifiPASS[MAX_WIFI_NETWORKS];

uint8_t wifiCount = 0;


// ================================================================
// WIFI CONNECTION STATE
// ================================================================

bool wifiConnected = false;
bool wifiConnecting = false;

uint8_t currentWiFiIndex = 0;

unsigned long wifiAttemptStart = 0;
unsigned long nextWiFiRetry = 0;

const unsigned long WIFI_ATTEMPT_TIMEOUT = 10000;
const unsigned long WIFI_RETRY_INTERVAL = 30000;


// ================================================================
// TIME
// ================================================================

bool timeConfigured = false;


// ================================================================
// EVENTS / BIRTHDAYS
// ================================================================

const uint8_t MAX_EVENTS = 10;

struct EventItem
{
  uint8_t type;      // 0 = birthday, 1 = event
  uint8_t day;
  uint8_t month;
  uint16_t year;     // 0 = repeats every year
  char text[17];
};

EventItem events[MAX_EVENTS];

uint8_t eventCount = 0;

Preferences eventPrefs;


// ================================================================
// LCD SETUP MESSAGE STATE
// ================================================================

enum SetupLCDState
{
  SETUP_LCD_WAITING,
  SETUP_LCD_CONNECTED,
  SETUP_LCD_RECEIVED
};

SetupLCDState setupLCDState = SETUP_LCD_WAITING;


// ================================================================
// FUNCTION DECLARATIONS
// ================================================================

void initializeLCD();
void lcdClear();
void lcdLine(uint8_t row, const String& text);
void showSetupWaitingLCD();
void showSetupConnectedLCD();
void showSetupReceivedLCD();
void updateSetupLCD();
void updateNormalLCD();
void readSensors();
bool readS8(uint16_t& co2);
uint16_t modbusCRC16(const uint8_t* data, uint8_t length);
void startSetupAP();
void stopSetupAP();
void handleSetupButton();
void handleSetupClientDetection();
void loadWiFiNetworks();
void saveWiFiNetworks();
void clearWiFiNetworks();
void startWiFiConnection();
void beginCurrentWiFiAttempt();
void handleWiFiConnection();
void configureNTP();
String getTimeString();
String getDateString();
String getDayString();
String htmlEscape(const String& input);
String getNearbySSIDsHTML();
void handleRoot();
void handleDashboard();
void handleSaveWiFi();
void handleNotFound();
void updateStatusLED();
void printSystemStatus();
void startControlAP();
bool getTodayTime(struct tm& t);
void loadEvents();
void saveEvents();
uint8_t findTodayEvents(uint8_t* indexes);
void redirectToCustom(const char* msg);
void handleCustom();
void handleAddEvent();
void handleDeleteEvent();
void handleSetTime();


// ================================================================
// SETUP
// ================================================================

void setup()
{
  Serial.begin(115200);

  delay(1000);   // gives USB CDC time to connect so early messages are visible

  Serial.println();
  Serial.println("======================================");
  Serial.println(" MECHCIRCUITS ENVIRONMENT MONITOR");
  Serial.println("======================================");


  // --------------------------------------------------------------
  // GPIO
  // --------------------------------------------------------------

  Serial.println("[BOOT] GPIO");

  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, LOW);

  pinMode(SETUP_BUTTON_PIN, INPUT_PULLDOWN);


  // --------------------------------------------------------------
  // I2C
  // --------------------------------------------------------------

  Serial.println("[BOOT] I2C");

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);


  // --------------------------------------------------------------
  // LCD
  // --------------------------------------------------------------

  Serial.println("[BOOT] LCD");

  initializeLCD();

  if (lcdAvailable)
  {
    lcdClear();

    lcdLine(0, "ESP32 Monitor");
    lcdLine(1, "Starting...");

    delay(800);
  }


  // --------------------------------------------------------------
  // PREFERENCES
  // --------------------------------------------------------------

  Serial.println("[BOOT] Preferences");

  preferences.begin("wifi-config", false);

  loadWiFiNetworks();

  eventPrefs.begin("events", false);

  loadEvents();


  // --------------------------------------------------------------
  // S8 UART
  // --------------------------------------------------------------

  Serial.println("[BOOT] S8 UART");

  S8Serial.begin(9600, SERIAL_8N1, S8_RX_PIN, S8_TX_PIN);


  // --------------------------------------------------------------
  // SHT30
  // --------------------------------------------------------------

  Serial.println("[BOOT] SHT30");

  sht30OK = sht30.begin(0x44);

  Serial.print("SHT30: ");
  Serial.println(sht30OK ? "OK" : "NOT FOUND");


  // --------------------------------------------------------------
  // SGP40
  // --------------------------------------------------------------

  Serial.println("[BOOT] SGP40");

  sgp40.begin(Wire);

  uint16_t testResult = 0;
  uint16_t sgpError = sgp40.executeSelfTest(testResult);

  if (sgpError == 0 && testResult == 0xD400)
  {
    sgp40OK = true;
    Serial.println("SGP40: OK");
  }
  else
  {
    sgp40OK = false;

    Serial.print("SGP40 self-test error: ");
    Serial.print(sgpError);
    Serial.print(" result=0x");
    Serial.println(testResult, HEX);
  }


  // --------------------------------------------------------------
  // VOC ALGORITHM
  // --------------------------------------------------------------

  GasIndexAlgorithm_init(&vocAlgorithm, GasIndexAlgorithm_ALGORITHM_TYPE_VOC);


  // --------------------------------------------------------------
  // WEB SERVER
  // --------------------------------------------------------------

  Serial.println("[BOOT] Web server");

  // Initialise WiFi / TCP-IP stack BEFORE server.begin()
  // and start the always-on control access point
  startControlAP();

  server.on("/", HTTP_GET, handleRoot);
  server.on("/dashboard", HTTP_GET, handleDashboard);
  server.on("/save", HTTP_POST, handleSaveWiFi);

  server.on("/custom", HTTP_GET, handleCustom);
  server.on("/addevent", HTTP_POST, handleAddEvent);
  server.on("/delevent", HTTP_POST, handleDeleteEvent);
  server.on("/settime", HTTP_POST, handleSetTime);
  server.onNotFound(handleNotFound);

  server.begin();

  Serial.println("Web server started");


  // --------------------------------------------------------------
  // INITIAL SENSOR READ
  // --------------------------------------------------------------

  Serial.println("[BOOT] First sensor read");

  readSensors();


  // --------------------------------------------------------------
  // WIFI
  // --------------------------------------------------------------

  if (wifiCount > 0)
  {
    startWiFiConnection();
  }
  else
  {
    Serial.println("No WiFi networks saved.");
  }


  // --------------------------------------------------------------
  // SYSTEM STATUS
  // --------------------------------------------------------------

  printSystemStatus();

  Serial.println();
  Serial.println("System ready.");
}


// ================================================================
// LOOP
// ================================================================

void loop()
{
  server.handleClient();

  if (setupMode)
  {
    dnsServer.processNextRequest();
  }

  handleSetupButton();

  if (setupMode)
  {
    handleSetupClientDetection();
  }


  // --------------------------------------------------------------
  // SETUP EXIT AFTER SAVE
  // --------------------------------------------------------------

  if (setupMode && pendingSetupExit && millis() >= setupExitTime)
  {
    pendingSetupExit = false;

    stopSetupAP();

    startWiFiConnection();
  }


  // --------------------------------------------------------------
  // SENSOR READING (skipped during setup mode)
  // --------------------------------------------------------------

  if (!setupMode)
  {
    if (millis() - lastSensorRead >= SENSOR_INTERVAL)
    {
      lastSensorRead = millis();

      readSensors();
    }
  }


  // --------------------------------------------------------------
  // WIFI CONNECTION
  // --------------------------------------------------------------

  if (!setupMode)
  {
    handleWiFiConnection();
  }


  updateStatusLED();


  // --------------------------------------------------------------
  // LCD
  // --------------------------------------------------------------

  if (setupMode)
  {
    updateSetupLCD();
  }
  else
  {
    if (millis() - lastLCDUpdate >= LCD_PAGE_INTERVAL)
    {
      lastLCDUpdate = millis();

      updateNormalLCD();
    }
  }

  delay(5);
}


// ================================================================
// LCD INITIALIZATION
// ================================================================

void initializeLCD()
{
  uint8_t possibleAddresses[] = { 0x27, 0x3F };

  for (uint8_t i = 0; i < 2; i++)
  {
    uint8_t address = possibleAddresses[i];

    Wire.beginTransmission(address);

    uint8_t error = Wire.endTransmission();

    if (error == 0)
    {
      lcdAddress = address;

      lcd = new LiquidCrystal_I2C(lcdAddress, 16, 2);

      lcd->init();
      lcd->backlight();

      lcdAvailable = true;

      Serial.print("LCD found at 0x");
      Serial.println(lcdAddress, HEX);

      return;
    }
  }

  Serial.println("LCD not detected.");
}


// ================================================================
// LCD HELPERS
// ================================================================

void lcdClear()
{
  if (!lcdAvailable || lcd == nullptr)
    return;

  lcd->clear();
}


void lcdLine(uint8_t row, const String& text)
{
  if (!lcdAvailable || lcd == nullptr)
    return;

  lcd->setCursor(0, row);

  String output = text;

  if (output.length() > 16)
  {
    output = output.substring(0, 16);
  }

  while (output.length() < 16)
  {
    output += " ";
  }

  lcd->print(output);
}


// ================================================================
// SETUP LCD SCREENS
// ================================================================

void showSetupWaitingLCD()
{
  if (!lcdAvailable)
    return;

  lcdClear();

  lcdLine(0, "WiFi Connect");
  lcdLine(1, "IP:192.168.4.1");
}


void showSetupConnectedLCD()
{
  if (!lcdAvailable)
    return;

  lcdClear();

  lcdLine(0, "Successfully");
  lcdLine(1, "Setup Connected");
}


void showSetupReceivedLCD()
{
  if (!lcdAvailable)
    return;

  lcdClear();

  lcdLine(0, "WiFi Setting");
  lcdLine(1, "Received");
}


void updateSetupLCD()
{
  static SetupLCDState lastState = (SetupLCDState)255;

  if (setupLCDState == lastState)
    return;

  lastState = setupLCDState;

  switch (setupLCDState)
  {
    case SETUP_LCD_WAITING:
      showSetupWaitingLCD();
      break;

    case SETUP_LCD_CONNECTED:
      showSetupConnectedLCD();
      break;

    case SETUP_LCD_RECEIVED:
      showSetupReceivedLCD();
      break;
  }
}


// ================================================================
// NORMAL LCD
// ================================================================

void updateNormalLCD()
{
  if (!lcdAvailable)
    return;

  lcdClear();


  // Today's birthdays / events (needs valid time)
  uint8_t todayIdx[MAX_EVENTS];

  uint8_t todayCount = findTodayEvents(todayIdx);

  uint8_t basePages = wifiConnected ? 6 : 3;

  uint8_t totalPages = basePages + todayCount;

  if (lcdPage >= totalPages)
    lcdPage = 0;


  // SPECIAL PAGES: birthday / event
  if (lcdPage >= basePages)
  {
    EventItem& ev = events[todayIdx[lcdPage - basePages]];

    if (ev.type == 0)
    {
      lcdLine(0, "Happy Birthday!");
      lcdLine(1, String(ev.text));
    }
    else
    {
      lcdLine(0, "Event Today:");
      lcdLine(1, String(ev.text));
    }
  }


  // PAGE 0: CO2 + VOC
  else if (lcdPage == 0)
  {
    String line1 = "CO2: ";

    if (s8OK)
      line1 += String(co2ppm) + " ppm";
    else
      line1 += "---";

    String line2 = "VOC: ";

    if (sgp40OK)
      line2 += String(vocIndex);
    else
      line2 += "---";

    lcdLine(0, line1);
    lcdLine(1, line2);
  }


  // PAGE 1: TEMP + HUMIDITY
  else if (lcdPage == 1)
  {
    String line1 = "TEMP: ";

    if (sht30OK && !isnan(temperature))
      line1 += String(temperature, 1) + " C";
    else
      line1 += "---";

    String line2 = "HUM: ";

    if (sht30OK && !isnan(humidity))
      line2 += String(humidity, 1) + " %";
    else
      line2 += "---";

    lcdLine(0, line1);
    lcdLine(1, line2);
  }


  // PAGE 2: SENSOR STATUS
  else if (lcdPage == 2)
  {
    String line1 = "S8:";

    line1 += s8OK ? "OK " : "ERR";
    line1 += " SHT:";
    line1 += sht30OK ? "OK" : "ERR";

    lcdLine(0, line1);

    String line2 = "SGP40:";

    line2 += sgp40OK ? "OK" : "ERR";

    lcdLine(1, line2);
  }


  // PAGE 3: TIME
  else if (lcdPage == 3)
  {
    if (wifiConnected)
    {
      lcdLine(0, "TIME");
      lcdLine(1, getTimeString());
    }
    else
    {
      lcdLine(0, "WiFi Offline");
      lcdLine(1, "Sensors Running");
    }
  }


  // PAGE 4: DATE
  else if (lcdPage == 4)
  {
    if (wifiConnected)
    {
      lcdLine(0, getDayString());
      lcdLine(1, getDateString());
    }
    else
    {
      lcdLine(0, "WiFi Offline");
      lcdLine(1, "Sensors Running");
    }
  }


  // PAGE 5: WIFI STATUS
  else if (lcdPage == 5)
  {
    if (wifiConnected)
    {
      lcdLine(0, "WiFi Connected");
      lcdLine(1, WiFi.localIP().toString());
    }
    else
    {
      lcdLine(0, "WiFi Offline");
      lcdLine(1, "Sensors Running");
    }
  }


  // NEXT PAGE
  lcdPage++;

  if (lcdPage >= totalPages)
    lcdPage = 0;
}


// ================================================================
// SENSOR READING
// ================================================================

void readSensors()
{
  // --------------------------------------------------------------
  // SHT30
  // --------------------------------------------------------------

  if (sht30OK)
  {
    float t = sht30.readTemperature();
    float h = sht30.readHumidity();

    if (!isnan(t) && !isnan(h))
    {
      temperature = t;
      humidity = h;
    }
    else
    {
      Serial.println("SHT30 read failed.");
    }
  }


  // --------------------------------------------------------------
  // S8
  // --------------------------------------------------------------

  uint16_t newCO2 = 0;

  if (readS8(newCO2))
  {
    co2ppm = newCO2;
    s8OK = true;
  }
  else
  {
    s8OK = false;
  }


  // --------------------------------------------------------------
  // SGP40
  // --------------------------------------------------------------

  if (sgp40OK)
  {
    float rh = humidity;
    float temp = temperature;

    if (isnan(rh))
      rh = 50.0;

    if (isnan(temp))
      temp = 25.0;

    uint16_t rhTicks =
      (uint16_t)(constrain(rh, 0.0, 100.0) * 65535.0 / 100.0);

    uint16_t tTicks =
      (uint16_t)((constrain(temp, -45.0, 130.0) + 45.0) * 65535.0 / 175.0);

    uint16_t rawSignal = 0;

    uint16_t error = sgp40.measureRawSignal(rhTicks, tTicks, rawSignal);

    if (error == 0)
    {
      int32_t calculatedIndex = 0;

      GasIndexAlgorithm_process(
        &vocAlgorithm,
        (int32_t)rawSignal,
        &calculatedIndex
      );

      vocIndex = calculatedIndex;
    }
    else
    {
      Serial.print("SGP40 measurement error: ");
      Serial.println(error);
    }
  }


  // --------------------------------------------------------------
  // SERIAL DEBUG
  // --------------------------------------------------------------

  Serial.print("CO2: ");

  if (s8OK)
    Serial.print(co2ppm);
  else
    Serial.print("ERROR");

  Serial.print(" ppm | TEMP: ");

  if (!isnan(temperature))
    Serial.print(temperature, 1);
  else
    Serial.print("ERROR");

  Serial.print(" C | HUM: ");

  if (!isnan(humidity))
    Serial.print(humidity, 1);
  else
    Serial.print("ERROR");

  Serial.print(" % | VOC: ");

  if (sgp40OK)
    Serial.println(vocIndex);
  else
    Serial.println("ERROR");
}


// ================================================================
// S8 CRC16
// ================================================================

uint16_t modbusCRC16(const uint8_t* data, uint8_t length)
{
  uint16_t crc = 0xFFFF;

  for (uint8_t i = 0; i < length; i++)
  {
    crc ^= data[i];

    for (uint8_t j = 0; j < 8; j++)
    {
      if (crc & 1)
      {
        crc >>= 1;
        crc ^= 0xA001;
      }
      else
      {
        crc >>= 1;
      }
    }
  }

  return crc;
}


// ================================================================
// READ S8
// ================================================================

bool readS8(uint16_t& co2)
{
  const uint8_t s8Request[8] =
  {
    0xFE, 0x04, 0x00, 0x00, 0x00, 0x04, 0xE5, 0xC6
  };

  uint8_t response[13];

  // Clear old UART data
  while (S8Serial.available())
  {
    S8Serial.read();
  }

  // Send request
  S8Serial.write(s8Request, sizeof(s8Request));
  S8Serial.flush();

  // Wait for response
  unsigned long start = millis();
  uint8_t index = 0;

  while (millis() - start < 500)
  {
    if (S8Serial.available())
    {
      response[index++] = S8Serial.read();

      if (index >= 13)
      {
        break;
      }
    }
  }

  // Validate length
  if (index != 13)
    return false;

  // Validate header
  if (response[0] != 0xFE)
    return false;

  if (response[1] != 0x04)
    return false;

  if (response[2] != 0x08)
    return false;

  // CRC
  uint16_t receivedCRC =
    ((uint16_t)response[12] << 8) | response[11];

  uint16_t calculatedCRC = modbusCRC16(response, 11);

  if (receivedCRC != calculatedCRC)
    return false;

  // CO2 value
  uint16_t measuredCO2 =
    ((uint16_t)response[9] << 8) | response[10];

  if (measuredCO2 < 1 || measuredCO2 > 5000)
    return false;

  co2 = measuredCO2;

  return true;
}


// ================================================================
// START SETUP AP
// ================================================================

void startSetupAP()
{
  if (setupMode)
    return;

  Serial.println();
  Serial.println("==============================");
  Serial.println("ENTERING WIFI SETUP MODE");
  Serial.println("==============================");

  setupMode = true;
  setupClientDetected = false;
  setupReceived = false;
  pendingSetupExit = false;

  setupLCDState = SETUP_LCD_WAITING;

  // Disconnect STA
  WiFi.disconnect(false, false);

  delay(100);

  // Stop the control AP (setup AP replaces it temporarily)
  if (controlAPRunning)
  {
    WiFi.softAPdisconnect(true);

    delay(100);
  }

  controlAPRunning = false;

  // AP + STA mode
  WiFi.mode(WIFI_AP_STA);

  // Fixed AP IP
  WiFi.softAPConfig(setupIP, setupGateway, setupSubnet);

  // Start AP
  bool apStarted = WiFi.softAP(SETUP_AP_NAME, SETUP_AP_PASSWORD);

  if (apStarted)
  {
    Serial.println("Setup AP started.");

    Serial.print("SSID: ");
    Serial.println(SETUP_AP_NAME);

    Serial.print("Password: ");
    Serial.println(SETUP_AP_PASSWORD);

    Serial.print("IP: ");
    Serial.println(WiFi.softAPIP());
  }
  else
  {
    Serial.println("ERROR: Setup AP failed.");
  }

  // DNS captive portal
  dnsServer.start(53, "*", setupIP);

  // Setup LCD
  showSetupWaitingLCD();

  // LED
  digitalWrite(STATUS_LED_PIN, HIGH);
}


// ================================================================
// STOP SETUP AP
// ================================================================

void stopSetupAP()
{
  Serial.println();
  Serial.println("Leaving WiFi setup mode...");

  dnsServer.stop();

  WiFi.softAPdisconnect(true);

  controlAPRunning = false;

  setupMode = false;
  setupClientDetected = false;
  setupReceived = false;

  digitalWrite(STATUS_LED_PIN, LOW);

  delay(200);
}


// ================================================================
// SETUP BUTTON
// ================================================================

void handleSetupButton()
{
  bool currentState = digitalRead(SETUP_BUTTON_PIN);

  // Debounce
  if (currentState != lastButtonState)
  {
    lastButtonChange = millis();
    lastButtonState = currentState;
  }

  if (millis() - lastButtonChange < BUTTON_DEBOUNCE)
  {
    return;
  }

  // Rising edge
  static bool previousStableState = LOW;

  if (currentState == HIGH && previousStableState == LOW)
  {
    /*
      Once setup mode is entered, pressing the button again does NOT
      exit setup mode. Setup stays active until WiFi credentials
      are submitted.
    */

    if (!setupMode)
    {
      startSetupAP();
    }
  }

  previousStableState = currentState;
}


// ================================================================
// SETUP CLIENT DETECTION
// ================================================================

void handleSetupClientDetection()
{
  if (!setupMode)
    return;

  if (setupClientDetected)
    return;

  int clients = WiFi.softAPgetStationNum();

  if (clients > 0)
  {
    setupClientDetected = true;

    setupLCDState = SETUP_LCD_CONNECTED;

    showSetupConnectedLCD();

    Serial.println();
    Serial.println("Setup device connected.");
  }
}


// ================================================================
// LOAD / SAVE / CLEAR WIFI NETWORKS
// ================================================================

void loadWiFiNetworks()
{
  wifiCount = preferences.getUChar("count", 0);

  if (wifiCount > MAX_WIFI_NETWORKS)
  {
    wifiCount = MAX_WIFI_NETWORKS;
  }

  for (uint8_t i = 0; i < wifiCount; i++)
  {
    String ssidKey = "ssid" + String(i);
    String passKey = "pass" + String(i);

    wifiSSID[i] = preferences.getString(ssidKey.c_str(), "");
    wifiPASS[i] = preferences.getString(passKey.c_str(), "");
  }

  Serial.print("Saved WiFi networks: ");
  Serial.println(wifiCount);
}


void saveWiFiNetworks()
{
  preferences.clear();

  preferences.putUChar("count", wifiCount);

  for (uint8_t i = 0; i < wifiCount; i++)
  {
    String ssidKey = "ssid" + String(i);
    String passKey = "pass" + String(i);

    preferences.putString(ssidKey.c_str(), wifiSSID[i]);
    preferences.putString(passKey.c_str(), wifiPASS[i]);
  }

  Serial.println("WiFi networks saved.");
}


void clearWiFiNetworks()
{
  preferences.clear();

  wifiCount = 0;

  for (uint8_t i = 0; i < MAX_WIFI_NETWORKS; i++)
  {
    wifiSSID[i] = "";
    wifiPASS[i] = "";
  }
}


// ================================================================
// WIFI CONNECTION
// ================================================================

void startWiFiConnection()
{
  if (setupMode)
    return;

  wifiConnected = false;
  wifiConnecting = false;
  timeConfigured = false;

  if (wifiCount == 0)
  {
    Serial.println("No saved WiFi.");
    return;
  }

  startControlAP();   // keeps AP on + STA for the router

  WiFi.setAutoReconnect(false);

  currentWiFiIndex = 0;

  beginCurrentWiFiAttempt();
}


void beginCurrentWiFiAttempt()
{
  if (currentWiFiIndex >= wifiCount)
  {
    wifiConnecting = false;
    wifiConnected = false;

    nextWiFiRetry = millis() + WIFI_RETRY_INTERVAL;

    Serial.println("All saved WiFi networks failed.");

    return;
  }

  Serial.println();
  Serial.print("Connecting to: ");
  Serial.println(wifiSSID[currentWiFiIndex]);

  WiFi.disconnect(false, false);

  delay(50);

  WiFi.begin(
    wifiSSID[currentWiFiIndex].c_str(),
    wifiPASS[currentWiFiIndex].c_str()
  );

  wifiAttemptStart = millis();

  wifiConnecting = true;
}


void handleWiFiConnection()
{
  if (setupMode)
    return;

  wl_status_t status = WiFi.status();

  // --------------------------------------------------------------
  // CONNECTED
  // --------------------------------------------------------------

  if (status == WL_CONNECTED)
  {
    if (!wifiConnected)
    {
      wifiConnected = true;
      wifiConnecting = false;
      timeConfigured = false;

      Serial.println();
      Serial.println("==============================");
      Serial.println("WIFI CONNECTED");
      Serial.print("IP: ");
      Serial.println(WiFi.localIP());
      Serial.println("==============================");

      configureNTP();
    }

    return;
  }

  // --------------------------------------------------------------
  // CONNECTION LOST
  // --------------------------------------------------------------

  if (wifiConnected)
  {
    wifiConnected = false;
    timeConfigured = false;

    Serial.println("WiFi disconnected.");

    nextWiFiRetry = millis() + 5000;

    return;
  }

  // --------------------------------------------------------------
  // CURRENT ATTEMPT
  // --------------------------------------------------------------

  if (wifiConnecting)
  {
    if (millis() - wifiAttemptStart >= WIFI_ATTEMPT_TIMEOUT)
    {
      Serial.println("WiFi attempt timeout.");

      wifiConnecting = false;

      currentWiFiIndex++;

      if (currentWiFiIndex < wifiCount)
      {
        beginCurrentWiFiAttempt();
      }
      else
      {
        Serial.println("No WiFi available.");

        nextWiFiRetry = millis() + WIFI_RETRY_INTERVAL;
      }
    }

    return;
  }

  // --------------------------------------------------------------
  // RETRY (only if there are saved networks)
  // --------------------------------------------------------------

  if (wifiCount > 0 && millis() >= nextWiFiRetry)
  {
    currentWiFiIndex = 0;

    beginCurrentWiFiAttempt();
  }
}


// ================================================================
// NTP
// ================================================================

void configureNTP()
{
  configTime(
    GMT_OFFSET_SECONDS,
    DAYLIGHT_OFFSET_SECONDS,
    "pool.ntp.org",
    "time.nist.gov",
    "time.google.com"
  );

  Serial.println("NTP configured.");
}


String getTimeString()
{
  struct tm timeinfo;

  if (!getLocalTime(&timeinfo, 100))
  {
    return "--:--";
  }

  char buffer[17];

  strftime(buffer, sizeof(buffer), "%I:%M:%S %p", &timeinfo);

  return String(buffer);
}


String getDateString()
{
  struct tm timeinfo;

  if (!getLocalTime(&timeinfo, 100))
  {
    return "--/--/----";
  }

  char buffer[17];

  strftime(buffer, sizeof(buffer), "%d/%m/%Y", &timeinfo);

  return String(buffer);
}


String getDayString()
{
  struct tm timeinfo;

  if (!getLocalTime(&timeinfo, 100))
  {
    return "----------";
  }

  char buffer[17];

  strftime(buffer, sizeof(buffer), "%A", &timeinfo);

  return String(buffer);
}


// ================================================================
// HTML HELPERS
// ================================================================

String htmlEscape(const String& input)
{
  String output;

  output.reserve(input.length() + 20);

  for (size_t i = 0; i < input.length(); i++)
  {
    char c = input[i];

    switch (c)
    {
      case '&':
        output += "&amp;";
        break;

      case '<':
        output += "&lt;";
        break;

      case '>':
        output += "&gt;";
        break;

      case '"':
        output += "&quot;";
        break;

      case '\'':
        output += "&#39;";
        break;

      default:
        output += c;
        break;
    }
  }

  return output;
}


String getNearbySSIDsHTML()
{
  String html;

  int networkCount = WiFi.scanNetworks(false, true);

  if (networkCount <= 0)
  {
    html += "<option value=\"\">No networks found</option>";

    return html;
  }

  for (int i = 0; i < networkCount; i++)
  {
    String ssid = WiFi.SSID(i);

    if (ssid.length() == 0)
      continue;

    html += "<option value=\"";
    html += htmlEscape(ssid);
    html += "\">";
    html += htmlEscape(ssid);
    html += "</option>";
  }

  WiFi.scanDelete();

  return html;
}


// ================================================================
// ROOT PAGE (WiFi setup)
// ================================================================

void handleRoot()
{
  if (!setupMode)
  {
    handleDashboard();

    return;
  }

  String html;

  html.reserve(12000);

  html += R"rawliteral(
<!DOCTYPE html>
<html>
<head>

<meta name="viewport"
content="width=device-width,initial-scale=1">

<title>ESP32 WiFi Setup</title>

<style>

body
{
  font-family:Arial,sans-serif;
  background:#101820;
  color:#fff;
  margin:0;
  padding:20px;
}

.container
{
  max-width:600px;
  margin:auto;
}

.card
{
  background:#18242e;
  padding:20px;
  border-radius:16px;
  margin-bottom:18px;
  box-shadow:0 4px 20px rgba(0,0,0,.25);
}

h1
{
  margin-top:0;
}

label
{
  display:block;
  margin-top:15px;
  margin-bottom:6px;
  font-size:14px;
}

input,select
{
  width:100%;
  box-sizing:border-box;
  padding:12px;
  border-radius:8px;
  border:1px solid #455763;
  background:#0f171d;
  color:white;
  font-size:15px;
}

.wifi-card
{
  border:1px solid #354650;
  padding:15px;
  border-radius:12px;
  margin-bottom:12px;
}

.wifi-title
{
  font-weight:bold;
  margin-bottom:10px;
}

button
{
  border:0;
  border-radius:8px;
  padding:11px 15px;
  font-size:14px;
  cursor:pointer;
}

.add
{
  background:#1677ff;
  color:white;
  width:100%;
  margin-top:10px;
}

.remove
{
  background:transparent;
  color:#ff5555;
  padding:5px 0;
  margin-top:8px;
}

.save
{
  background:#19b66a;
  color:white;
  width:100%;
  margin-top:18px;
  font-size:16px;
  font-weight:bold;
}

.info
{
  background:#102b3a;
  padding:12px;
  border-radius:10px;
  font-size:13px;
  line-height:1.5;
}

.small
{
  color:#9eb0bb;
  font-size:12px;
}

</style>

</head>

<body>

<div class="container">

<div class="card">

<h1>ESP32 WiFi Setup</h1>

<div class="info">
Connect this ESP32 to your WiFi network.
<br><br>
Maximum 5 WiFi networks can be saved.
</div>

</div>

<form
method="POST"
action="/save"
id="wifiForm">

<div class="card">

<h2>WiFi Networks</h2>

<div id="wifiList">
)rawliteral";


  // --------------------------------------------------------------
  // EXISTING WIFI NETWORKS
  // --------------------------------------------------------------

  uint8_t displayCount = wifiCount;

  if (displayCount == 0)
  {
    displayCount = 1;
  }

  for (uint8_t i = 0; i < displayCount; i++)
  {
    html += "<div class=\"wifi-card\">";

    html += "<div class=\"wifi-title\">WiFi Network ";
    html += String(i + 1);
    html += "</div>";

    html += "<label>SSID</label>";

    html += "<input list=\"ssidList\" name=\"ssid";
    html += String(i);
    html += "\" value=\"";

    if (i < wifiCount)
    {
      html += htmlEscape(wifiSSID[i]);
    }

    html += "\" placeholder=\"Select or enter SSID\" required>";

    html += "<label>Password</label>";

    html += "<input type=\"password\" name=\"pass";
    html += String(i);
    html += "\" value=\"";

    if (i < wifiCount)
    {
      html += htmlEscape(wifiPASS[i]);
    }

    html += "\" placeholder=\"WiFi password\">";

    if (displayCount > 1)
    {
      html += "<button type=\"button\" class=\"remove\" "
              "onclick=\"removeWiFi(this)\">Remove</button>";
    }

    html += "</div>";
  }

  html += R"rawliteral(

</div>

<datalist id="ssidList">
)rawliteral";


  // --------------------------------------------------------------
  // NEARBY SSIDS
  // --------------------------------------------------------------

  html += getNearbySSIDsHTML();

  html += R"rawliteral(

</datalist>

<button
type="button"
class="add"
onclick="addWiFi()">
＋ Add Wi-Fi
</button>

<button
type="submit"
class="save">
Save WiFi Settings
</button>

</div>

</form>

<div class="card small">

After saving, the ESP32 will leave setup mode
and connect to the saved WiFi networks.

</div>

</div>

<script>

function renumber()
{
  const cards = document.querySelectorAll('.wifi-card');

  cards.forEach((card,index)=>
  {
    card.querySelector('.wifi-title').textContent =
      'WiFi Network ' + (index + 1);

    const inputs = card.querySelectorAll('input');

    inputs[0].name = 'ssid' + index;
    inputs[1].name = 'pass' + index;
  });
}

function addWiFi()
{
  const list = document.getElementById('wifiList');

  const count = list.querySelectorAll('.wifi-card').length;

  if(count >= 5)
  {
    alert('Maximum 5 WiFi networks allowed.');
    return;
  }

  const card = document.createElement('div');

  card.className = 'wifi-card';

  card.innerHTML = `

    <div class="wifi-title">
      WiFi Network ${count + 1}
    </div>

    <label>SSID</label>

    <input
      list="ssidList"
      name="ssid${count}"
      placeholder="Select or enter SSID"
      required>

    <label>Password</label>

    <input
      type="password"
      name="pass${count}"
      placeholder="WiFi password">

    <button
      type="button"
      class="remove"
      onclick="removeWiFi(this)">
      Remove
    </button>
  `;

  list.appendChild(card);

  renumber();
}

function removeWiFi(button)
{
  const list = document.getElementById('wifiList');

  const cards = list.querySelectorAll('.wifi-card');

  if(cards.length <= 1)
  {
    alert('At least one WiFi entry is required.');
    return;
  }

  button.closest('.wifi-card').remove();

  renumber();
}

document.getElementById('wifiForm')
.addEventListener('submit',function()
{
  renumber();
});

</script>

</body>
</html>
)rawliteral";

  server.send(200, "text/html", html);
}


// ================================================================
// DASHBOARD
// ================================================================

void handleDashboard()
{
  String html;

  html.reserve(8000);

  html += R"rawliteral(
<!DOCTYPE html>
<html>

<head>

<meta name="viewport"
content="width=device-width,initial-scale=1">

<meta http-equiv="refresh"
content="5">

<title>MechCircuits Monitor</title>

<style>

body
{
  font-family:Arial,sans-serif;
  background:#0f1720;
  color:#fff;
  margin:0;
  padding:20px;
}

.container
{
  max-width:900px;
  margin:auto;
}

h1
{
  margin-bottom:5px;
}

.subtitle
{
  color:#9baab4;
  margin-bottom:20px;
}

.grid
{
  display:grid;
  grid-template-columns:
  repeat(auto-fit,minmax(180px,1fr));
  gap:15px;
}

.card
{
  background:#17232d;
  padding:20px;
  border-radius:16px;
}

.label
{
  color:#9baab4;
  font-size:14px;
}

.value
{
  font-size:32px;
  font-weight:bold;
  margin-top:8px;
}

.unit
{
  font-size:13px;
  color:#9baab4;
}

.status
{
  margin-top:20px;
  background:#17232d;
  padding:20px;
  border-radius:16px;
}

button
{
  margin-top:20px;
  padding:12px 18px;
  border:0;
  border-radius:8px;
  background:#1677ff;
  color:white;
}

</style>

</head>

<body>

<div class="container">

<h1>MechCircuits Environment Monitor</h1>

<div class="subtitle">
ESP32-C3 Local Dashboard
</div>

<div class="grid">

<div class="card">

<div class="label">
CO₂
</div>

<div class="value">
)rawliteral";

  if (s8OK)
    html += String(co2ppm);
  else
    html += "---";

  html += R"rawliteral(
</div>

<div class="unit">
ppm
</div>

</div>


<div class="card">

<div class="label">
TEMP
</div>

<div class="value">
)rawliteral";

  if (sht30OK && !isnan(temperature))
    html += String(temperature, 1);
  else
    html += "---";

  html += R"rawliteral(
</div>

<div class="unit">
°C
</div>

</div>


<div class="card">

<div class="label">
HUMIDITY
</div>

<div class="value">
)rawliteral";

  if (sht30OK && !isnan(humidity))
    html += String(humidity, 1);
  else
    html += "---";

  html += R"rawliteral(
</div>

<div class="unit">
%RH
</div>

</div>


<div class="card">

<div class="label">
VOC INDEX
</div>

<div class="value">
)rawliteral";

  if (sgp40OK)
    html += String(vocIndex);
  else
    html += "---";

  html += R"rawliteral(
</div>

<div class="unit">
Relative VOC Index
</div>

</div>

</div>

<div class="status">

<b>Sensor Status</b>

<br><br>

Senseair S8:
)rawliteral";

  html += s8OK ? "OK" : "ERROR";

  html += "<br>SHT30: ";
  html += sht30OK ? "OK" : "ERROR";

  html += "<br>SGP40: ";
  html += sgp40OK ? "OK" : "ERROR";

  html += "<br><br>";

  html += "WiFi: ";

  if (wifiConnected)
  {
    html += "Connected<br>";
    html += "IP: ";
    html += WiFi.localIP().toString();
  }
  else
  {
    html += "Offline";
  }

  html += R"rawliteral(

<br>

<a href="/custom">
<button>Customize (Birthdays &amp; Events)</button>
</a>

<br><br>

<span style="color:#9baab4;font-size:13px">
To change WiFi: press the setup button on the device.
</span>

</div>

</div>

</body>
</html>
)rawliteral";

  server.send(200, "text/html", html);
}


// ================================================================
// SAVE WIFI HANDLER
// ================================================================

void handleSaveWiFi()
{
  if (!setupMode)
  {
    server.send(403, "text/plain", "Setup mode is not active.");

    return;
  }

  wifiCount = 0;

  // Read up to 5 entries
  for (uint8_t i = 0; i < MAX_WIFI_NETWORKS; i++)
  {
    String ssidArg = "ssid" + String(i);
    String passArg = "pass" + String(i);

    if (server.hasArg(ssidArg))
    {
      String ssid = server.arg(ssidArg);

      String pass = "";

      if (server.hasArg(passArg))
      {
        pass = server.arg(passArg);
      }

      ssid.trim();

      if (ssid.length() > 0)
      {
        wifiSSID[wifiCount] = ssid;
        wifiPASS[wifiCount] = pass;

        wifiCount++;

        if (wifiCount >= MAX_WIFI_NETWORKS)
        {
          break;
        }
      }
    }
  }

  // Save
  saveWiFiNetworks();

  Serial.println();
  Serial.println("==============================");
  Serial.println("WIFI SETTINGS RECEIVED");
  Serial.print("Networks saved: ");
  Serial.println(wifiCount);
  Serial.println("==============================");

  // LCD
  setupReceived = true;

  setupLCDState = SETUP_LCD_RECEIVED;

  showSetupReceivedLCD();

  // Send browser response FIRST
  String response = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport"
content="width=device-width,initial-scale=1">

<style>

body
{
  background:#101820;
  color:white;
  font-family:Arial;
  text-align:center;
  padding:40px 20px;
}

.card
{
  max-width:450px;
  margin:auto;
  background:#18242e;
  padding:30px;
  border-radius:18px;
}

</style>

</head>

<body>

<div class="card">

<h1>WiFi Settings Received</h1>

<p>
The ESP32 is now leaving setup mode
and connecting to your WiFi.
</p>

<p>
You can close this page.
</p>

</div>

</body>
</html>
)rawliteral";

  server.send(200, "text/html", response);

  // Leave AP after browser receives response
  pendingSetupExit = true;

  setupExitTime = millis() + 2000;
}


// ================================================================
// NOT FOUND
// ================================================================

void handleNotFound()
{
  if (setupMode)
  {
    server.sendHeader("Location", "http://192.168.4.1/", true);

    server.send(302, "text/plain", "");

    return;
  }

  server.send(404, "text/plain", "Not found");
}


// ================================================================
// STATUS LED
// ================================================================

void updateStatusLED()
{
  // SETUP MODE: solid ON
  if (setupMode)
  {
    digitalWrite(STATUS_LED_PIN, HIGH);

    return;
  }

  // WIFI CONNECTED: blink 1 Hz
  if (wifiConnected)
  {
    if (millis() - lastLEDBlink >= 1000)
    {
      lastLEDBlink = millis();

      ledState = !ledState;

      digitalWrite(STATUS_LED_PIN, ledState);
    }

    return;
  }

  // WIFI DISCONNECTED: OFF
  digitalWrite(STATUS_LED_PIN, LOW);

  ledState = false;
}


// ================================================================
// SYSTEM STATUS
// ================================================================

void printSystemStatus()
{
  Serial.println();
  Serial.println("--------------------------------");

  Serial.print("LCD: ");

  if (lcdAvailable)
  {
    Serial.print("OK @ 0x");
    Serial.println(lcdAddress, HEX);
  }
  else
  {
    Serial.println("NOT FOUND");
  }

  Serial.print("SHT30: ");
  Serial.println(sht30OK ? "OK" : "ERROR");

  Serial.print("SGP40: ");
  Serial.println(sgp40OK ? "OK" : "ERROR");

  Serial.print("S8: ");
  Serial.println(s8OK ? "OK" : "ERROR");

  Serial.print("Saved WiFi: ");
  Serial.println(wifiCount);

  Serial.println("--------------------------------");
}


// ================================================================
// CONTROL ACCESS POINT (stays ON after setup)
// ================================================================

void startControlAP()
{
  if (controlAPRunning)
    return;

  WiFi.mode(WIFI_AP_STA);

  WiFi.softAPConfig(setupIP, setupGateway, setupSubnet);

  bool ok = WiFi.softAP(CONTROL_AP_NAME, CONTROL_AP_PASSWORD);

  controlAPRunning = ok;

  Serial.print("Control AP: ");

  if (ok)
  {
    Serial.print(CONTROL_AP_NAME);
    Serial.print("  IP: ");
    Serial.println(WiFi.softAPIP());
  }
  else
  {
    Serial.println("FAILED");
  }
}


// ================================================================
// EVENTS / BIRTHDAYS
// ================================================================

bool getTodayTime(struct tm& t)
{
  if (!getLocalTime(&t, 0))
    return false;

  return (t.tm_year + 1900) >= 2024;
}


void loadEvents()
{
  memset(events, 0, sizeof(events));

  eventCount = eventPrefs.getUChar("count", 0);

  if (eventCount > MAX_EVENTS)
    eventCount = MAX_EVENTS;

  if (eventCount > 0)
  {
    size_t expected = sizeof(EventItem) * eventCount;

    if (eventPrefs.getBytesLength("list") >= expected)
    {
      eventPrefs.getBytes("list", events, expected);
    }
    else
    {
      eventCount = 0;
    }
  }

  // Keep only valid entries
  uint8_t valid = 0;

  for (uint8_t i = 0; i < eventCount; i++)
  {
    events[i].text[16] = 0;

    if (
      events[i].day >= 1 && events[i].day <= 31 &&
      events[i].month >= 1 && events[i].month <= 12
    )
    {
      events[valid++] = events[i];
    }
  }

  eventCount = valid;

  Serial.print("Saved birthdays/events: ");
  Serial.println(eventCount);
}


void saveEvents()
{
  eventPrefs.putUChar("count", eventCount);

  if (eventCount > 0)
  {
    eventPrefs.putBytes(
      "list",
      events,
      sizeof(EventItem) * eventCount
    );
  }

  Serial.println("Birthdays/events saved.");
}


uint8_t findTodayEvents(uint8_t* indexes)
{
  struct tm t;

  if (!getTodayTime(t))
    return 0;

  int d = t.tm_mday;
  int m = t.tm_mon + 1;
  int y = t.tm_year + 1900;

  uint8_t n = 0;

  for (uint8_t i = 0; i < eventCount; i++)
  {
    if (
      events[i].day == d &&
      events[i].month == m &&
      (events[i].year == 0 || events[i].year == y)
    )
    {
      indexes[n++] = i;
    }
  }

  return n;
}


// ================================================================
// CUSTOMIZE PAGE
// ================================================================

void redirectToCustom(const char* msg)
{
  server.sendHeader("Location", String("/custom?msg=") + msg, true);

  server.send(303, "text/plain", "");
}


void handleCustom()
{
  String html;

  html.reserve(9000);

  struct tm now;

  bool timeValid = getTodayTime(now);

  html += R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Customize</title>
<style>
body{font-family:Arial,sans-serif;background:#0f1720;color:#fff;margin:0;padding:20px;}
.container{max-width:600px;margin:auto;}
.card{background:#17232d;padding:20px;border-radius:16px;margin-bottom:18px;}
h1,h2{margin-top:0;}
label{display:block;margin-top:14px;margin-bottom:6px;font-size:14px;}
input,select{width:100%;box-sizing:border-box;padding:12px;border-radius:8px;border:1px solid #455763;background:#0f171d;color:#fff;font-size:15px;}
input[type=checkbox]{width:auto;margin-right:8px;}
button{border:0;border-radius:8px;padding:12px 16px;font-size:15px;cursor:pointer;color:#fff;background:#1677ff;}
.save{background:#19b66a;width:100%;margin-top:18px;font-weight:bold;}
.del{background:#d9534f;padding:8px 12px;font-size:13px;}
.item{display:flex;justify-content:space-between;align-items:center;border:1px solid #354650;border-radius:12px;padding:12px;margin-bottom:10px;}
.small{color:#9baab4;font-size:13px;}
.note{background:#102b3a;padding:10px;border-radius:8px;margin-bottom:14px;font-size:14px;}
a{color:#6db3ff;}
</style>
</head>
<body>
<div class="container">

<div class="card">
<h1>Customize</h1>
)rawliteral";

  // --------------------------------------------------------------
  // Message
  // --------------------------------------------------------------

  if (server.hasArg("msg"))
  {
    String m = server.arg("msg");

    String text = "";

    if (m == "ok")
      text = "Saved.";
    else if (m == "del")
      text = "Deleted.";
    else if (m == "full")
      text = "List is full (maximum 10). Delete one first.";
    else if (m == "bad")
      text = "Please enter a name and a valid date.";

    if (text.length() > 0)
    {
      html += "<div class=\"note\">";
      html += text;
      html += "</div>";
    }
  }

  // --------------------------------------------------------------
  // Device time
  // --------------------------------------------------------------

  html += "<div class=\"small\">Device time: ";

  if (timeValid)
  {
    html += getDateString();
    html += " ";
    html += getTimeString();
  }
  else
  {
    html += "not set";
  }

  html += "</div><br>";

  html += "<button type=\"button\" onclick=\"syncTime()\">"
          "Sync time from phone</button>";

  html += "</div>";

  // --------------------------------------------------------------
  // Saved list
  // --------------------------------------------------------------

  html += "<div class=\"card\"><h2>Saved (";
  html += String(eventCount);
  html += "/";
  html += String(MAX_EVENTS);
  html += ")</h2>";

  if (eventCount == 0)
  {
    html += "<div class=\"small\">Nothing added yet.</div>";
  }

  for (uint8_t i = 0; i < eventCount; i++)
  {
    char dateBuf[16];

    if (events[i].year == 0)
    {
      snprintf(
        dateBuf, sizeof(dateBuf), "%02u/%02u",
        (unsigned int)events[i].day,
        (unsigned int)events[i].month
      );
    }
    else
    {
      snprintf(
        dateBuf, sizeof(dateBuf), "%02u/%02u/%u",
        (unsigned int)events[i].day,
        (unsigned int)events[i].month,
        (unsigned int)events[i].year
      );
    }

    html += "<div class=\"item\"><div><b>";
    html += htmlEscape(String(events[i].text));
    html += "</b><br><span class=\"small\">";
    html += (events[i].type == 0) ? "Birthday" : "Event";
    html += " - ";
    html += dateBuf;

    if (events[i].year == 0)
      html += " (every year)";

    html += "</span></div>";

    html += "<form method=\"POST\" action=\"/delevent\">"
            "<input type=\"hidden\" name=\"i\" value=\"";
    html += String(i);
    html += "\"><button class=\"del\">Delete</button></form></div>";
  }

  html += "</div>";

  // --------------------------------------------------------------
  // Add form
  // --------------------------------------------------------------

  html += R"rawliteral(
<div class="card">
<h2>Add Birthday / Event</h2>

<form method="POST" action="/addevent">

<label>Type</label>
<select name="type">
<option value="0">Birthday</option>
<option value="1">Event</option>
</select>

<label>Name / Title (max 16 letters)</label>
<input name="text" maxlength="16" required>

<label>Date</label>
<input type="date" name="date" required>

<label><input type="checkbox" name="repeat" value="1" checked>
Repeat every year (events only, birthdays always repeat)</label>

<button type="submit" class="save">Add</button>

</form>

<p class="small">The LCD shows these on the matching date.
Use English letters and numbers only.</p>
</div>

<div class="card small"><a href="/">Back to dashboard</a></div>

</div>

<script>
var timeValid=)rawliteral";

  html += timeValid ? "true" : "false";

  html += R"rawliteral(;

function syncTime()
{
  fetch('/settime',
  {
    method:'POST',
    headers:{'Content-Type':'application/x-www-form-urlencoded'},
    body:'t='+Math.floor(Date.now()/1000)
  })
  .then(function(){ location.href='/custom'; });
}

try
{
  if(!timeValid && !sessionStorage.getItem('synced'))
  {
    sessionStorage.setItem('synced','1');
    syncTime();
  }
}
catch(e){}
</script>

</body>
</html>
)rawliteral";

  server.send(200, "text/html", html);
}


// ================================================================
// ADD EVENT
// ================================================================

void handleAddEvent()
{
  if (eventCount >= MAX_EVENTS)
  {
    redirectToCustom("full");

    return;
  }

  String text = server.arg("text");
  String date = server.arg("date");

  uint8_t type = (server.arg("type") == "1") ? 1 : 0;

  // Keep printable ASCII only (LCD limitation), max 16 characters
  String clean = "";

  for (size_t i = 0; i < text.length() && clean.length() < 16; i++)
  {
    char c = text[i];

    if (c >= 32 && c <= 126)
    {
      clean += c;
    }
  }

  clean.trim();

  if (clean.length() == 0 || date.length() != 10)
  {
    redirectToCustom("bad");

    return;
  }

  int y = date.substring(0, 4).toInt();
  int m = date.substring(5, 7).toInt();
  int d = date.substring(8, 10).toInt();

  if (y < 2000 || y > 2100 || m < 1 || m > 12 || d < 1 || d > 31)
  {
    redirectToCustom("bad");

    return;
  }

  EventItem& ev = events[eventCount];

  memset(&ev, 0, sizeof(ev));

  ev.type = type;
  ev.day = d;
  ev.month = m;

  bool repeat = (type == 0) || server.hasArg("repeat");

  ev.year = repeat ? 0 : y;

  strncpy(ev.text, clean.c_str(), 16);

  ev.text[16] = 0;

  eventCount++;

  saveEvents();

  redirectToCustom("ok");
}


// ================================================================
// DELETE EVENT
// ================================================================

void handleDeleteEvent()
{
  int idx = server.arg("i").toInt();

  if (idx >= 0 && idx < eventCount)
  {
    for (int j = idx; j < eventCount - 1; j++)
    {
      events[j] = events[j + 1];
    }

    eventCount--;

    memset(&events[eventCount], 0, sizeof(EventItem));

    saveEvents();
  }

  redirectToCustom("del");
}


// ================================================================
// SET TIME FROM PHONE
// ================================================================

void handleSetTime()
{
  long t = server.arg("t").toInt();

  if (t < 1700000000L)
  {
    server.send(400, "text/plain", "Bad time");

    return;
  }

  setenv("TZ", "IST-5:30", 1);

  tzset();

  struct timeval tv;

  tv.tv_sec = t;
  tv.tv_usec = 0;

  settimeofday(&tv, NULL);

  Serial.println("Time set from phone.");

  server.send(200, "text/plain", "OK");
}
