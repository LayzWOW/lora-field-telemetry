#include <SPI.h>
#include <LoRa.h>
#include <Wire.h>
#include <hd44780.h>
#include <hd44780ioClass/hd44780_I2Cexp.h>

// -------------------------------------------------------------
// Arduino MKR WAN 1310 - LoRa Peer-to-Peer (P2P) Receiver
// With PCF8574T 16x2 I2C Character LCD & 2 Buttons (D1 & D2)
// -------------------------------------------------------------

#define NODE_ID 0

// LoRa Frequency: Must match the sender (868E6, 915E6, 433E6, etc.)
#define LORA_FREQUENCY 868E6
#define LORA_SYNC_WORD 0x12
#define LORA_SPREADING_FACTOR 10
#define LORA_SIGNAL_BANDWIDTH 125E3

// 16x2 I2C LCD Configuration using hd44780 library
// hd44780_I2Cexp automatically probes the PCF8574T/AT address (0x27 or 0x3F)
// and handles SAMD21 48MHz I2C command timings correctly to prevent garbled / alien characters.
#define LCD_COLS 16
#define LCD_ROWS 2
#define DISPLAY_INTERVAL 500

hd44780_I2Cexp lcd;
bool lcdDetected = false;

// Button Pins (D1: Next Page / Scroll Up, D2: Prev Page / Scroll Down)
#define BTN_NEXT_PIN 1
#define BTN_PREV_PIN 2

// Debounce state
bool lastBtnNextState = HIGH;
bool lastBtnPrevState = HIGH;
unsigned long lastDebounceTimeNext = 0;
unsigned long lastDebounceTimePrev = 0;
const unsigned long DEBOUNCE_DELAY = 50; // ms

// Menu Navigation (7 Pages tailored for 16x2 characters)
// Page 0: Summary     -> L1: "N:<id> PKT:<num>"  | L2: "RSSI:<r> SNR:<s>"
// Page 1: Environment -> L1: "CLIMATE DATA"     | L2: "T:<temp>C H:<hum>%"
// Page 2: GPS Lat/Lon -> L1: "LT:<lat>"          | L2: "LN:<lon>"
// Page 3: GPS Status  -> L1: "FIX:<fix>"         | L2: "VIA:<relay>"
// Page 4: System Info -> L1: "BAT:<bat>%"        | L2: "RX:<cnt> U:<s>s"
// Page 5: Geodesic    -> L1: "BASE DISTANCE"     | L2: "D:<dist>km B:<bearing>deg"
// Page 6: Hiker Msg   -> L1: "HIKER MESSAGE"     | L2: "<message text>"
const int TOTAL_PAGES = 7;
int currentPage = 0;

// Base Camp Reference Coordinates (for Great-Circle Haversine calculations)
const double BASE_CAMP_LAT = 1.4675164890005852;
const double BASE_CAMP_LON = 110.42939114341712;

// Deduplication tracking at receiver (prevents double-counting direct and relayed copies)
#define RX_DEDUP_CACHE_SIZE 64
struct RxDedupRecord {
  int nodeId;
  unsigned long pktNum;
  unsigned long timestamp;
};
RxDedupRecord rxDedupCache[RX_DEDUP_CACHE_SIZE];
int rxDedupIndex = 0;

bool isRxDuplicate(int nodeId, unsigned long pktNum) {
  unsigned long now = millis();
  for (int i = 0; i < RX_DEDUP_CACHE_SIZE; i++) {
    if (rxDedupCache[i].nodeId == nodeId && rxDedupCache[i].pktNum == pktNum) {
      if (now - rxDedupCache[i].timestamp < 300000) { // 5-minute timeout window
        return true;
      }
    }
  }
  return false;
}

void recordRxPacket(int nodeId, unsigned long pktNum) {
  rxDedupCache[rxDedupIndex].nodeId = nodeId;
  rxDedupCache[rxDedupIndex].pktNum = pktNum;
  rxDedupCache[rxDedupIndex].timestamp = millis();
  rxDedupIndex = (rxDedupIndex + 1) % RX_DEDUP_CACHE_SIZE;
}

// Filtered RF Quality metrics (Exponential Moving Average)
// alpha = 0.2 gives 80% smoothing weight to history, 20% to latest reading
float filteredRssi = 0.0f;
float filteredSnr  = 0.0f;
bool rfFilterInit  = false;

// Computed Geodesic Metrics
float calculatedDistanceKm = 0.0f;
float calculatedBearingDeg = 0.0f;

// -------------------------------------------------------------
// Hardware Watchdog Timer (SAMD21 WDT) & Reset Log Architecture
// -------------------------------------------------------------
char lastResetDesc[16] = "COLD BOOT";

const char* getResetReasonString(uint8_t rcause) {
  if (rcause & 0x40) return "SYST RESET";
  if (rcause & 0x20) return "WATCHDOG";
  if (rcause & 0x10) return "EXT PIN RESET";
  if (rcause & 0x08) return "BOD33 BROWNOUT";
  if (rcause & 0x04) return "BOD12 BROWNOUT";
  if (rcause & 0x02) return "POR RESET";
  return "COLD POWER ON";
}

void logRebootAudit() {
  uint8_t rcause = PM->RCAUSE.reg;
  strncpy(lastResetDesc, getResetReasonString(rcause), sizeof(lastResetDesc) - 1);
  lastResetDesc[sizeof(lastResetDesc) - 1] = '\0';

  Serial.println("------------------------------------------");
  Serial.print("[BOOT AUDIT] Receiver Reset Cause: 0x");
  Serial.print(rcause, HEX);
  Serial.print(" (");
  Serial.print(lastResetDesc);
  Serial.println(")");
  Serial.println("------------------------------------------");
}

void initHardwareWDT() {
  GCLK->GENDIV.reg = GCLK_GENDIV_ID(2) | GCLK_GENDIV_DIV(4);
  while (GCLK->STATUS.bit.SYNCBUSY);
  GCLK->GENCTRL.reg = GCLK_GENCTRL_ID(2) | GCLK_GENCTRL_GENEN | GCLK_GENCTRL_SRC_OSCULP32K | GCLK_GENCTRL_DIVSEL;
  while (GCLK->STATUS.bit.SYNCBUSY);
  GCLK->CLKCTRL.reg = GCLK_CLKCTRL_ID(GCLK_CLKCTRL_ID_WDT_Val) | GCLK_CLKCTRL_CLKEN | GCLK_CLKCTRL_GEN_GCLK2;
  while (GCLK->STATUS.bit.SYNCBUSY);

  WDT->CTRL.bit.ENABLE = 0;
  while (WDT->STATUS.bit.SYNCBUSY);
  WDT->CONFIG.bit.PER = 0xB; // 16s timeout
  while (WDT->STATUS.bit.SYNCBUSY);
  WDT->CTRL.bit.ENABLE = 1;
  while (WDT->STATUS.bit.SYNCBUSY);

  Serial.println("[SAFETY] Hardware Watchdog Timer (WDT) Enabled: 16.0s timeout.");
}

inline void kickHardwareWDT() {
  if (!WDT->STATUS.bit.SYNCBUSY) {
    WDT->CLEAR.reg = WDT_CLEAR_CLEAR_KEY;
  }
}

// Parsed Telemetry Data from Sender
String parsedNodeId = "--";
String parsedPktNum = "--";
String parsedTemp   = "--";
String parsedHum    = "--";
String parsedBat    = "--";
String parsedLat    = "--";
String parsedLon    = "--";
String parsedFix    = "--";
String parsedRelay  = "--";
String parsedMsg    = "--";
String parsedRtt    = "--"; // Measured RTT in us
float parsedRttMs   = 0.0;  // Measured RTT in ms

// Packet tracking variables
String lastPayload = "Waiting for data...";
int lastRssi = 0;
float lastSnr = 0.0;
unsigned long totalPacketsReceived = 0;
unsigned long lastDisplayUpdate = 0;

// Function prototypes
void parsePayload(const String& payload);
void handleButtons();
void updateLCD();
void computeGeodesics();
void updateRfFilter(int rawRssi, float rawSnr);

void setup() {
  Serial.begin(115200);

  // Setup navigation buttons with internal pull-up (active LOW)
  pinMode(BTN_NEXT_PIN, INPUT_PULLUP);
  pinMode(BTN_PREV_PIN, INPUT_PULLUP);

  // Wait up to 3 seconds for Serial Monitor to open (prevents hanging if standalone)
  unsigned long startWait = millis();
  while (!Serial && (millis() - startWait < 3000)) {
    // waiting...
  }

  Serial.println("==========================================");
  Serial.println(" Arduino MKR WAN 1310 - LoRa P2P Receiver");
  Serial.println(" LCD: PCF8574T 16x2 I2C | Buttons: D1 & D2");
  Serial.println("==========================================");

  // 1. Initialize LoRa
  Serial.print("Initializing LoRa at ");
  Serial.print(LORA_FREQUENCY / 1E6);
  Serial.println(" MHz...");

  if (!LoRa.begin(LORA_FREQUENCY)) {
    Serial.println("[ERROR] Starting LoRa failed! Check antenna & hardware.");
    while (1) {
      delay(1000);
    }
  }

  // Ensure matching LoRa parameters with sender
  LoRa.setTxPower(17); // Match 17 dBm link budget to prevent asymmetric return path failure
  LoRa.setSpreadingFactor(LORA_SPREADING_FACTOR);
  LoRa.setSignalBandwidth(LORA_SIGNAL_BANDWIDTH);
  LoRa.setSyncWord(LORA_SYNC_WORD);
  LoRa.enableCrc();   // Enable hardware payload CRC verification
  LoRa.receive();     // Actively put SX1276 into continuous receive mode

  // Seed random generator with analog noise to eliminate boot phase lock
  randomSeed(analogRead(A1) ^ micros());

  // Log Reset Reason & Arm Hardware Watchdog
  logRebootAudit();
  initHardwareWDT();

  Serial.println("[SUCCESS] LoRa Initialized successfully.");

  // 2. Initialize PCF8574T 16x2 LCD using hd44780 architecture
  Wire.begin();
  Wire.setClock(100000); // Set standard 100kHz I2C clock for PCF8574T reliability
  delay(200);

  int status = lcd.begin(LCD_COLS, LCD_ROWS);
  if (status == 0) {
    lcdDetected = true;
    lcd.backlight();
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("MKR WAN 1310 RX ");
    lcd.setCursor(0, 1);
    lcd.print("LoRa 16x2 Ready ");
    delay(1500);
    updateLCD();
    Serial.println("[INFO] PCF8574T 16x2 LCD initialized successfully via hd44780.");
  } else {
    Serial.print("[WARN] PCF8574T LCD init failed, status code: ");
    Serial.println(status);
    Serial.println("Running in Serial-only mode.");
  }

  Serial.println("Buttons configured: D1 (Next/Page+), D2 (Prev/Page-)");
  Serial.println("Listening for incoming LoRa packets...");
  Serial.println("------------------------------------------");
}

void loop() {
  kickHardwareWDT();

  // 1. Check for incoming LoRa packet (polling mode)
  int packetSize = LoRa.parsePacket();
  if (packetSize) {
    lastPayload = "";
    while (LoRa.available()) {
      lastPayload += (char)LoRa.read();
    }

    lastRssi = LoRa.packetRssi();
    lastSnr = LoRa.packetSnr();

    // STRICT VALIDATION: Ignore non-telemetry packets, ACK packets, or corrupted frames
    // Prevents receiver from responding to relayed ACKs or persisting stale node data
    if (!lastPayload.startsWith("NODE:")) {
      Serial.println("[RX DROP] Non-telemetry or ACK packet received; ignoring.");
      LoRa.receive();
      return;
    }

    // Extract node ID and sequence number for validation & deduplication
    String incomingNode = extractField(lastPayload, "NODE:");
    String incomingPkt  = extractField(lastPayload, "PKT:");
    int nId = incomingNode.toInt();
    unsigned long pNum = (unsigned long)incomingPkt.toInt();

    if (incomingNode == "--" || incomingPkt == "--" || nId <= 0) {
      Serial.println("[RX DROP] Malformed packet header; ignoring.");
      LoRa.receive();
      return;
    }

    // Deduplication check: Avoid counting and double-ACKing direct + relayed copies
    bool duplicate = isRxDuplicate(nId, pNum);
    if (duplicate) {
      Serial.print("[RX DROP] Duplicate copy of Packet #");
      Serial.print(pNum);
      Serial.print(" from Node #");
      Serial.println(nId);
      LoRa.receive();
      return;
    }
    recordRxPacket(nId, pNum);

    // Only increment packet counter for genuine unique telemetry packets
    totalPacketsReceived++;

    // Update Exponential Moving Average (EMA) filter on RF metrics
    updateRfFilter(lastRssi, lastSnr);

    // Parse structured data (NODE:x|PKT:x|TEMP:x|HUM:x|BAT:x|LAT:x|LON:x|FIX:x)
    parsePayload(lastPayload);

    // Compute Haversine distance and forward azimuth bearing from Base Camp
    computeGeodesics();

    // Print received telemetry to laptop Serial Monitor
    Serial.println("------------------------------------------");
    Serial.print("[RX] Unique Packet #");
    Serial.print(totalPacketsReceived);
    Serial.print(" | Size: ");
    Serial.print(packetSize);
    Serial.println(" bytes");
    Serial.print("     Raw Data   : ");
    Serial.println(lastPayload);
    Serial.print("     Parsed     : Node ");
    Serial.print(parsedNodeId);
    Serial.print(" (Hop: ");
    Serial.print(parsedRelay);
    Serial.print(") | Lat: ");
    Serial.print(parsedLat);
    Serial.print(", Lon: ");
    Serial.print(parsedLon);
    Serial.print(" (Fix: ");
    Serial.print(parsedFix);
    Serial.println(")");
    Serial.print("     Sensors    : Temp: ");
    Serial.print(parsedTemp);
    Serial.print(" C | Hum: ");
    Serial.print(parsedHum);
    Serial.print(" % | Bat: ");
    Serial.print(parsedBat);
    Serial.println(" %");
    if (parsedMsg != "--") {
      Serial.print("     Message    : ");
      Serial.println(parsedMsg);
    }
    Serial.print("     RF Quality : RSSI = ");
    Serial.print(lastRssi);
    Serial.print(" dBm | SNR = ");
    Serial.print(lastSnr, 1);
    Serial.println(" dB");
    if (parsedRtt != "--") {
      Serial.print("     Ping (RTT) : ");
      Serial.print(parsedRttMs, 2);
      Serial.print(" ms (");
      Serial.print(parsedRtt);
      Serial.println(" us)");
    }
    Serial.println("------------------------------------------");

    // 1. Immediately trigger display refresh on new packet
    if (lcdDetected) {
      updateLCD();
    }

    // 2. Symmetric ACK transmission at 17 dBm matching uplink budget
    // Transmit ACK only for genuine, newly extracted packet
    delay(25);
    LoRa.setTxPower(17);
    LoRa.beginPacket();
    LoRa.print("ACK:" + String(nId) + "|PKT:" + String(pNum) + "|RSSI:" + String(lastRssi) + "|SNR:" + String(lastSnr, 1));
    LoRa.endPacket();
    Serial.println("[TX] ACK sent -> Node " + String(nId) + " for PKT #" + String(pNum) + " (at 17 dBm)");

    // 3. Put radio immediately back into listen mode
    LoRa.receive();
  }

  // 2. Handle button clicks for menu navigation (D1 and D2)
  handleButtons();

  // 3. Periodic display refresh (uptime clock & refresh)
  if (lcdDetected && (millis() - lastDisplayUpdate >= DISPLAY_INTERVAL)) {
    lastDisplayUpdate = millis();
    updateLCD();
  }
}

// Extract values by key from format "KEY:VALUE|KEY:VALUE"
String extractField(const String& data, const String& key) {
  int keyIndex = data.indexOf(key);
  if (keyIndex == -1) return "--";

  int valStart = keyIndex + key.length();
  int valEnd = data.indexOf('|', valStart);
  if (valEnd == -1) {
    valEnd = data.length();
  }
  return data.substring(valStart, valEnd);
}

// Preset messages lookup table for expanding compact message codes (MSG:1..6)
const char* const RECV_PRESET_MSGS[] = {
  "EMERGENCY: SOS HELP",
  "INJURY: MEDICAL NEED",
  "LOST: NEED NAV HELP",
  "BAD WEATHER: SHELTER",
  "LOW SUPPLIES / WATER",
  "ALL OK: AT CHECKPOINT"
};
const int NUM_RECV_PRESETS = 6;

void parsePayload(const String& payload) {
  String node  = extractField(payload, "NODE:");
  String pkt   = extractField(payload, "PKT:");
  String temp  = extractField(payload, "TEMP:");
  String hum   = extractField(payload, "HUM:");
  String bat   = extractField(payload, "BAT:");
  String lat   = extractField(payload, "LAT:");
  String lon   = extractField(payload, "LON:");
  String fix   = extractField(payload, "FIX:");
  String msg   = extractField(payload, "MSG:");
  String relay = extractField(payload, "RELAY:");
  String rtt   = extractField(payload, "RTT:");

  if (node  != "--") parsedNodeId = node;
  if (pkt   != "--") parsedPktNum = pkt;
  if (temp  != "--") parsedTemp   = temp;
  if (hum   != "--") parsedHum    = hum;
  if (bat   != "--") parsedBat    = bat;
  if (lat   != "--") parsedLat    = lat;
  if (lon   != "--") parsedLon    = lon;
  if (fix   != "--") parsedFix    = fix;
  if (msg   != "--") {
    // If msg is a compact numeric code (1..6), expand it to the full descriptive text
    int code = msg.toInt();
    if (code >= 1 && code <= NUM_RECV_PRESETS) {
      parsedMsg = RECV_PRESET_MSGS[code - 1];
    } else {
      parsedMsg = msg; // Fallback to raw text if already descriptive
    }
  }
  parsedRelay = (relay != "--") ? relay : "Direct";
  if (rtt != "--") {
    parsedRtt = rtt;
    parsedRttMs = (float)rtt.toInt() / 1000.0f;
  }
}

void handleButtons() {
  int readingNext = digitalRead(BTN_NEXT_PIN);
  int readingPrev = digitalRead(BTN_PREV_PIN);
  unsigned long now = millis();

  // Button Next (D1) debounce and trigger
  if (readingNext != lastBtnNextState) {
    lastDebounceTimeNext = now;
  }
  if ((now - lastDebounceTimeNext) > DEBOUNCE_DELAY) {
    static int buttonStateNext = HIGH;
    if (readingNext != buttonStateNext) {
      buttonStateNext = readingNext;
      if (buttonStateNext == LOW) { // Button pressed (active LOW)
        currentPage = (currentPage + 1) % TOTAL_PAGES;
        if (lcdDetected) updateLCD();
        Serial.print("[MENU] Next Button (D1) -> Page ");
        Serial.println(currentPage + 1);
      }
    }
  }
  lastBtnNextState = readingNext;

  // Button Prev (D2) debounce and trigger
  if (readingPrev != lastBtnPrevState) {
    lastDebounceTimePrev = now;
  }
  if ((now - lastDebounceTimePrev) > DEBOUNCE_DELAY) {
    static int buttonStatePrev = HIGH;
    if (readingPrev != buttonStatePrev) {
      buttonStatePrev = readingPrev;
      if (buttonStatePrev == LOW) { // Button pressed (active LOW)
        currentPage = (currentPage - 1 + TOTAL_PAGES) % TOTAL_PAGES;
        if (lcdDetected) updateLCD();
        Serial.print("[MENU] Prev Button (D2) -> Page ");
        Serial.println(currentPage + 1);
      }
    }
  }
  lastBtnPrevState = readingPrev;
}

// Helper: prints fixed-length padded 16-character string to prevent residual artifacts
static void lcdPrintLine(uint8_t row, const String& str) {
  lcd.setCursor(0, row);
  char buf[17];
  snprintf(buf, sizeof(buf), "%-16.16s", str.c_str());
  lcd.print(buf);
}

void updateLCD() {
  String line1 = "";
  String line2 = "";

  switch (currentPage) {
    case 0: {
      // --- Page 1: Link & Summary ---
      // Line 1: N:1 #12   [1/5]
      // Line 2: -78dBm  7.5dB
      line1 = "N:" + parsedNodeId + " #" + parsedPktNum;
      while (line1.length() < 11) line1 += " ";
      line1 += "[1/7]";

      if (totalPacketsReceived > 0) {
        if (parsedRtt != "--") {
          line2 = String(lastRssi) + "d " + String(parsedRttMs, 0) + "ms";
        } else {
          line2 = String(lastRssi) + "dBm " + String(lastSnr, 1) + "dB";
        }
      } else {
        line2 = "Waiting Data...";
      }
      break;
    }

    case 1: {
      // --- Page 2: Environment / Sensors ---
      // Line 1: CLIMATE    [2/5]
      // Line 2: 24.5C  61.2%
      line1 = "CLIMATE    [2/7]";
      line2 = parsedTemp + "C  " + parsedHum + "%";
      break;
    }

    case 2: {
      // --- Page 3: GPS Coordinates ---
      // Line 1: LT: 1.467432
      // Line 2: LN: 110.428848
      line1 = "LT:" + parsedLat;
      line2 = "LN:" + parsedLon;
      break;
    }

    case 3: {
      // --- Page 4: GPS Fix & Route ---
      // Line 1: FIX:LOCK   [4/5]
      // Line 2: VIA:Direct
      String fixDesc = (parsedFix == "1") ? "LOCK" : ((parsedFix == "SIM") ? "SIM" : "SEARCH");
      line1 = "FIX:" + fixDesc;
      while (line1.length() < 11) line1 += " ";
      line1 += "[4/7]";
      line2 = "VIA:" + parsedRelay;
      break;
    }

    case 4: {
      // --- Page 5: System / Power & Boot Reason ---
      // Line 1: BAT:100%   [5/7]
      // Line 2: RX:42 RST:WDT
      line1 = "BAT:" + parsedBat + "%";
      while (line1.length() < 11) line1 += " ";
      line1 += "[5/7]";
      line2 = "RX:" + String(totalPacketsReceived) + " " + String(lastResetDesc).substring(0, 8);
      break;
    }

    case 5: {
      // --- Page 6: Great-Circle Geodesics (Haversine & Bearing) ---
      // Line 1: RANGE/BRG  [6/7]
      // Line 2: 1.25km  B:045d
      line1 = "RANGE/BRG  [6/7]";
      if (parsedFix == "1" && calculatedDistanceKm > 0.001f) {
        char buf[17];
        snprintf(buf, sizeof(buf), "%4.2fkm B:%03dd", calculatedDistanceKm, (int)calculatedBearingDeg);
        line2 = String(buf);
      } else {
        line2 = "NO GPS FIX LOCK";
      }
      break;
    }

    case 6: {
      // --- Page 7: Hiker Message / Emergency ---
      // Line 1: HIKER MSG  [7/7]
      // Line 2: <message text>
      line1 = "HIKER MSG  [7/7]";
      line2 = (parsedMsg != "--") ? parsedMsg : "No Active Msg";
      break;
    }
  }

  lcdPrintLine(0, line1);
  lcdPrintLine(1, line2);
}

// -------------------------------------------------------------
// Mathematical Incidents: Geodesics (Haversine & Forward Bearing)
// -------------------------------------------------------------
void computeGeodesics() {
  if (parsedLat == "--" || parsedLon == "--" || parsedFix != "1") {
    return;
  }

  double lat2 = parsedLat.toDouble();
  double lon2 = parsedLon.toDouble();

  if (lat2 == 0.0 || lon2 == 0.0) return;

  // Earth's mean radius in kilometers (WGS-84 volumetric radius)
  const double R = 6371.0;

  // Convert degrees to radians
  double phi1 = BASE_CAMP_LAT * (M_PI / 180.0);
  double phi2 = lat2 * (M_PI / 180.0);
  double deltaPhi = (lat2 - BASE_CAMP_LAT) * (M_PI / 180.0);
  double deltaLambda = (lon2 - BASE_CAMP_LON) * (M_PI / 180.0);

  // 1. Haversine Formula for Great-Circle Distance
  // a = sin^2(deltaPhi / 2) + cos(phi1) * cos(phi2) * sin^2(deltaLambda / 2)
  double a = sin(deltaPhi / 2.0) * sin(deltaPhi / 2.0) +
             cos(phi1) * cos(phi2) * sin(deltaLambda / 2.0) * sin(deltaLambda / 2.0);

  // c = 2 * atan2(sqrt(a), sqrt(1 - a))
  double c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));

  calculatedDistanceKm = (float)(R * c);

  // 2. Forward Azimuth Bearing Formula
  // theta = atan2(sin(deltaLambda) * cos(phi2), cos(phi1) * sin(phi2) - sin(phi1) * cos(phi2) * cos(deltaLambda))
  double y = sin(deltaLambda) * cos(phi2);
  double x = cos(phi1) * sin(phi2) - sin(phi1) * cos(phi2) * cos(deltaLambda);
  double theta = atan2(y, x);

  // Convert radians to compass degrees normalized to [0, 360)
  double bearing = fmod((theta * (180.0 / M_PI) + 360.0), 360.0);
  calculatedBearingDeg = (float)bearing;
}

// -------------------------------------------------------------
// Mathematical Incidents: RF Smoothing (Exponential Moving Average)
// -------------------------------------------------------------
void updateRfFilter(int rawRssi, float rawSnr) {
  // Alpha = 0.2 gives 80% smoothing weight to history, 20% to latest impulse
  const float ALPHA = 0.20f;
  if (!rfFilterInit) {
    filteredRssi = (float)rawRssi;
    filteredSnr  = rawSnr;
    rfFilterInit = true;
  } else {
    filteredRssi = (ALPHA * (float)rawRssi) + ((1.0f - ALPHA) * filteredRssi);
    filteredSnr  = (ALPHA * rawSnr) + ((1.0f - ALPHA) * filteredSnr);
  }
}
