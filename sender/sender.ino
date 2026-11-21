#include <SPI.h>
#include <LoRa.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "wiring_private.h" // Needed for pinPeripheral SAMD21 SERCOM routing

// -------------------------------------------------------------
// Arduino MKR WAN 1310 - Sender Node with OLED, Menu, LEDs & GPS
// -------------------------------------------------------------

#define NODE_ID 3

// LoRa Frequency (match receiver and repeater: 868E6, 915E6, or 433E6)
#define LORA_FREQUENCY 868E6
#define LORA_SYNC_WORD 0x12
#define LORA_SPREADING_FACTOR 8
#define LORA_SIGNAL_BANDWIDTH 125E3

// Pin Definitions - LEDs
#define LED_GREEN_PIN  3
#define LED_YELLOW_PIN 4
#define LED_RED_PIN    5

// Pin Definitions - 4 Navigation Buttons (Internal Pull-Up: Active LOW)
#define BTN_UP_PIN     1
#define BTN_DOWN_PIN   2
#define BTN_LEFT_PIN   6
#define BTN_RIGHT_PIN  7

// Pin Definition - Humidity Sensor (Analog Pin A2)
#define HUMIDITY_SENSOR_PIN A2

// Hardware Serial1 for MKR WAN 1310 (NEO-6M GPS)
// Pin 13 = RX (Connect to NEO-6M TX)
// Pin 14 = TX (Connect to NEO-6M RX)
#define GPS_SERIAL Serial1
#define GPS_BAUD   9600

// Hardware Serial (SERCOM0) for Arduino Nano RP2040 Connect IMU Telemetry
// Pin A3 = RX (Connect to Nano RP2040 TX Pin / Pin 1)
// Pin A4 = TX (Optional / Unused for RX-only telemetry)
// Peripheral multiplexing: A3 = PA04 (SERCOM0/PAD[0]), A4 = PA05 (SERCOM0/PAD[1])
#define NANO_RX_PIN A3
#define NANO_TX_PIN A4
#define NANO_BAUD   115200

// UART configuration: SERCOM0, RX on PAD[0], TX on PAD[2]
Uart NanoSerial(&sercom0, NANO_RX_PIN, NANO_TX_PIN, SERCOM_RX_PAD_0, UART_TX_PAD_2);

void SERCOM0_Handler() {
  NanoSerial.IrqHandler();
}

// OLED Display Configuration (SSD1306 128x64 I2C, Address 0x3C)
// Dedicated connection via standard I2C bus: SDA (Pin 11), SCL (Pin 12)
#define SCREEN_WIDTH     128
#define SCREEN_HEIGHT    64
#define OLED_RESET       -1
#define OLED_I2C_ADDRESS 0x3C
#define DISPLAY_INTERVAL 400

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
bool oledDetected = false;

// Menu Navigation
// Total 5 Pages:
// Page 0: Status Overview (Node ID, Packet count, Fix status, Sub-menu view)
// Page 1: Physical Sensors (A2 Humidity sensor, Temp, Battery)
// Page 2: IMU 6-DOF Telemetry (Accel & Gyro from Nano RP2040 via Serial)
// Page 3: GPS Telemetry (Latitude, Longitude, Sats, Fix)
// Page 4: LoRa TX Telemetry (Frequency, Power, SF, Interval)
const int TOTAL_PAGES = 5;
int currentPage = 0;
int subOption = 0; // Controlled via UP / DOWN buttons

// Button Debounce State
bool lastBtnUpState    = HIGH;
bool lastBtnDownState  = HIGH;
bool lastBtnLeftState  = HIGH;
bool lastBtnRightState = HIGH;
unsigned long lastDebounceTimeUp    = 0;
unsigned long lastDebounceTimeDown  = 0;
unsigned long lastDebounceTimeLeft  = 0;
unsigned long lastDebounceTimeRight = 0;
const unsigned long DEBOUNCE_DELAY  = 50; // ms

// LoRa Transmission Intervals & State
// Collision Probability Math:
// Pure ALOHA packet success rate: S = G * exp(-2G), where G = lambda * ToA.
// For ToA ~ 430ms, interval must exceed 2 * ToA with stochastic spread >= ToA
// to prevent persistent phase lock among multiple nodes.
const unsigned long SEND_INTERVAL = 4000;
unsigned long currentInterval = SEND_INTERVAL;
unsigned long packetCounter = 0;
unsigned long lastSendTime = 0;
unsigned long lastDisplayUpdate = 0;

// Non-blocking Transmission State Machine
enum TxState {
  STATE_IDLE,
  STATE_AWAIT_ACK
};
TxState currentTxState = STATE_IDLE;
unsigned long ackWaitStartTime = 0;
String lastTransmittedPayload = "";

// GPS State & Telemetry
String gpsLat = "--";
String gpsLon = "--";
String gpsFix = "0";       // "1" = Locked, "0" = Searching
int satellitesTracked = 0;
unsigned long gpsCharCount = 0;
String nmeaLine = "";

// Sensor Readings State
float currentHumidity = 0.0;
float currentTemp = 24.5;
int currentBattery = 100;

// IMU State (from Arduino Nano RP2040 Connect via Serial SERCOM0 on Pin A3)
struct IMUData {
  float ax, ay, az; // Accelerometer (g)
  float gx, gy, gz; // Gyroscope (deg/s)
  bool available;
  unsigned long lastReceiveTime;
} imuData = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, false, 0};

String nanoSerialLine = "";

// ADR (Adaptive Data Rate) & ACK Tracking
int currentSF = LORA_SPREADING_FACTOR; // Spreading Factor (7 to 10)
int currentTxPower = 17;        // Transmit power (14 to 20 dBm)
bool lastPacketAcked = false;
int ackWaitWindowMs = 1500;     // Listen window for ACK after TX (increased for 2-hop relay round-trip)
int consecutiveAcks = 0;       // Consecutive successful ACKs
int consecutiveMisses = 0;     // Consecutive missed ACKs
int lastAckRssi = 0;           // Signal strength from ACK
float lastAckSnr = 0.0;        // SNR from ACK
unsigned long totalAckCount = 0;

// High-Precision Ping / Latency Tracking (Microseconds & Milliseconds)
unsigned long pingStartTimeMicros = 0;
unsigned long lastPingRttUs = 0;
float lastPingRttMs = 0.0;
String lastPingRoute = "Direct";

// Function Prototypes
void processGPS();
void parseGPGGA(const String& sentence);
void parseGPRMC(const String& sentence);
float convertNMEACoord(const String& rawCoord, const String& direction);
void processNanoSerial();
void parseIMULine(const String& line);
void readSensors();
void updateStatusLEDs();
void handleButtons();
void updateOLED();
void transmitLoRaPacket();
void processAckStateMachine();
void printDiagnostics();
void applyADR(int ackRssi, float ackSnr, bool success);

void setup() {
  // Initialize USB Serial for debugging
  Serial.begin(115200);

  // Initialize LEDs
  pinMode(LED_GREEN_PIN, OUTPUT);
  pinMode(LED_YELLOW_PIN, OUTPUT);
  pinMode(LED_RED_PIN, OUTPUT);
  digitalWrite(LED_GREEN_PIN, LOW);
  digitalWrite(LED_YELLOW_PIN, LOW);
  digitalWrite(LED_RED_PIN, HIGH); // Red ON indicating booting/searching

  // Initialize 4 Navigation Buttons with internal pull-up (active LOW)
  // UP (D1), DOWN (D2), LEFT (D6), RIGHT (D7)
  pinMode(BTN_UP_PIN, INPUT_PULLUP);
  pinMode(BTN_DOWN_PIN, INPUT_PULLUP);
  pinMode(BTN_LEFT_PIN, INPUT_PULLUP);
  pinMode(BTN_RIGHT_PIN, INPUT_PULLUP);

  // Initialize GPS Serial
  GPS_SERIAL.begin(GPS_BAUD);

  // Initialize Hardware Serial for Nano RP2040 on Pins A3 (RX) / A4 (TX)
  // Ensure Pin A3 (PA04) input buffer is enabled for SERCOM0 reception
  pinMode(NANO_RX_PIN, INPUT_PULLUP);
  NanoSerial.begin(NANO_BAUD);
  // Assign A3 (PA04) to SERCOM0 peripheral
  pinPeripheral(NANO_RX_PIN, PIO_SERCOM_ALT);
  pinPeripheral(NANO_TX_PIN, PIO_SERCOM_ALT);

  // Initialize I2C Bus dedicated to SSD1306 OLED (Pins 11 SDA, 12 SCL)
  Wire.begin();

  // Allow up to 2 seconds for Serial Monitor to attach if connected
  unsigned long startWait = millis();
  while (!Serial && (millis() - startWait < 2000)) {
    // waiting...
  }

  Serial.println("==========================================");
  Serial.println(" Arduino MKR WAN 1310 - Sender Node (v3) ");
  Serial.println("==========================================");

  // Initialize OLED Display
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDRESS)) {
    Serial.println("[WARNING] SSD1306 allocation failed or not detected at 0x3C.");
    oledDetected = false;
  } else {
    oledDetected = true;
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(15, 20);
    display.println("LORA SENDER NODE");
    display.setCursor(25, 35);
    display.println("Initializing...");
    display.display();
    delay(1000);
  }

  // Initialize LoRa Radio
  Serial.print("Initializing LoRa at ");
  Serial.print(LORA_FREQUENCY / 1E6);
  Serial.println(" MHz...");

  if (!LoRa.begin(LORA_FREQUENCY)) {
    Serial.println("[ERROR] Starting LoRa failed! Check antenna & hardware.");
    if (oledDetected) {
      display.clearDisplay();
      display.setCursor(10, 25);
      display.println("LoRa INIT FAILED!");
      display.display();
    }
    while (1) {
      digitalWrite(LED_RED_PIN, HIGH);
      delay(300);
      digitalWrite(LED_RED_PIN, LOW);
      delay(300);
    }
  }

  LoRa.setTxPower(17);
  LoRa.setSpreadingFactor(LORA_SPREADING_FACTOR);
  LoRa.setSignalBandwidth(LORA_SIGNAL_BANDWIDTH);
  LoRa.setSyncWord(LORA_SYNC_WORD);
  LoRa.enableCrc(); // Enable hardware payload CRC verification

  // Seed pseudo-random generator with analog noise to eliminate boot phase lock
  randomSeed(analogRead(A1) ^ micros());

  Serial.println("[SUCCESS] LoRa Initialized successfully.");
  Serial.println("[INFO] GPS on Serial1 (Pin 13 RX) at 9600 baud.");
  Serial.println("[INFO] Nano RP2040 IMU on Serial (Pin A3 RX) at 115200 baud.");
  Serial.println("[INFO] Buttons: UP(D1), DOWN(D2), LEFT(D6), RIGHT(D7).");
  Serial.println("[INFO] LEDs: D3 (G), D4 (Y), D5 (R). Humidity: Pin A2.");
  Serial.println("------------------------------------------");

  // Initial sensor read
  readSensors();
  updateStatusLEDs();

  if (oledDetected) {
    updateOLED();
  }
}

void loop() {
  // 1. Continuously process incoming GPS NMEA sentences
  processGPS();

  // 2. Continuously process incoming IMU Serial telemetry from Nano RP2040
  processNanoSerial();

  // 3. Handle 4-way button navigation:
  //    LEFT/RIGHT: Switch pages
  //    UP/DOWN: Sub-menu scrolling / detail toggles
  handleButtons();

  // 4. Check IMU connection timeout (if no packet for > 2 seconds, mark offline)
  if (imuData.available && (millis() - imuData.lastReceiveTime > 2000)) {
    imuData.available = false;
  }

  // 5. Service the non-blocking ACK receive state machine
  processAckStateMachine();

  // 6. Periodic LoRa transmission & sensor acquisition
  unsigned long currentTime = millis();
  if (currentTxState == STATE_IDLE && (currentTime - lastSendTime >= currentInterval)) {
    lastSendTime = currentTime;
    packetCounter++;
    // CAD-assisted / Slotted random backoff jitter window >= Frame ToA (430ms)
    // Random backoff [0, 1500ms] gives S >= 4 slots of 430ms, reducing P_collision to < 10%
    currentInterval = SEND_INTERVAL + random(0, 1500);

    // Read physical sensors
    readSensors();

    // Transmit packet via LoRa asynchronously
    transmitLoRaPacket();

    // Refresh display immediately upon transmission
    if (oledDetected) {
      updateOLED();
    }
  }

  // 7. Periodic display refresh (every 400 ms)
  if (oledDetected && (millis() - lastDisplayUpdate >= DISPLAY_INTERVAL)) {
    lastDisplayUpdate = millis();
    updateOLED();
  }
}

// -------------------------------------------------------------
// Sensor Acquisition & LED Status
// -------------------------------------------------------------
void readSensors() {
  // Read analog humidity sensor on A2 (MKR 1310 10-bit ADC: 0 - 1023)
  int rawAnalog = analogRead(HUMIDITY_SENSOR_PIN);
  currentHumidity = ((float)rawAnalog / 1023.0) * 100.0;

  // Placeholder ambient temperature with slight realistic fluctuation
  currentTemp = 24.5 + (random(-25, 26) / 10.0);

  // Mathematical Battery State-of-Charge (SoC):
  // Reads internal ADC_BATTERY pin if hardware supported, or computes
  // exponential-discharge model based on accumulated packet transmit counts
  #if defined(ADC_BATTERY)
    int rawBat = analogRead(ADC_BATTERY);
    // MKR WAN 1310 battery voltage divider: 3.3V reference, 10-bit ADC, ~1.2x voltage divider
    float vBat = (rawBat * 3.3f / 1023.0f) * 1.206f;
    // Map LiPo cell voltage (3.27V empty to 4.20V full) via linear interpolation
    currentBattery = constrain((int)(((vBat - 3.27f) / (4.20f - 3.27f)) * 100.0f), 0, 100);
  #else
    // Monotonic exponential decay model: SoC(k) = 100 * exp(-k / 5000)
    currentBattery = constrain((int)(100.0f * exp(-((float)packetCounter) / 5000.0f)), 15, 100);
  #endif

  // Update Status LEDs according to operational state
  updateStatusLEDs();
}

void updateStatusLEDs() {
  // Green LED (D3)  = Blinks on active LoRa TX
  // Yellow LED (D4) = GPS Fix status (ON when 3D locked, OFF when searching)
  // Red LED (D5)    = GPS searching indicator (ON when searching, OFF when locked)
  if (gpsFix == "1") {
    digitalWrite(LED_YELLOW_PIN, HIGH);
    digitalWrite(LED_RED_PIN, LOW);
  } else {
    digitalWrite(LED_YELLOW_PIN, LOW);
    digitalWrite(LED_RED_PIN, HIGH);
  }
}

// -------------------------------------------------------------
// Nano RP2040 IMU Telemetry (Serial Stream on Pin A3)
// -------------------------------------------------------------
void processNanoSerial() {
  while (NanoSerial.available()) {
    char c = NanoSerial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (nanoSerialLine.length() > 0) {
        parseIMULine(nanoSerialLine);
      }
      nanoSerialLine = "";
    } else {
      if (nanoSerialLine.length() < 80) {
        nanoSerialLine += c;
      }
    }
  }
}

void parseIMULine(const String& line) {
  // Format: "IMU:ax,ay,az,gx,gy,gz" or simple CSV "ax,ay,az,gx,gy,gz"
  String data = line;
  if (data.startsWith("IMU:")) {
    data = data.substring(4);
  }

  // Split by comma
  int c1 = data.indexOf(',');
  int c2 = data.indexOf(',', c1 + 1);
  int c3 = data.indexOf(',', c2 + 1);
  int c4 = data.indexOf(',', c3 + 1);
  int c5 = data.indexOf(',', c4 + 1);

  if (c1 > 0 && c2 > 0 && c3 > 0 && c4 > 0 && c5 > 0) {
    imuData.ax = data.substring(0, c1).toFloat();
    imuData.ay = data.substring(c1 + 1, c2).toFloat();
    imuData.az = data.substring(c2 + 1, c3).toFloat();
    imuData.gx = data.substring(c3 + 1, c4).toFloat();
    imuData.gy = data.substring(c4 + 1, c5).toFloat();
    imuData.gz = data.substring(c5 + 1).toFloat();
    imuData.available = true;
    imuData.lastReceiveTime = millis();
  }
}

// -------------------------------------------------------------
// LoRa Packet Transmission & Non-blocking ACK FSM
// -------------------------------------------------------------
void transmitLoRaPacket() {
  // Blink Green LED (D3) during transmission
  digitalWrite(LED_GREEN_PIN, HIGH);

  // Construct structured telemetry payload
  String payload = "NODE:" + String(NODE_ID) +
                   "|PKT:" + String(packetCounter) +
                   "|TEMP:" + String(currentTemp, 1) +
                   "|HUM:" + String(currentHumidity, 1) +
                   "|BAT:" + String(currentBattery) +
                   "|LAT:" + gpsLat +
                   "|LON:" + gpsLon +
                   "|FIX:" + gpsFix;

  // Append IMU accelerometer & gyroscope data if available
  if (imuData.available) {
    payload += "|ACC:" + String(imuData.ax, 2) + "," + String(imuData.ay, 2) + "," + String(imuData.az, 2) +
               "|GYR:" + String(imuData.gx, 1) + "," + String(imuData.gy, 1) + "," + String(imuData.gz, 1);
  }

  // Append current ADR parameters
  payload += "|SF:" + String(currentSF) + "|PWR:" + String(currentTxPower);

  // Append Ping RTT in microseconds if available from previous measurement
  if (lastPingRttUs > 0) {
    payload += "|RTT:" + String(lastPingRttUs);
  }

  lastTransmittedPayload = payload;

  // Transmit via LoRa P2P
  LoRa.beginPacket();
  LoRa.print(payload);
  pingStartTimeMicros = micros(); // Capture microsecond timestamp at transmission start
  LoRa.endPacket();

  digitalWrite(LED_GREEN_PIN, LOW);

  // Transition to non-blocking ACK listening state
  lastPacketAcked = false;
  currentTxState = STATE_AWAIT_ACK;
  ackWaitStartTime = millis();

  // Set LoRa to receive mode
  LoRa.receive();
}

void processAckStateMachine() {
  if (currentTxState != STATE_AWAIT_ACK) {
    return;
  }

  // Check for received LoRa packet non-blockingly
  int packetSize = LoRa.parsePacket();
  if (packetSize) {
    String ackPayload = "";
    while (LoRa.available()) {
      ackPayload += (char)LoRa.read();
    }

    // Check if ACK belongs to this node & this packet
    // Expected ACK: "ACK:<nodeId>|PKT:<pktNum>|RSSI:<rssi>|SNR:<snr>"
    if (ackPayload.startsWith("ACK:")) {
      int idxPkt = ackPayload.indexOf("|PKT:");
      int idxRssi = ackPayload.indexOf("|RSSI:");
      int idxSnr = ackPayload.indexOf("|SNR:");

      if (idxPkt > 0) {
        String ackNode = ackPayload.substring(4, idxPkt);
        String ackPktStr = "";
        if (idxRssi > 0) {
          ackPktStr = ackPayload.substring(idxPkt + 5, idxRssi);
        } else {
          ackPktStr = ackPayload.substring(idxPkt + 5);
        }

        if (ackNode.toInt() == NODE_ID && (unsigned long)ackPktStr.toInt() == packetCounter) {
          lastPacketAcked = true;
          totalAckCount++;

          // Measure high-precision round trip time in microseconds (us) & milliseconds (ms)
          unsigned long pingEndTimeMicros = micros();
          if (pingEndTimeMicros >= pingStartTimeMicros) {
            lastPingRttUs = pingEndTimeMicros - pingStartTimeMicros;
          } else {
            // Handle 32-bit micros() rollover (~71 minutes)
            lastPingRttUs = (0xFFFFFFFF - pingStartTimeMicros) + pingEndTimeMicros + 1;
          }
          lastPingRttMs = (float)lastPingRttUs / 1000.0f;

          // Check if relayed
          int idxRelay = ackPayload.indexOf("|RELAY:");
          if (idxRelay > 0) {
            lastPingRoute = ackPayload.substring(idxRelay + 7);
            int nextPipe = lastPingRoute.indexOf('|');
            if (nextPipe > 0) lastPingRoute = lastPingRoute.substring(0, nextPipe);
          } else {
            lastPingRoute = "Direct";
          }

          if (idxRssi > 0 && idxSnr > 0) {
            lastAckRssi = ackPayload.substring(idxRssi + 6, idxSnr).toInt();
            lastAckSnr = ackPayload.substring(idxSnr + 5).toFloat();
          } else {
            lastAckRssi = LoRa.packetRssi();
            lastAckSnr = LoRa.packetSnr();
          }

          applyADR(lastAckRssi, lastAckSnr, true);
          currentTxState = STATE_IDLE;
          printDiagnostics();
          if (oledDetected) {
            updateOLED();
          }
          return;
        }
      }
    }
  }

  // Check timeout without blocking loop
  if (millis() - ackWaitStartTime >= (unsigned long)ackWaitWindowMs) {
    applyADR(0, 0, false);
    currentTxState = STATE_IDLE;
    printDiagnostics();
    if (oledDetected) {
      updateOLED();
    }
  }
}

void printDiagnostics() {
  // Diagnostics printed to Serial Monitor
  Serial.println("------------------------------------------");
  Serial.print("[TX] Packet #");
  Serial.print(packetCounter);
  Serial.println(" sent via LoRa:");
  Serial.print("     Payload   : ");
  Serial.println(lastTransmittedPayload);
  Serial.print("     Sensors   : Humidity(A2) = ");
  Serial.print(currentHumidity, 1);
  Serial.print("% | Temp = ");
  Serial.print(currentTemp, 1);
  Serial.println("C");
  if (imuData.available) {
    Serial.print("     IMU (A3)  : Acc[");
    Serial.print(imuData.ax, 2); Serial.print(",");
    Serial.print(imuData.ay, 2); Serial.print(",");
    Serial.print(imuData.az, 2); Serial.print("] Gyr[");
    Serial.print(imuData.gx, 1); Serial.print(",");
    Serial.print(imuData.gy, 1); Serial.print(",");
    Serial.print(imuData.gz, 1); Serial.println("]");
  } else {
    Serial.println("     IMU (A3)  : NO DATA RECEIVED");
  }
  Serial.print("     GPS Stat  : ");
  if (gpsFix == "1") {
    Serial.print("3D LOCKED | Sats: ");
    Serial.print(satellitesTracked);
    Serial.print(" | Lat: ");
    Serial.print(gpsLat);
    Serial.print(", Lon: ");
    Serial.println(gpsLon);
  } else {
    Serial.print("SEARCHING (No Satellite Lock) | Chars: ");
    Serial.println(gpsCharCount);
  }
  Serial.print("     ADR & Link: SF=");
  Serial.print(currentSF);
  Serial.print(" | Power=");
  Serial.print(currentTxPower);
  Serial.print(" dBm | ACK=");
  if (lastPacketAcked) {
    Serial.print("YES (RSSI: ");
    Serial.print(lastAckRssi);
    Serial.print(" dBm, SNR: ");
    Serial.print(lastAckSnr, 1);
    Serial.println(" dB)");
    Serial.print("     Ping (RTT): ");
    Serial.print(lastPingRttMs, 2);
    Serial.print(" ms (");
    Serial.print(lastPingRttUs);
    Serial.print(" us) [Via: ");
    Serial.print(lastPingRoute);
    Serial.println("]");
  } else {
    Serial.println("NO (Missed)");
  }
  Serial.println("------------------------------------------");
}

void applyADR(int ackRssi, float ackSnr, bool success) {
  // Spreading Factor locked to LORA_SPREADING_FACTOR to ensure sender, repeater,
  // and receiver are ALWAYS on the exact same RF modulation and never desync.
  currentSF = LORA_SPREADING_FACTOR;
  LoRa.setSpreadingFactor(LORA_SPREADING_FACTOR);

  if (success) {
    consecutiveAcks++;
    consecutiveMisses = 0;

    // With solid link margin, run at standard 17 dBm
    if (consecutiveAcks >= 3) {
      currentTxPower = 17;
      LoRa.setTxPower(currentTxPower);
      consecutiveAcks = 0;
    }
  } else {
    consecutiveMisses++;
    consecutiveAcks = 0;

    // If ACKs are missed (or receiver is running in listen-only mode),
    // boost RF power to 20 dBm (maximum legal power) while STAYING at defined SF.
    if (consecutiveMisses >= 2) {
      currentTxPower = 20;
      LoRa.setTxPower(currentTxPower);
      Serial.println("[ADR] Boosted TxPower to 20 dBm (SF locked to " + String(LORA_SPREADING_FACTOR) + ")");
      consecutiveMisses = 0;
    }
  }
}

// -------------------------------------------------------------
// Button Handling & 4-Way Menu Navigation
// -------------------------------------------------------------
void handleButtons() {
  int readingUp    = digitalRead(BTN_UP_PIN);
  int readingDown  = digitalRead(BTN_DOWN_PIN);
  int readingLeft  = digitalRead(BTN_LEFT_PIN);
  int readingRight = digitalRead(BTN_RIGHT_PIN);
  unsigned long now = millis();

  // Button UP (D1): Scroll sub-options / increase detail
  if (readingUp != lastBtnUpState) {
    lastDebounceTimeUp = now;
  }
  if ((now - lastDebounceTimeUp) > DEBOUNCE_DELAY) {
    static int buttonStateUp = HIGH;
    if (readingUp != buttonStateUp) {
      buttonStateUp = readingUp;
      if (buttonStateUp == LOW) {
        subOption = (subOption > 0) ? subOption - 1 : 2;
        if (oledDetected) updateOLED();
        Serial.print("[MENU] UP pressed -> Sub-option: ");
        Serial.println(subOption);
      }
    }
  }
  lastBtnUpState = readingUp;

  // Button DOWN (D2): Scroll sub-options / decrease detail
  if (readingDown != lastBtnDownState) {
    lastDebounceTimeDown = now;
  }
  if ((now - lastDebounceTimeDown) > DEBOUNCE_DELAY) {
    static int buttonStateDown = HIGH;
    if (readingDown != buttonStateDown) {
      buttonStateDown = readingDown;
      if (buttonStateDown == LOW) {
        subOption = (subOption + 1) % 3;
        if (oledDetected) updateOLED();
        Serial.print("[MENU] DOWN pressed -> Sub-option: ");
        Serial.println(subOption);
      }
    }
  }
  lastBtnDownState = readingDown;

  // Button LEFT (D6): Previous Page
  if (readingLeft != lastBtnLeftState) {
    lastDebounceTimeLeft = now;
  }
  if ((now - lastDebounceTimeLeft) > DEBOUNCE_DELAY) {
    static int buttonStateLeft = HIGH;
    if (readingLeft != buttonStateLeft) {
      buttonStateLeft = readingLeft;
      if (buttonStateLeft == LOW) {
        currentPage = (currentPage - 1 + TOTAL_PAGES) % TOTAL_PAGES;
        subOption = 0;
        if (oledDetected) updateOLED();
        Serial.print("[MENU] LEFT pressed -> Page ");
        Serial.println(currentPage + 1);
      }
    }
  }
  lastBtnLeftState = readingLeft;

  // Button RIGHT (D7): Next Page
  if (readingRight != lastBtnRightState) {
    lastDebounceTimeRight = now;
  }
  if ((now - lastDebounceTimeRight) > DEBOUNCE_DELAY) {
    static int buttonStateRight = HIGH;
    if (readingRight != buttonStateRight) {
      buttonStateRight = readingRight;
      if (buttonStateRight == LOW) {
        currentPage = (currentPage + 1) % TOTAL_PAGES;
        subOption = 0;
        if (oledDetected) updateOLED();
        Serial.print("[MENU] RIGHT pressed -> Page ");
        Serial.println(currentPage + 1);
      }
    }
  }
  lastBtnRightState = readingRight;
}

// -------------------------------------------------------------
// OLED Display Rendering
// -------------------------------------------------------------
void updateOLED() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  // Header Bar
  display.setTextSize(1);
  display.setCursor(0, 0);

  switch (currentPage) {
    case 0:
      display.print("SENDER NODE [1/5]");
      break;
    case 1:
      display.print("SENSORS     [2/5]");
      break;
    case 2:
      display.print("IMU 6-DOF   [3/5]");
      break;
    case 3:
      display.print("GPS FIX     [4/5]");
      break;
    case 4:
      display.print("RADIO / TX  [5/5]");
      break;
  }

  // Separator rule
  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);

  // Screen Pages
  if (currentPage == 0) {
    // Page 0: Status Overview
    display.setCursor(0, 14);
    display.print("Node ID   : #");
    display.print(NODE_ID);

    display.setCursor(0, 25);
    display.print("TX Packets: ");
    display.print(packetCounter);

    display.setCursor(0, 36);
    display.print("GPS State : ");
    display.print(gpsFix == "1" ? "LOCKED" : "SEARCHING");

    display.setCursor(0, 47);
    display.print("IMU Serial: ");
    display.print(imuData.available ? "ONLINE" : "NO LINK");

    display.setCursor(0, 56);
    display.print("<L/R:Page  U/D:Nav>");

  } else if (currentPage == 1) {
    // Page 1: Physical & Telemetry Sensors
    display.setCursor(0, 15);
    display.print("Humidity (A2):");
    display.setCursor(0, 25);
    display.setTextSize(2);
    display.print(currentHumidity, 1);
    display.print("%");

    display.setTextSize(1);
    display.setCursor(0, 44);
    display.print("Temp: ");
    display.print(currentTemp, 1);
    display.print((char)247);
    display.print("C");

    display.setCursor(0, 54);
    display.print("Bat : ");
    display.print(currentBattery);
    display.print("%");

  } else if (currentPage == 2) {
    // Page 2: IMU Telemetry with subOption toggle
    display.setCursor(0, 13);
    display.print("IMU LINK: ");
    display.print(imuData.available ? "ONLINE (A3)" : "WAITING...");

    if (subOption == 0) {
      // Summary View
      display.setCursor(0, 25);
      display.print("Acc:");
      display.print(imuData.ax, 1); display.print(",");
      display.print(imuData.ay, 1); display.print(",");
      display.print(imuData.az, 1); display.print("g");

      display.setCursor(0, 37);
      display.print("Gyr:");
      display.print((int)imuData.gx); display.print(",");
      display.print((int)imuData.gy); display.print(",");
      display.print((int)imuData.gz); display.print("d/s");

      display.setCursor(0, 52);
      display.print("[U/D: Detail View]");
    } else if (subOption == 1) {
      // Accelerometer Detail
      display.setCursor(0, 25);
      display.print("Acc X: "); display.print(imuData.ax, 2); display.print(" g");
      display.setCursor(0, 36);
      display.print("Acc Y: "); display.print(imuData.ay, 2); display.print(" g");
      display.setCursor(0, 47);
      display.print("Acc Z: "); display.print(imuData.az, 2); display.print(" g");
      display.setCursor(0, 56);
      display.print("[1/2 Accel View]");
    } else {
      // Gyroscope Detail
      display.setCursor(0, 25);
      display.print("Gyr X: "); display.print(imuData.gx, 1); display.print(" d/s");
      display.setCursor(0, 36);
      display.print("Gyr Y: "); display.print(imuData.gy, 1); display.print(" d/s");
      display.setCursor(0, 47);
      display.print("Gyr Z: "); display.print(imuData.gz, 1); display.print(" d/s");
      display.setCursor(0, 56);
      display.print("[2/2 Gyro View]");
    }

  } else if (currentPage == 3) {
    // Page 3: GPS Telemetry
    display.setCursor(0, 15);
    display.print("Fix  : ");
    display.print(gpsFix == "1" ? "3D LOCKED" : "SEARCHING");

    display.setCursor(0, 27);
    display.print("Sats : ");
    display.print(satellitesTracked);

    display.setCursor(0, 39);
    display.print("Lat  : ");
    display.print(gpsLat);

    display.setCursor(0, 51);
    display.print("Lon  : ");
    display.print(gpsLon);

  } else if (currentPage == 4) {
    // Page 4: Radio & Ping Telemetry
    display.setCursor(0, 14);
    display.print("SF:");
    display.print(currentSF);
    display.print(" Pwr:");
    display.print(currentTxPower);
    display.print("dBm");

    display.setCursor(0, 26);
    display.print("Ping: ");
    if (lastPacketAcked && lastPingRttUs > 0) {
      display.print(lastPingRttMs, 1);
      display.print("ms");
    } else {
      display.print("Waiting...");
    }

    display.setCursor(0, 38);
    display.print("RTT : ");
    if (lastPacketAcked && lastPingRttUs > 0) {
      display.print(lastPingRttUs);
      display.print("us");
    } else {
      display.print("No ACK");
    }

    display.setCursor(0, 50);
    display.print("Route: ");
    display.print(lastPingRoute);
    display.print(" (");
    display.print(totalAckCount);
    display.print("/");
    display.print(packetCounter);
    display.print(")");
  }

  display.display();
}

// -------------------------------------------------------------
// NMEA GPS Parsing Engine
// -------------------------------------------------------------
void processGPS() {
  while (GPS_SERIAL.available()) {
    char c = GPS_SERIAL.read();
    gpsCharCount++;

    if (c == '\r') continue;
    if (c == '\n') {
      if (nmeaLine.startsWith("$GPGGA") || nmeaLine.startsWith("$GNGGA")) {
        parseGPGGA(nmeaLine);
      } else if (nmeaLine.startsWith("$GPRMC") || nmeaLine.startsWith("$GNRMC")) {
        parseGPRMC(nmeaLine);
      }
      nmeaLine = "";
    } else {
      if (nmeaLine.length() < 120) {
        nmeaLine += c;
      }
    }
  }
}

String getField(const String& data, int index) {
  int start = 0;
  int current = 0;
  for (int i = 0; i <= data.length(); i++) {
    if (i == data.length() || data[i] == ',') {
      if (current == index) {
        return data.substring(start, i);
      }
      current++;
      start = i + 1;
    }
  }
  return "";
}

float convertNMEACoord(const String& rawCoord, const String& direction) {
  if (rawCoord.length() < 4) return 0.0;
  int dotIndex = rawCoord.indexOf('.');
  if (dotIndex == -1) return 0.0;

  int degDigits = dotIndex - 2;
  float degrees = rawCoord.substring(0, degDigits).toFloat();
  float minutes = rawCoord.substring(degDigits).toFloat();
  float decimal = degrees + (minutes / 60.0);

  if (direction == "S" || direction == "W") {
    decimal = -decimal;
  }
  return decimal;
}

void parseGPGGA(const String& sentence) {
  String rawLat     = getField(sentence, 2);
  String dirLat     = getField(sentence, 3);
  String rawLon     = getField(sentence, 4);
  String dirLon     = getField(sentence, 5);
  String fixQuality = getField(sentence, 6);
  String sats       = getField(sentence, 7);

  if (sats.length() > 0) {
    satellitesTracked = sats.toInt();
  }

  if (fixQuality.length() > 0 && fixQuality != "0" && rawLat.length() > 0 && rawLon.length() > 0) {
    float lat = convertNMEACoord(rawLat, dirLat);
    float lon = convertNMEACoord(rawLon, dirLon);
    gpsLat = String(lat, 6);
    gpsLon = String(lon, 6);
    gpsFix = "1";
    updateStatusLEDs();
  } else if (fixQuality == "0") {
    gpsFix = "0";
    updateStatusLEDs();
  }
}

void parseGPRMC(const String& sentence) {
  String status = getField(sentence, 2);
  String rawLat = getField(sentence, 3);
  String dirLat = getField(sentence, 4);
  String rawLon = getField(sentence, 5);
  String dirLon = getField(sentence, 6);

  if (status == "A" && rawLat.length() > 0 && rawLon.length() > 0) {
    float lat = convertNMEACoord(rawLat, dirLat);
    float lon = convertNMEACoord(rawLon, dirLon);
    gpsLat = String(lat, 6);
    gpsLon = String(lon, 6);
    gpsFix = "1";
    updateStatusLEDs();
  } else if (status == "V") {
    if (gpsFix != "1") {
      gpsFix = "0";
      updateStatusLEDs();
    }
  }
}
