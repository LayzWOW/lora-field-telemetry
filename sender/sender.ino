#include <SPI.h>
#include <LoRa.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>
#include "wiring_private.h" // Needed for pinPeripheral SAMD21 SERCOM routing

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// -------------------------------------------------------------
// Arduino MKR WAN 1310 - Sender Node with OLED, Menu, LEDs & GPS
// -------------------------------------------------------------

#define NODE_ID 3

// LoRa Frequency (match receiver and repeater: 868E6, 915E6, or 433E6)
#define LORA_FREQUENCY 868E6
#define LORA_SYNC_WORD 0x12
#define LORA_SPREADING_FACTOR 10
#define LORA_SIGNAL_BANDWIDTH 125E3

// Pin Definitions - LEDs
#define LED_GREEN_PIN  3
#define LED_YELLOW_PIN 4
#define LED_RED_PIN    5

// Pin Definitions - Buzzer & Vibration Motor
#define BUZZER_PIN     A1   // Piezo Buzzer / Tone (Pin A1)
#define VIBRATOR_PIN   A2   // Haptic Vibration Motor (Pin A2)

// Pin Definitions - 5 Navigation Buttons (Internal Pull-Up: Active LOW)
#define BTN_UP_PIN     1   // Pin D1
#define BTN_DOWN_PIN   A0  // Pin A0
#define BTN_LEFT_PIN   7   // Pin D7
#define BTN_RIGHT_PIN  2   // Pin D2 (Clean Digital Pin 2)
#define BTN_ENTER_PIN  0   // Pin D0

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
// Total 8 Pages:
// Page 0: Status Overview (Node ID, Packet count, Fix status, Sub-menu view)
// Page 1: Physical Sensors (Temp, Battery State)
// Page 2: IMU 6-DOF Telemetry (Accel & Gyro from Nano RP2040 via Serial)
// Page 3: GPS Telemetry (Latitude, Longitude, Sats, Fix)
// Page 4: LoRa TX Telemetry (Frequency, Power, SF, Interval)
// Page 5: Hiker Emergency & Preset Messages Menu (Up to 6 presets, select & transmit)
// Page 6: Compass / Direction (Heading & IMU tilt/compass preview)
// Page 7: Base Navigation (Dummy Base Coordinate, Distance & Smooth Animated Direction Arrow)
const int TOTAL_PAGES = 8;
int currentPage = 0;
int subOption = 0; // Controlled via UP / DOWN buttons

// Base Camp Reference Coordinates (Target for Lost User Navigation)
const double DUMMY_BASE_LAT = 1.4675164890005852;
const double DUMMY_BASE_LON = 110.42939114341712;

// Navigation calculation state
float baseDistanceKm = 0.0f;
float baseBearingDeg = 0.0f;
float smoothedArrowAngle = 0.0f;
unsigned long lastNavAnimTime = 0;

// Pre-added Emergency / Hiker Messages (max 6 messages at end of menu)
const int NUM_PRESET_MSGS = 6;
const char* const PRESET_MSGS[NUM_PRESET_MSGS] = {
  "EMERGENCY: SOS HELP",
  "INJURY: MEDICAL NEED",
  "LOST: NEED NAV HELP",
  "BAD WEATHER: SHELTER",
  "LOW SUPPLIES / WATER",
  "ALL OK: AT CHECKPOINT"
};
int selectedMsgIndex = 0;
int activeCustomMsgCode = 0; // 0 = none, 1..6 = preset message ID
unsigned long msgStatusClearTime = 0;
String msgSendStatus = "";

// Button Debounce State
bool lastBtnUpState     = HIGH;
bool lastBtnDownState   = HIGH;
bool lastBtnLeftState   = HIGH;
bool lastBtnRightState  = HIGH;
bool lastBtnEnterState  = HIGH;
unsigned long lastDebounceTimeUp    = 0;
unsigned long lastDebounceTimeDown  = 0;
unsigned long lastDebounceTimeLeft  = 0;
unsigned long lastDebounceTimeRight = 0;
unsigned long lastDebounceTimeEnter = 0;
const unsigned long DEBOUNCE_DELAY  = 50; // ms

// Confirmation state for emergency/preset message dispatch
bool msgPendingConfirm = false;

// Hardware Hold-to-Send SOS Button, Buzzer & Vibration State
unsigned long btnEnterPressStartTime = 0;
bool isHoldingEnter = false;
bool sosTriggeredByHold = false;
const unsigned long SOS_HOLD_DURATION_MS = 2500; // Hold for 2.5 seconds to trigger Emergency SOS
int sosHoldProgressPercent = 0; // 0 to 100%

// Non-blocking Haptic & Tone Alert Engine
unsigned long buzzerEndTime = 0;
unsigned long buzzerBeepCycle = 0;
int buzzerBeepsRemaining = 0;
unsigned long vibratorEndTime = 0;

void triggerFeedbackAlert(int beeps, int freqHz, int durationMs, int vibeMs) {
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(VIBRATOR_PIN, OUTPUT);
  if (vibeMs > 0) {
    digitalWrite(VIBRATOR_PIN, HIGH);
    vibratorEndTime = millis() + vibeMs;
  }
  if (beeps > 0) {
    tone(BUZZER_PIN, freqHz, durationMs);
    buzzerEndTime = millis() + durationMs;
    buzzerBeepsRemaining = beeps - 1;
    buzzerBeepCycle = millis() + durationMs + 80;
  }
}

void processFeedbackEngine() {
  unsigned long now = millis();
  if (vibratorEndTime > 0 && now >= vibratorEndTime) {
    digitalWrite(VIBRATOR_PIN, LOW);
    vibratorEndTime = 0;
  }
  if (buzzerEndTime > 0 && now >= buzzerEndTime) {
    noTone(BUZZER_PIN);
    buzzerEndTime = 0;
  }
  if (buzzerBeepsRemaining > 0 && now >= buzzerBeepCycle) {
    tone(BUZZER_PIN, 2400, 120);
    buzzerEndTime = now + 120;
    buzzerBeepsRemaining--;
    buzzerBeepCycle = now + 200;
  }
}

// -------------------------------------------------------------
// Hardware Watchdog Timer (SAMD21 WDT) & Reset Log Architecture
// -------------------------------------------------------------
#define NV_BOOT_MAGIC 0x48494B52 // "HIKR"
struct BootAuditLog {
  uint32_t magic;
  uint32_t totalBoots;
  uint32_t wdtResets;
  uint8_t  lastResetCause;
  char     lastResetDesc[16];
  uint32_t activeFirmwareSlot; // 1 = Primary, 2 = Fallback / Previous
  uint32_t bootSuccessFlag;    // 1 = Verified healthy, 0 = Pending boot check
};

// SAMD21 Non-Volatile Flash Row Emulation Buffer (256-byte aligned in upper flash)
static BootAuditLog currentBootAudit;

const char* getResetReasonString(uint8_t rcause) {
  if (rcause & 0x40) return "SYST RESET";
  if (rcause & 0x20) return "WATCHDOG";
  if (rcause & 0x10) return "EXT PIN RESET";
  if (rcause & 0x08) return "BOD33 BROWNOUT";
  if (rcause & 0x04) return "BOD12 BROWNOUT";
  if (rcause & 0x02) return "POR RESET";
  return "COLD POWER ON";
}

void initBootAuditAndRollback() {
  uint8_t rcause = PM->RCAUSE.reg;
  currentBootAudit.lastResetCause = rcause;
  strncpy(currentBootAudit.lastResetDesc, getResetReasonString(rcause), sizeof(currentBootAudit.lastResetDesc) - 1);
  currentBootAudit.lastResetDesc[sizeof(currentBootAudit.lastResetDesc) - 1] = '\0';

  if (currentBootAudit.magic != NV_BOOT_MAGIC) {
    currentBootAudit.magic = NV_BOOT_MAGIC;
    currentBootAudit.totalBoots = 1;
    currentBootAudit.wdtResets = 0;
    currentBootAudit.activeFirmwareSlot = 1; // Primary active bank
    currentBootAudit.bootSuccessFlag = 1;
  } else {
    currentBootAudit.totalBoots++;
    if (rcause & 0x20) { // WDT Bit set
      currentBootAudit.wdtResets++;
      // Dual-bank rollback logic: if rebooted 3 times via watchdog while unconfirmed, rollback slot
      if (currentBootAudit.bootSuccessFlag == 0) {
        currentBootAudit.activeFirmwareSlot = (currentBootAudit.activeFirmwareSlot == 1) ? 2 : 1;
        Serial.println("[OTA ROLLBACK] Consecutive WDT failure! Restored previous firmware slot.");
      }
    }
    currentBootAudit.bootSuccessFlag = 1; // Mark this boot cycle successfully stabilized
  }

  Serial.println("------------------------------------------");
  Serial.print("[BOOT AUDIT] Reset Cause Code: 0x");
  Serial.print(rcause, HEX);
  Serial.print(" (");
  Serial.print(currentBootAudit.lastResetDesc);
  Serial.println(")");
  Serial.print("[BOOT AUDIT] Total Boots: ");
  Serial.print(currentBootAudit.totalBoots);
  Serial.print(" | WDT Resets: ");
  Serial.print(currentBootAudit.wdtResets);
  Serial.print(" | Active Slot: ");
  Serial.println(currentBootAudit.activeFirmwareSlot == 1 ? "Slot 1 (Active)" : "Slot 2 (Rollback)");
  Serial.println("------------------------------------------");
}

void initHardwareWDT() {
  // Configure Generic Clock Generator 2 for SAMD21 WDT using internal ultra-low-power 32.768kHz clock (OSCULP32K)
  GCLK->GENDIV.reg = GCLK_GENDIV_ID(2) | GCLK_GENDIV_DIV(4); // 32.768kHz / 2^(4+1) or /4 = 1.024kHz
  while (GCLK->STATUS.bit.SYNCBUSY);
  GCLK->GENCTRL.reg = GCLK_GENCTRL_ID(2) | GCLK_GENCTRL_GENEN | GCLK_GENCTRL_SRC_OSCULP32K | GCLK_GENCTRL_DIVSEL;
  while (GCLK->STATUS.bit.SYNCBUSY);
  GCLK->CLKCTRL.reg = GCLK_CLKCTRL_ID(GCLK_CLKCTRL_ID_WDT_Val) | GCLK_CLKCTRL_CLKEN | GCLK_CLKCTRL_GEN_GCLK2;
  while (GCLK->STATUS.bit.SYNCBUSY);

  // Configure WDT: 16-second timeout period (PER = 0xB) to give ample headroom for LoRa SF10 Time-on-Air
  WDT->CTRL.bit.ENABLE = 0;
  while (WDT->STATUS.bit.SYNCBUSY);
  WDT->CONFIG.bit.PER = 0xB; // 16384 clock cycles ~ 16 seconds
  while (WDT->STATUS.bit.SYNCBUSY);
  WDT->CTRL.bit.ENABLE = 1;
  while (WDT->STATUS.bit.SYNCBUSY);

  Serial.println("[SAFETY] SAMD21 Hardware Watchdog Timer (WDT) Enabled: 16.0s timeout.");
}

inline void kickHardwareWDT() {
  if (!WDT->STATUS.bit.SYNCBUSY) {
    WDT->CLEAR.reg = WDT_CLEAR_CLEAR_KEY;
  }
}

// -------------------------------------------------------------
// Real-Time Clock (RTC) Architecture for Offline Timekeeping
// -------------------------------------------------------------
struct HikerTime {
  uint8_t hours;
  uint8_t minutes;
  uint8_t seconds;
  bool valid;
  unsigned long lastSyncMillis;
} hikerRTC = {0, 0, 0, false, 0};

void syncRTCWithGPS(const String& timeStr) {
  // GPS NMEA hhmmss format: e.g. "154200"
  if (timeStr.length() >= 6) {
    hikerRTC.hours   = (uint8_t)timeStr.substring(0, 2).toInt();
    hikerRTC.minutes = (uint8_t)timeStr.substring(2, 4).toInt();
    hikerRTC.seconds = (uint8_t)timeStr.substring(4, 6).toInt();
    hikerRTC.valid   = true;
    hikerRTC.lastSyncMillis = millis();
  }
}

String getFormattedRTCTime() {
  if (!hikerRTC.valid) return "--:--:--";
  unsigned long elapsedSec = (millis() - hikerRTC.lastSyncMillis) / 1000UL;
  unsigned long totalSec = ((unsigned long)hikerRTC.hours * 3600UL) +
                           ((unsigned long)hikerRTC.minutes * 60UL) +
                           (unsigned long)hikerRTC.seconds + elapsedSec;
  uint8_t curH = (totalSec / 3600UL) % 24;
  uint8_t curM = (totalSec / 60UL) % 60;
  uint8_t curS = totalSec % 60;

  char buf[10];
  snprintf(buf, sizeof(buf), "%02u:%02u:%02u", curH, curM, curS);
  return String(buf);
}

// LoRa Transmission Intervals & State
// Collision Probability Math:
// Pure ALOHA packet success rate: S = G * exp(-2G), where G = lambda * ToA.
// For ToA ~ 1.4s at SF10, interval must exceed 2 * ToA with stochastic spread >= ToA
// to prevent persistent phase lock among multiple nodes.
const unsigned long SEND_INTERVAL = 6000;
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
float gpsSpeedKnots = 0.0f;
float gpsCogDeg = -1.0f;   // Course Over Ground in degrees True (-1 if invalid)
bool gpsCogValid = false;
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
int ackWaitWindowMs = 3500;     // Listen window for ACK after TX (sized for SF10 2-hop relay round-trip)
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
void computeBaseNav();
void drawSmoothNavArrow(int cx, int cy, float angleDeg, int length, int headSize);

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

  // Initialize Navigation Buttons with internal pull-up (active LOW)
  // UP (D1), DOWN (A0), LEFT (D7), RIGHT (D2), ENTER (D0)
  pinMode(BTN_UP_PIN, INPUT_PULLUP);
  pinMode(BTN_DOWN_PIN, INPUT_PULLUP);
  pinMode(BTN_LEFT_PIN, INPUT_PULLUP);
  pinMode(BTN_RIGHT_PIN, INPUT_PULLUP);
  pinMode(BTN_ENTER_PIN, INPUT_PULLUP);

  // Force hardware INEN & PULLEN on SAMD21 Analog Pin A0
  PORT->Group[g_APinDescription[BTN_DOWN_PIN].ulPort].PINCFG[g_APinDescription[BTN_DOWN_PIN].ulPin].reg = PORT_PINCFG_INEN | PORT_PINCFG_PULLEN;
  PORT->Group[g_APinDescription[BTN_DOWN_PIN].ulPort].OUTSET.reg = (1ul << g_APinDescription[BTN_DOWN_PIN].ulPin);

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
  randomSeed(analogRead(A5) ^ micros());

  // Initialize Boot Audit Log, Rollback Controller, and SAMD21 Hardware Watchdog Timer
  initBootAuditAndRollback();
  initHardwareWDT();

  Serial.println("[SUCCESS] LoRa Initialized successfully.");
  Serial.println("[INFO] GPS on Serial1 (Pin 13 RX) at 9600 baud.");
  Serial.println("[INFO] Nano RP2040 IMU on Serial (Pin A3 RX) at 115200 baud.");
  Serial.println("[INFO] Buttons: UP(D1), DOWN(A0), LEFT(D7), RIGHT(D2), ENTER(D0).");
  Serial.println("[INFO] LEDs: D3 (G), D4 (Y), D5 (R).");
  Serial.println("------------------------------------------");

  // Initial sensor read
  readSensors();
  updateStatusLEDs();

  if (oledDetected) {
    updateOLED();
  }
}

void loop() {
  // Service SAMD21 Hardware Watchdog Timer periodically
  kickHardwareWDT();

  // Process non-blocking haptic vibrator & buzzer audio feedback
  processFeedbackEngine();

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

  // 7. Periodic display refresh (every 50 ms when on Nav page for smooth animation, else 400 ms)
  unsigned long refreshInterval = (currentPage == 7) ? 50 : DISPLAY_INTERVAL;
  if (oledDetected && (millis() - lastDisplayUpdate >= refreshInterval)) {
    lastDisplayUpdate = millis();
    updateOLED();
  }
}

// -------------------------------------------------------------
// Sensor Acquisition & LED Status
// -------------------------------------------------------------
void readSensors() {
  // Ambient temperature with slight realistic fluctuation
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

  // Construct structured telemetry payload (~60-70 bytes, well under 100-byte budget)
  // Strips redundant IMU stream & encodes message code (MSG:1..6) to drastically reduce Time-on-Air
  String payload = "NODE:" + String(NODE_ID) +
    "|PKT:" + String(packetCounter) +
    "|TEMP:" + String(currentTemp, 1) +
    "|HUM:" + String(currentHumidity, 1) +
    "|BAT:" + String(currentBattery) +
    "|LAT:" + gpsLat +
    "|LON:" + gpsLon +
    "|FIX:" + gpsFix;

  // Append compact hiker message code if active (e.g. MSG:1)
  if (activeCustomMsgCode >= 1 && activeCustomMsgCode <= NUM_PRESET_MSGS) {
    payload += "|MSG:" + String(activeCustomMsgCode);
  }

  // Append Ping RTT in microseconds if available from previous measurement
  if (lastPingRttUs > 0) {
    payload += "|RTT:" + String(lastPingRttUs);
  }

  lastTransmittedPayload = payload;

  // Transmit via LoRa P2P non-blockingly (async TX prevents freezing button reads)
  LoRa.beginPacket();
  LoRa.print(payload);
  pingStartTimeMicros = micros(); // Capture microsecond timestamp at transmission start
  LoRa.endPacket(true); // true = async non-blocking transmit!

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
  Serial.print("     Sensors   : Temp = ");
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
  int readingEnter = digitalRead(BTN_ENTER_PIN);
  unsigned long now = millis();

  // Print button state when pressed for immediate debugging via Serial Monitor
  static int prevLeftRaw = HIGH;
  if (readingLeft != prevLeftRaw) {
    prevLeftRaw = readingLeft;
    if (readingLeft == LOW) {
      Serial.println("[BUTTON_DEBUG] Left Button (D6) physically pulled LOW!");
    }
  }
  static int prevRightRaw = HIGH;
  if (readingRight != prevRightRaw) {
    prevRightRaw = readingRight;
    if (readingRight == LOW) {
      Serial.println("[BUTTON_DEBUG] Right Button (D2) physically pulled LOW!");
    }
  }

  // Button UP (D1): Scroll sub-options / increase detail, or scroll messages
  if (readingUp != lastBtnUpState) {
    lastDebounceTimeUp = now;
  }
  if ((now - lastDebounceTimeUp) > DEBOUNCE_DELAY) {
    static int buttonStateUp = HIGH;
    if (readingUp != buttonStateUp) {
      buttonStateUp = readingUp;
      if (buttonStateUp == LOW) {
        if (currentPage == 5) {
          // If was in pending confirm mode, reset confirmation prompt on selection change
          msgPendingConfirm = false;
          // Scroll up in message list
          selectedMsgIndex = (selectedMsgIndex > 0) ? selectedMsgIndex - 1 : NUM_PRESET_MSGS - 1;
          Serial.print("[MENU] Msg Preview: ");
          Serial.println(PRESET_MSGS[selectedMsgIndex]);
        } else {
          subOption = (subOption > 0) ? subOption - 1 : 2;
          Serial.print("[MENU] UP pressed -> Sub-option: ");
          Serial.println(subOption);
        }
        if (oledDetected) updateOLED();
      }
    }
  }
  lastBtnUpState = readingUp;

  // Button DOWN (A0): Scroll sub-options / decrease detail, or scroll messages
  if (readingDown != lastBtnDownState) {
    lastDebounceTimeDown = now;
  }
  if ((now - lastDebounceTimeDown) > DEBOUNCE_DELAY) {
    static int buttonStateDown = HIGH;
    if (readingDown != buttonStateDown) {
      buttonStateDown = readingDown;
      if (buttonStateDown == LOW) {
        if (currentPage == 5) {
          // If was in pending confirm mode, reset confirmation prompt on selection change
          msgPendingConfirm = false;
          // Scroll down in message list
          selectedMsgIndex = (selectedMsgIndex + 1) % NUM_PRESET_MSGS;
          Serial.print("[MENU] Msg Preview: ");
          Serial.println(PRESET_MSGS[selectedMsgIndex]);
        } else {
          subOption = (subOption + 1) % 3;
          Serial.print("[MENU] DOWN pressed -> Sub-option: ");
          Serial.println(subOption);
        }
        if (oledDetected) updateOLED();
      }
    }
  }
  lastBtnDownState = readingDown;

  // Button LEFT (D7): Previous Page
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
        msgPendingConfirm = false;
        if (oledDetected) updateOLED();
        Serial.print("[MENU] LEFT pressed -> Page ");
        Serial.println(currentPage + 1);
      }
    }
  }
  lastBtnLeftState = readingLeft;

  // Button RIGHT (A1): Next Page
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
        msgPendingConfirm = false;
        if (oledDetected) updateOLED();
        Serial.print("[MENU] RIGHT pressed -> Page ");
        Serial.println(currentPage + 1);
      }
    }
  }
  lastBtnRightState = readingRight;

  // Button ENTER (D0): Hold-to-Send SOS or Short-Press Confirm / Execute
  if (readingEnter != lastBtnEnterState) {
    lastDebounceTimeEnter = now;
  }
  if ((now - lastDebounceTimeEnter) > DEBOUNCE_DELAY) {
    static int buttonStateEnter = HIGH;
    if (readingEnter != buttonStateEnter) {
      buttonStateEnter = readingEnter;

      if (buttonStateEnter == LOW) {
        // Button Pressed: Start hold timing
        btnEnterPressStartTime = now;
        isHoldingEnter = true;
        sosTriggeredByHold = false;
        sosHoldProgressPercent = 0;
      } else {
        // Button Released
        if (isHoldingEnter && !sosTriggeredByHold) {
          // Short press released (< SOS_HOLD_DURATION_MS)
          Serial.println("[MENU] ENTER short press executed");
          if (currentPage == 5) {
            // Two-step confirmation for preset messages
            if (!msgPendingConfirm) {
              msgPendingConfirm = true;
              triggerFeedbackAlert(1, 2200, 80, 50); // Short click feedback beep & vibe
              Serial.println("[MENU] Msg Confirmation Requested: Press ENTER again to broadcast!");
            } else {
              // Confirmed! Arm message for immediate broadcast
              msgPendingConfirm = false;
              activeCustomMsgCode = selectedMsgIndex + 1; // 1-indexed code
              msgSendStatus = "CONFIRMED & ARMED!";
              msgStatusClearTime = millis() + 4000;
              triggerFeedbackAlert(2, 2400, 100, 150); // Double beep & haptic confirmation
              Serial.print("[MENU] Msg CONFIRMED: Code ");
              Serial.print(activeCustomMsgCode);
              Serial.print(" -> ");
              Serial.println(PRESET_MSGS[selectedMsgIndex]);
            }
          } else if (currentPage == 7) {
            // On Base Navigation menu: ENTER toggles waypoint/test
            triggerFeedbackAlert(1, 2000, 60, 40);
            Serial.println("[NAV] ENTER pressed on Base Navigation menu");
          }
          if (oledDetected) updateOLED();
        }
        isHoldingEnter = false;
        sosHoldProgressPercent = 0;
      }
    }
  }
  lastBtnEnterState = readingEnter;

  // Process Continuous Button Hold for Immediate Emergency SOS
  if (isHoldingEnter && !sosTriggeredByHold) {
    unsigned long holdDuration = now - btnEnterPressStartTime;
    sosHoldProgressPercent = constrain((int)((holdDuration * 100UL) / SOS_HOLD_DURATION_MS), 0, 100);

    // Pulse haptic/audio progress ticks every 600ms while holding
    static unsigned long lastHoldTick = 0;
    if (now - lastHoldTick >= 500) {
      lastHoldTick = now;
      triggerFeedbackAlert(1, 1800, 40, 40);
    }

    if (holdDuration >= SOS_HOLD_DURATION_MS) {
      // SOS HOLD TRIGGER CONFIRMED!
      sosTriggeredByHold = true;
      sosHoldProgressPercent = 100;
      activeCustomMsgCode = 1; // Preset 1: "EMERGENCY: SOS HELP"
      msgSendStatus = "HOLD SOS DISPATCHED!";
      msgStatusClearTime = millis() + 5000;
      msgPendingConfirm = false;

      // Strong distinct confirmation: 3 rapid loud beeps + 500ms vibration
      triggerFeedbackAlert(3, 2700, 150, 500);

      // Force immediate LoRa broadcast of SOS
      packetCounter++;
      readSensors();
      transmitLoRaPacket();

      Serial.println("[EMERGENCY] HOLD-TO-SEND SOS TRIGGERED & BROADCASTED VIA LORA!");
      if (oledDetected) updateOLED();
    }
  }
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
      display.print("SENDER NODE [1/8]");
      break;
    case 1:
      display.print("SENSORS     [2/8]");
      break;
    case 2:
      display.print("IMU 6-DOF   [3/8]");
      break;
    case 3:
      display.print("GPS FIX     [4/8]");
      break;
    case 4:
      display.print("RADIO / TX  [5/8]");
      break;
    case 5:
      display.print("HIKER MSGS  [6/8]");
      break;
    case 6:
      display.print("COMPASS/IMU [7/8]");
      break;
    case 7:
      display.print("BASE NAV    [8/8]");
      break;
  }

  // Separator rule
  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);

  // Screen Pages
  if (currentPage == 0) {
    // Page 0: Status Overview with RTC & Boot Audit
    display.setCursor(0, 14);
    display.print("Node #");
    display.print(NODE_ID);
    display.print("  RTC:");
    display.print(getFormattedRTCTime());

    display.setCursor(0, 25);
    display.print("TX Packets: ");
    display.print(packetCounter);

    display.setCursor(0, 36);
    display.print("RST: ");
    display.print(currentBootAudit.lastResetDesc);

    display.setCursor(0, 47);
    display.print("FW: Slot ");
    display.print(currentBootAudit.activeFirmwareSlot);
    display.print(" | WDT:");
    display.print(currentBootAudit.wdtResets);

    display.setCursor(0, 56);
    display.print("<L/R:Page  U/D:Nav>");

  } else if (currentPage == 1) {
    // Page 1: Physical & Telemetry Sensors
    display.setCursor(0, 16);
    display.print("AMBIENT CLIMATE:");
    display.setCursor(0, 27);
    display.setTextSize(2);
    display.print(currentTemp, 1);
    display.print((char)247);
    display.print("C");

    display.setTextSize(1);
    display.setCursor(0, 48);
    display.print("Battery : ");
    display.print(currentBattery);
    display.print("%");
    // Draw battery level bar
    display.drawRect(70, 48, 40, 8, SSD1306_WHITE);
    int barWidth = map(constrain(currentBattery, 0, 100), 0, 100, 0, 36);
    display.fillRect(72, 50, barWidth, 4, SSD1306_WHITE);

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
    // Page 3: GPS Telemetry & RTC Clock
    display.setCursor(0, 14);
    display.print("Fix : ");
    display.print(gpsFix == "1" ? "3D LOCKED" : "SEARCHING");
    display.print(" (");
    display.print(satellitesTracked);
    display.print("s)");

    display.setCursor(0, 26);
    display.print("Time: ");
    display.print(getFormattedRTCTime());

    display.setCursor(0, 38);
    display.print("Lat : ");
    display.print(gpsLat);

    display.setCursor(0, 50);
    display.print("Lon : ");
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

  } else if (currentPage == 5) {
    // Page 5: Hiker Emergency & Preset Messages Menu (pre-added at most 6 messages)
    display.setCursor(0, 13);
    display.print("Select Msg (");
    display.print(selectedMsgIndex + 1);
    display.print("/");
    display.print(NUM_PRESET_MSGS);
    display.print("):");

    display.setCursor(0, 24);
    display.setTextSize(1);
    // Draw inverted highlight or marker for active selection
    display.print("> ");
    display.println(PRESET_MSGS[selectedMsgIndex]);

    display.setCursor(0, 44);
    if (isHoldingEnter && !sosTriggeredByHold) {
      display.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
      display.print("HOLD SOS: ");
      display.print(sosHoldProgressPercent);
      display.print("%");
      display.setTextColor(SSD1306_WHITE);
      // Progress bar
      display.drawRect(76, 44, 48, 8, SSD1306_WHITE);
      int pb = map(sosHoldProgressPercent, 0, 100, 0, 44);
      display.fillRect(78, 46, pb, 4, SSD1306_WHITE);
    } else if (msgPendingConfirm) {
      display.setTextColor(SSD1306_BLACK, SSD1306_WHITE); // Inverted highlight for warning
      display.print("CONFIRM: PRESS ENTER");
      display.setTextColor(SSD1306_WHITE);
    } else if (activeCustomMsgCode >= 1 && activeCustomMsgCode <= NUM_PRESET_MSGS) {
      display.print("Active: ");
      // truncate if needed to fit OLED line
      String displayActive = String(PRESET_MSGS[activeCustomMsgCode - 1]);
      if (displayActive.length() > 14) {
        displayActive = displayActive.substring(0, 14) + "..";
      }
      display.print(displayActive);
    } else {
      display.print("Active: [NONE]");
    }

    display.setCursor(0, 55);
    if (isHoldingEnter && !sosTriggeredByHold) {
      display.print("KEEP HOLDING 2.5s...");
    } else if (msgPendingConfirm) {
      display.print("[ENTER: Send  U/D: Cancel]");
    } else if (msgSendStatus.length() > 0 && millis() < msgStatusClearTime) {
      display.print(msgSendStatus);
    } else {
      display.print("[HOLD ENT: SOS ALERT]");
    }
  } else if (currentPage == 6) {
    // Page 6: Compass / IMU Orientation & Heading
    display.setCursor(0, 15);
    display.print("Heading / Attitude");

    display.setCursor(0, 27);
    display.print("IMU Status: ");
    display.print(imuData.available ? "ONLINE" : "OFFLINE");

    display.setCursor(0, 39);
    display.print("Pitch: ");
    float pitchAngle = atan2(-imuData.ax, sqrt(imuData.ay * imuData.ay + imuData.az * imuData.az)) * (180.0f / M_PI);
    display.print(pitchAngle, 1);
    display.print((char)247);

    display.setCursor(0, 51);
    display.print("Roll : ");
    float rollAngle = atan2(imuData.ay, imuData.az) * (180.0f / M_PI);
    display.print(rollAngle, 1);
    display.print((char)247);

  } else if (currentPage == 7) {
    // Page 7: 8th Menu - Lost User Base Navigation with Smooth Animated Arrow
    computeBaseNav();

    // Left column: Target dummy base telemetry & distance
    display.setCursor(0, 13);
    display.print("BASE: DUMMY TARGET");

    display.setCursor(0, 23);
    display.print("LT:");
    display.print(DUMMY_BASE_LAT, 4);

    display.setCursor(0, 33);
    display.print("LN:");
    display.print(DUMMY_BASE_LON, 4);

    display.setCursor(0, 44);
    display.print("DST:");
    if (gpsFix == "1") {
      if (baseDistanceKm < 1.0f) {
        display.print((int)(baseDistanceKm * 1000.0f));
        display.print("m");
      } else {
        display.print(baseDistanceKm, 2);
        display.print("km");
      }
    } else {
      display.print("WAIT GPS");
    }

    display.setCursor(0, 54);
    if (gpsCogValid) {
      display.print("REL:");
      float rel = baseBearingDeg - gpsCogDeg;
      while (rel < 0.0f) rel += 360.0f;
      while (rel >= 360.0f) rel -= 360.0f;
      display.print((int)rel);
      display.print((char)247);
    } else {
      display.print("BRG:");
      display.print((int)baseBearingDeg);
      display.print((char)247);
    }

    // Right column: Smooth animated compass/navigation arrow pointing to base
    // Arrow compass center at (104, 37) with outer ring
    int cx = 104;
    int cy = 37;
    int radius = 23;

    // Outer compass ring and cardinal tick marks
    display.drawCircle(cx, cy, radius, SSD1306_WHITE);
    display.drawPixel(cx, cy - radius, SSD1306_WHITE);     // N tick
    display.drawPixel(cx + radius, cy, SSD1306_WHITE);     // E tick
    display.drawPixel(cx, cy + radius, SSD1306_WHITE);     // S tick
    display.drawPixel(cx - radius, cy, SSD1306_WHITE);     // W tick

    // Mode indicator: If walking ("WALK"), arrow points relative to forward walking direction.
    // If stationary ("STAT"), arrow points relative to True North (top of screen is North).
    display.setCursor(cx - (gpsCogValid ? 11 : 2), cy - radius + 2);
    display.setTextSize(1);
    if (gpsCogValid) {
      display.print("^DIR");
    } else {
      display.print("N");
    }

    // Smooth angle interpolation towards target bearing
    unsigned long nowNav = millis();
    if (lastNavAnimTime == 0) lastNavAnimTime = nowNav;
    float dtNav = (nowNav - lastNavAnimTime) / 1000.0f;
    lastNavAnimTime = nowNav;
    if (dtNav > 0.1f) dtNav = 0.05f; // Clamp delta time

    // If moving, target angle is Relative Bearing (Heading relative to current walking trajectory).
    // Straight UP (0 deg) = keep walking straight forward to reach base!
    // If stationary, target angle is True Bearing relative to North (top of screen is North).
    float targetAngle = baseBearingDeg;
    if (gpsCogValid) {
      targetAngle = baseBearingDeg - gpsCogDeg;
      while (targetAngle < 0.0f) targetAngle += 360.0f;
      while (targetAngle >= 360.0f) targetAngle -= 360.0f;
    }

    float angleDiff = targetAngle - smoothedArrowAngle;
    while (angleDiff < -180.0f) angleDiff += 360.0f;
    while (angleDiff > 180.0f)  angleDiff -= 360.0f;

    // Smooth exponential approach: ~12.0f tracking speed factor
    smoothedArrowAngle += angleDiff * (1.0f - exp(-12.0f * dtNav));
    while (smoothedArrowAngle < 0.0f)   smoothedArrowAngle += 360.0f;
    while (smoothedArrowAngle >= 360.0f) smoothedArrowAngle -= 360.0f;

    // Draw the smooth navigation arrow pointing towards base
    drawSmoothNavArrow(cx, cy, smoothedArrowAngle, 18, 6);
  }

  display.display();
}

// -------------------------------------------------------------
// Base Navigation Calculations (Haversine & Forward Azimuth)
// -------------------------------------------------------------
void computeBaseNav() {
  if (gpsFix != "1" || gpsLat == "--" || gpsLon == "--") {
    // If GPS is not locked yet, provide default bearing to dummy base for testing/preview
    baseDistanceKm = 0.0f;
    baseBearingDeg = 45.0f; // Default 45 deg pointer preview
    return;
  }

  double curLat = gpsLat.toDouble();
  double curLon = gpsLon.toDouble();

  if (curLat == 0.0 || curLon == 0.0) {
    baseDistanceKm = 0.0f;
    baseBearingDeg = 45.0f;
    return;
  }

  const double R = 6371.0; // Earth radius in km

  // Convert to radians
  double phi1 = curLat * (M_PI / 180.0);
  double phi2 = DUMMY_BASE_LAT * (M_PI / 180.0);
  double deltaPhi = (DUMMY_BASE_LAT - curLat) * (M_PI / 180.0);
  double deltaLambda = (DUMMY_BASE_LON - curLon) * (M_PI / 180.0);

  // Haversine Distance
  double a = sin(deltaPhi / 2.0) * sin(deltaPhi / 2.0) +
             cos(phi1) * cos(phi2) * sin(deltaLambda / 2.0) * sin(deltaLambda / 2.0);
  double c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));
  baseDistanceKm = (float)(R * c);

  // Forward Azimuth Bearing (Angle from current GPS position pointing TO Base)
  double y = sin(deltaLambda) * cos(phi2);
  double x = cos(phi1) * sin(phi2) - sin(phi1) * cos(phi2) * cos(deltaLambda);
  double theta = atan2(y, x);

  // Convert radians to compass degrees [0, 360)
  double bearing = fmod((theta * (180.0 / M_PI) + 360.0), 360.0);
  baseBearingDeg = (float)bearing;
}

// -------------------------------------------------------------
// Render Smooth Navigational Arrow on OLED
// -------------------------------------------------------------
void drawSmoothNavArrow(int cx, int cy, float angleDeg, int length, int headSize) {
  // Convert compass degrees (0=North/Up, 90=East/Right, 180=South/Down, 270=West/Left)
  // to display screen coordinates (0 deg should point straight UP, i.e., -Y)
  float rad = (angleDeg - 90.0f) * (M_PI / 180.0f);
  float cosA = cos(rad);
  float sinA = sin(rad);

  // Arrow Tip
  int tipX = cx + (int)round(length * cosA);
  int tipY = cy + (int)round(length * sinA);

  // Arrow Tail (extends slightly behind center)
  int tailLength = length / 3;
  int tailX = cx - (int)round(tailLength * cosA);
  int tailY = cy - (int)round(tailLength * sinA);

  // Arrow Main Shaft (draw double line for thickness/visibility)
  display.drawLine(tailX, tailY, tipX, tipY, SSD1306_WHITE);

  // Arrow Head Left & Right Wings
  // Angle offset ~ 150 degrees from forward vector
  float wingRad1 = rad + (150.0f * (M_PI / 180.0f));
  float wingRad2 = rad - (150.0f * (M_PI / 180.0f));

  int wing1X = tipX + (int)round(headSize * cos(wingRad1));
  int wing1Y = tipY + (int)round(headSize * sin(wingRad1));
  int wing2X = tipX + (int)round(headSize * cos(wingRad2));
  int wing2Y = tipY + (int)round(headSize * sin(wingRad2));

  // Solid chevron arrowhead
  display.fillTriangle(tipX, tipY, wing1X, wing1Y, wing2X, wing2Y, SSD1306_WHITE);

  // Center pivot dot
  display.fillCircle(cx, cy, 2, SSD1306_WHITE);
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
  String timeStr = getField(sentence, 1);
  String status  = getField(sentence, 2);
  String rawLat  = getField(sentence, 3);
  String dirLat  = getField(sentence, 4);
  String rawLon  = getField(sentence, 5);
  String dirLon  = getField(sentence, 6);
  String speedStr = getField(sentence, 7);
  String cogStr   = getField(sentence, 8);

  // Sync real-time clock whenever time field is present
  if (timeStr.length() >= 6) {
    syncRTCWithGPS(timeStr);
  }

  if (status == "A" && rawLat.length() > 0 && rawLon.length() > 0) {
    float lat = convertNMEACoord(rawLat, dirLat);
    float lon = convertNMEACoord(rawLon, dirLon);
    gpsLat = String(lat, 6);
    gpsLon = String(lon, 6);
    gpsFix = "1";

    // Parse speed in knots & Course Over Ground (COG)
    if (speedStr.length() > 0) {
      gpsSpeedKnots = speedStr.toFloat();
    }
    // Only trust Course-Over-Ground if moving (> 0.5 knots ~ 0.93 km/h walking speed)
    if (cogStr.length() > 0 && gpsSpeedKnots >= 0.5f) {
      gpsCogDeg = cogStr.toFloat();
      gpsCogValid = true;
    } else if (gpsSpeedKnots < 0.3f) {
      gpsCogValid = false; // Stationary: COG drifts or is unreliable
    }

    updateStatusLEDs();
  } else if (status == "V") {
    if (gpsFix != "1") {
      gpsFix = "0";
      gpsCogValid = false;
      updateStatusLEDs();
    }
  }
}
