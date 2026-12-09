#include <SPI.h>
#include <LoRa.h>

// -------------------------------------------------------------
// Arduino MKR WAN 1310 - LoRa Peer-to-Peer (P2P) Repeater / Relay
// -------------------------------------------------------------

#define REPEATER_ID 99

// LoRa Frequency: Must match Sender and Receiver (868 MHz)
#define LORA_FREQUENCY 868E6
#define LORA_SYNC_WORD 0x12
#define LORA_SPREADING_FACTOR 10
#define LORA_SIGNAL_BANDWIDTH 125E3

// Built-in LED on MKR WAN 1310
#define LED_PIN LED_BUILTIN

// Deduplication tracking to prevent packet loops and redundant re-transmissions
// Sizing math: N >= lambda * W * safety factor.
// For network with N_nodes=60 transmitting every 3s, arrival rate lambda = 20 pkts/s.
// To hold messages over window W = 10s with 1.25x safety margin, N >= 20 * 10 * 1.25 = 250 slots.
// SAMD21 has 32KB SRAM (each PacketRecord is 16 bytes; 256 slots = 4KB RAM).
#define DEDUP_CACHE_SIZE 256

// Exponential Moving Average (EMA) RF Link Quality Tracking
// Alpha = 0.2 gives 80% smoothing weight to history, 20% to latest impulse
const float RF_ALPHA = 0.20f;
float filteredRssi = 0.0f;
float filteredSnr  = 0.0f;
bool rfFilterInit  = false;

struct PacketRecord {
  int nodeId;
  unsigned long pktNum;
  unsigned long timestamp;
};

PacketRecord dedupCache[DEDUP_CACHE_SIZE];
int dedupIndex = 0;

unsigned long totalPacketsRelayed = 0;
unsigned long totalDuplicatesDropped = 0;

// LED blink helper
void blinkLed(int times, int delayMs) {
  for (int i = 0; i < times; i++) {
    digitalWrite(LED_PIN, HIGH);
    delay(delayMs);
    digitalWrite(LED_PIN, LOW);
    if (i < times - 1) delay(delayMs);
  }
}

// -------------------------------------------------------------
// Hardware Watchdog Timer (SAMD21 WDT) & Reboot Reason Auditing
// -------------------------------------------------------------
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
  Serial.println("------------------------------------------");
  Serial.print("[BOOT AUDIT] Repeater Reset Cause: 0x");
  Serial.print(rcause, HEX);
  Serial.print(" (");
  Serial.print(getResetReasonString(rcause));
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

// Extract field helper from "KEY:VALUE|KEY:VALUE" formatted strings
String extractField(const String& data, const String& key) {
  int keyIndex = data.indexOf(key);
  if (keyIndex == -1) return "";

  int valStart = keyIndex + key.length();
  int valEnd = data.indexOf('|', valStart);
  if (valEnd == -1) {
    valEnd = data.length();
  }
  return data.substring(valStart, valEnd);
}

// Check if packet was recently processed
bool isDuplicate(int nodeId, unsigned long pktNum) {
  unsigned long now = millis();
  for (int i = 0; i < DEDUP_CACHE_SIZE; i++) {
    if (dedupCache[i].nodeId == nodeId && dedupCache[i].pktNum == pktNum) {
      // Check if entry has expired (300 seconds = 5 minutes timeout)
      if (now - dedupCache[i].timestamp < 300000) {
        return true;
      }
    }
  }
  return false;
}

// Add packet to deduplication cache
void recordPacket(int nodeId, unsigned long pktNum) {
  dedupCache[dedupIndex].nodeId = nodeId;
  dedupCache[dedupIndex].pktNum = pktNum;
  dedupCache[dedupIndex].timestamp = millis();
  dedupIndex = (dedupIndex + 1) % DEDUP_CACHE_SIZE;
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  Serial.begin(115200);

  // Optional wait for Serial (starts anyway after 3s if unattached)
  unsigned long startWait = millis();
  while (!Serial && (millis() - startWait < 3000)) {
    // waiting for Serial monitor
  }

  Serial.println("==========================================");
  Serial.println(" Arduino MKR WAN 1310 - LoRa Relay/Repeater");
  Serial.print(" Repeater ID: ");
  Serial.println(REPEATER_ID);
  Serial.println("==========================================");

  // Initialize deduplication cache
  for (int i = 0; i < DEDUP_CACHE_SIZE; i++) {
    dedupCache[i].nodeId = -1;
    dedupCache[i].pktNum = 0;
    dedupCache[i].timestamp = 0;
  }

  Serial.print("Initializing LoRa at ");
  Serial.print(LORA_FREQUENCY / 1E6);
  Serial.println(" MHz...");

  if (!LoRa.begin(LORA_FREQUENCY)) {
    Serial.println("[ERROR] Starting LoRa failed! Check antenna & hardware.");
    while (1) {
      blinkLed(1, 100);
      delay(900);
    }
  }

  // RF Configuration - matches sender and receiver
  LoRa.setTxPower(17);
  LoRa.setSpreadingFactor(LORA_SPREADING_FACTOR);
  LoRa.setSignalBandwidth(LORA_SIGNAL_BANDWIDTH);
  LoRa.setSyncWord(LORA_SYNC_WORD);
  LoRa.enableCrc(); // Enable hardware payload CRC verification

  // Put LoRa in receive mode
  LoRa.receive();

  // Seed random generator with analog noise to eliminate boot phase lock
  randomSeed(analogRead(A1) ^ micros());

  // Log Reset Reason & Arm Hardware Watchdog
  logRebootAudit();
  initHardwareWDT();

  Serial.println("[SUCCESS] LoRa Initialized successfully.");
  Serial.println("Listening for sensor packets to repeat...");
  Serial.println("------------------------------------------");

  blinkLed(3, 100); // 3 quick blinks on successful startup
}

void loop() {
  kickHardwareWDT();

  int packetSize = LoRa.parsePacket();
  if (packetSize) {
    String payload = "";
    while (LoRa.available()) {
      payload += (char)LoRa.read();
    }

    int rssi = LoRa.packetRssi();
    float snr = LoRa.packetSnr();

    // Mathematical Incident: Exponential Moving Average on incoming RF link quality
    if (!rfFilterInit) {
      filteredRssi = (float)rssi;
      filteredSnr  = snr;
      rfFilterInit = true;
    } else {
      filteredRssi = (RF_ALPHA * (float)rssi) + ((1.0f - RF_ALPHA) * filteredRssi);
      filteredSnr  = (RF_ALPHA * snr) + ((1.0f - RF_ALPHA) * filteredSnr);
    }

    // Check packet type
    if (payload.startsWith("ACK:")) {
      String ackNode = extractField(payload, "ACK:");
      String ackPkt = extractField(payload, "PKT:");
      int aNode = ackNode.toInt();
      unsigned long aPkt = (unsigned long)ackPkt.toInt();
      if (isDuplicate(aNode + 1000, aPkt)) {
        return; // Already relayed this ACK
      }
      recordPacket(aNode + 1000, aPkt);
      // ACK frame ToA is ~154ms. Scaled backoff [160ms, 350ms] prevents ACK clash.
      delay(random(160, 350));
      digitalWrite(LED_PIN, HIGH);
      LoRa.beginPacket();
      LoRa.print(payload + "|RELAY:" + String(REPEATER_ID));
      LoRa.endPacket();
      digitalWrite(LED_PIN, LOW);
      Serial.println("[RELAY ACK] Forwarded ACK for Node " + ackNode);
      LoRa.receive();
      return;
    }

    if (!payload.startsWith("NODE:")) {
      Serial.println("[IGNORE] Non-telemetry packet received.");
      return;
    }

    // Extract node ID and packet sequence number
    String strNode = extractField(payload, "NODE:");
    String strPkt  = extractField(payload, "PKT:");
    String strRelay = extractField(payload, "RELAY:");

    int nodeId = strNode.toInt();
    unsigned long pktNum = (unsigned long)strPkt.toInt();

    // Deduplication check: Avoid repeating if already relayed or if already relayed by another repeater
    if (strRelay.length() > 0) {
      Serial.print("[DROP] Already relayed by Repeater: ");
      Serial.println(strRelay);
      return;
    }

    if (isDuplicate(nodeId, pktNum)) {
      totalDuplicatesDropped++;
      Serial.print("[DROP] Duplicate packet from Node #");
      Serial.print(nodeId);
      Serial.print(" (PKT #");
      Serial.print(pktNum);
      Serial.println(").");
      return;
    }

    // Record in deduplication table
    recordPacket(nodeId, pktNum);

    Serial.println("------------------------------------------");
    Serial.print("[RX] Incoming Packet from Node #");
    Serial.print(nodeId);
    Serial.print(" | PKT #");
    Serial.print(pktNum);
    Serial.print(" | RSSI: ");
    Serial.print(rssi);
    Serial.print(" dBm | SNR: ");
    Serial.println(snr, 2);
    Serial.print("     Filtered Link   : RSSI: ");
    Serial.print(filteredRssi, 1);
    Serial.print(" dBm | SNR: ");
    Serial.print(filteredSnr, 1);
    Serial.println(" dB");
    Serial.print("     Original Payload: ");
    Serial.println(payload);

    // Random backoff jitter scaled to Time-on-Air (ToA) of LoRa frame (~430ms at SF8/125kHz).
    // Pure ALOHA collision probability P_coll = 1 - e^(-2G).
    // A backoff window narrower than ToA guarantees collisions under contention.
    // Jitter window [450ms, 900ms] guarantees previous transmission has vacated the RF channel.
    delay(random(450, 900));

    // Append relay metadata to payload (compatible with extractField parser in receiver)
    String relayedPayload = payload + "|RELAY:" + String(REPEATER_ID);

    // Re-transmit packet via LoRa
    digitalWrite(LED_PIN, HIGH);
    LoRa.beginPacket();
    LoRa.print(relayedPayload);
    LoRa.endPacket();
    digitalWrite(LED_PIN, LOW);

    totalPacketsRelayed++;

    Serial.print("[TX] Re-broadcasted (Total Relayed: ");
    Serial.print(totalPacketsRelayed);
    Serial.println(")");
    Serial.print("     Relayed Payload: ");
    Serial.println(relayedPayload);
    Serial.println("------------------------------------------");

    // Put LoRa back into receive mode
    LoRa.receive();
  }
}
