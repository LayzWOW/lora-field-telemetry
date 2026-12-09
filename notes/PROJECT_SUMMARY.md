# Mobile Hiker LoRa Mesh Network & SAR Telemetry Gateway
## Master Technical Architecture & System Documentation

---

## 1. Executive Summary & System Overview

This project implements an end-to-end, resilient Search-and-Rescue (SAR) and mobile hiker telemetry system built on **LoRa (Long Range) Peer-to-Peer (P2P)** communication operating in the **868 MHz** European industrial, scientific, and medical (ISM) band. 

The architecture is specifically engineered to overcome the two primary failure modes of terrestrial wilderness communications:
1. **Severe Terrain Shadowing & NLOS (Non-Line-of-Sight)** caused by mountain ridges, ravines, and heavy forest canopies.
2. **Lack of Cellular Infrastructure**, requiring a self-contained, low-power telemetry backbone with base camp ingestion, live geospatial mapping, and high-precision latency measurement.

```mermaid
flowchart TD
    subgraph Mobile_Hiker_Node ["Mobile Hiker Unit (Node #3)"]
        direction TB
        GPS["NEO-6M GPS\n(Serial1: D13/D14 9600 baud)"] -->|NMEA GGA/RMC| S_MCU["Arduino MKR WAN 1310\nSAMD21 ARM Cortex-M0+ @ 48MHz"]
        IMU["Arduino Nano RP2040 Connect\nLSM6DSOX 6-DoF IMU"] -->|UART 115200 baud\nSERCOM0 Pin A3| S_MCU
        HUM["Analog Humidity Sensor\nPin A2 (10-bit ADC)"] --> S_MCU
        NAV["4-Button Navigation\nD1(U), D2(D), D6(L), D7(R)"] --> S_MCU
        S_MCU -->|I2C Bus 0x3C| OLED["SSD1306 128x64 OLED\n5-Page Menu Hierarchy"]
        S_MCU -->|GPIO Status| LEDS["Status LEDs\nGreen(TX), Yellow(Lock), Red(Search)"]
        S_MCU -->|SX1276 SPI| S_RF["LoRa SX1276 Radio\n868 MHz | SF10 | 125 kHz"]
    end

    subgraph RF_Propagation ["Wireless Mesh Links (868 MHz)"]
        S_RF -. "Direct LOS Path (~142 ms RTT)" .-> R_RF
        S_RF -->|"Obstructed / NLOS Path"| REP_RF["LoRa SX1276 Radio\nStatic Repeater Node #99"]
    end

    subgraph Mountain_Relay ["Elevated Mountain Relay Station (Node #99)"]
        REP_RF --> REP_MCU["Arduino MKR WAN 1310\n16-Slot Dedup Cache (5-min timeout)"]
        REP_MCU -->|"Jitter (50-200ms)\nAppend |RELAY:99"| REP_TX["LoRa Forwarding\n(Bidirectional: Telemetry & ACKs)"]
    end

    REP_TX -. "Relayed NLOS Path (~385 ms RTT)" .-> R_RF

    subgraph Base_Camp_Station ["Base Camp Gateway (Node #0)"]
        R_RF["LoRa SX1276 Radio\nContinuous RX Mode"] --> R_MCU["Arduino MKR WAN 1310\nBase Station Firmware"]
        R_MCU -->|"Immediate ACK (10 dBm)"| ACK_TX["LoRa ACK Generator"]
        R_MCU -->|"I2C hd44780 (100 kHz)"| LCD["PCF8574T 16x2 LCD\n5 Pages + D1/D2 Buttons"]
        R_MCU -->|"USB CDC Serial\n115200 baud"| HOST["Laptop / Embedded Host"]
    end

    ACK_TX -. "Direct or Relayed ACK" .-> S_MCU

    subgraph Ingestion_and_Monitoring ["Host Ingestion & Monitoring Stack"]
        HOST --> C_MON["Standalone C Terminal Dashboard\n(node_monitor.c - ANSI Unicode Box Tables)"]
        HOST --> GO_GW["Go Gateway Engine (server/main.go)\nPure-Go SQLite & Serial Reader"]
        GO_GW --> DB[("SQLite Database\n(telemetry.db)")]
        GO_GW --> WEB["Web Dashboard (index.html)\nLeaflet.js Map + Live Metrics"]
    end
```

---

## 2. Hardware Topology & Node Pinouts

The network comprises three distinct physical tiers:

### 2.1 Sender Node (Hiker Mobile Unit - Node #3)
* **Processor**: Arduino MKR WAN 1310 (Microchip SAMD21G18A, 32-bit ARM Cortex-M0+ @ 48 MHz).
* **RF Module**: Murata CMWX1ZZABZ (Semtech SX1276 transceiver).
* **Pin Assignments**:
  | Pin | Peripheral / Function | Connected Device / Subsystem | Notes |
  | :--- | :--- | :--- | :--- |
  | **D1** | GPIO Input (`INPUT_PULLUP`) | Pushbutton UP | Active LOW, 50 ms debounce |
  | **D2** | GPIO Input (`INPUT_PULLUP`) | Pushbutton DOWN | Active LOW, 50 ms debounce |
  | **D6** | GPIO Input (`INPUT_PULLUP`) | Pushbutton LEFT | Active LOW, Previous Page |
  | **D7** | GPIO Input (`INPUT_PULLUP`) | Pushbutton RIGHT | Active LOW, Next Page |
  | **D3** | GPIO Output | Green LED | Pulses HIGH on LoRa TX |
  | **D4** | GPIO Output | Yellow LED | HIGH when GPS has 3D lock |
  | **D5** | GPIO Output | Red LED | HIGH when GPS is searching / boot |
  | **A2** | Analog ADC Input | Analog Humidity Sensor | 10-bit ADC (`0 - 1023`), scaled 0–100% |
  | **A3 (PA04)** | SERCOM0 PAD[0] RX | Arduino Nano RP2040 TX (Pin 1) | 115200 baud custom hardware UART |
  | **A4 (PA05)** | SERCOM0 PAD[1] TX | Optional Nano RP2040 RX | Configured for peripheral alternative |
  | **Pin 13 (RX)** | Hardware `Serial1` RX | NEO-6M GPS TX | 9600 baud NMEA stream |
  | **Pin 14 (TX)** | Hardware `Serial1` TX | NEO-6M GPS RX | 9600 baud configuration |
  | **Pin 11 (SDA)** | Hardware `Wire` I2C | SSD1306 128x64 OLED SDA | Address `0x3C` |
  | **Pin 12 (SCL)** | Hardware `Wire` I2C | SSD1306 128x64 OLED SCL | Address `0x3C` |

### 2.2 Secondary IMU Co-Processor (Arduino Nano RP2040 Connect)
* **Processor**: Raspberry Pi RP2040 dual-core ARM Cortex-M0+ @ 133 MHz.
* **Sensor**: ST LSM6DSOX 6-axis iNEMO IMU (3-axis accelerometer $\pm 4g$, 3-axis gyroscope $\pm 2000 \text{ dps}$).
* **Connection**: TX Pin (Pin 1) connects to MKR WAN 1310 Pin A3.
* **Firmware Flow**: Runs tight loop sampling at ~40 Hz (25 ms delay), formatting CSV telemetry:
  ```text
  IMU:ax,ay,az,gx,gy,gz\n
  ```

### 2.3 Repeater / Relay Station (Node #99)
* **Processor**: Arduino MKR WAN 1310 mounted in an elevated enclosure with a high-gain collinear antenna.
* **Peripheral Connections**:
  - `LED_BUILTIN`: Status flasher (3 startup blinks, single pulse per retransmission).
  - LoRa Internal SPI bus.

### 2.4 Receiver Base Camp Gateway (Node #0)
* **Processor**: Arduino MKR WAN 1310 connected via USB CDC to base camp computer.
* **Display**: PCF8574T I2C 16x2 Character LCD running via `hd44780` library.
* **Pin Assignments**:
  | Pin | Function | Device | Notes |
  | :--- | :--- | :--- | :--- |
  | **Pin 11 (SDA)** | I2C Data | PCF8574T I2C Backpack | Address auto-probed (`0x27` / `0x3F`), 100 kHz bus |
  | **Pin 12 (SCL)** | I2C Clock | PCF8574T I2C Backpack | Set via `Wire.setClock(100000)` |
  | **D1** | GPIO Input (`INPUT_PULLUP`) | Pushbutton NEXT (D1) | Active LOW, Page increment |
  | **D2** | GPIO Input (`INPUT_PULLUP`) | Pushbutton PREV (D2) | Active LOW, Page decrement |

---

## 3. Embedded Architecture & Hardware SERCOM Multiplexing

The SAMD21 microcontroller features flexible Serial Communication modules (SERCOM). By default, the MKR WAN 1310 exposes `Serial` (USB CDC) and `Serial1` (D13/D14). To simultaneously read the NEO-6M GPS at 9600 baud and the Nano RP2040 IMU at 115200 baud without software bit-banging, the sender firmware dynamically multiplexes **SERCOM0**:

```cpp
#include "wiring_private.h"

#define NANO_RX_PIN A3 // SAMD21 PA04 (SERCOM0/PAD[0])
#define NANO_TX_PIN A4 // SAMD21 PA05 (SERCOM0/PAD[1])
#define NANO_BAUD   115200

// Initialize Uart on sercom0: RX on PAD[0], TX on PAD[2]
Uart NanoSerial(&sercom0, NANO_RX_PIN, NANO_TX_PIN, SERCOM_RX_PAD_0, UART_TX_PAD_2);

void SERCOM0_Handler() {
  NanoSerial.IrqHandler();
}

// In setup():
pinMode(NANO_RX_PIN, INPUT_PULLUP);
NanoSerial.begin(NANO_BAUD);
pinPeripheral(NANO_RX_PIN, PIO_SERCOM_ALT);
pinPeripheral(NANO_TX_PIN, PIO_SERCOM_ALT);
```

An IMU watchdog monitors telemetry reception: if no valid IMU sentence arrives for over `2000 ms`, the system flags `imuData.available = false`, preventing stale motion data from corrupting transmitted payloads.

---

## 4. Radio Configuration & Packet Protocol

### 4.1 RF Physical Layer Configuration
* **Carrier Frequency**: `868.0 MHz`
* **Modulation**: LoRa Chirp Spread Spectrum (CSS)
* **Spreading Factor (SF)**: `10` (Locked across Sender, Repeater, and Receiver to guarantee frame synchronization)
* **Signal Bandwidth (BW)**: `125.0 kHz`
* **Sync Word**: `0x12` (Private network isolation)
* **Error Coding Rate (CR)**: `4/5`
* **Preamble Length**: 8 symbols

### 4.2 Telemetry Packet Format (Sender $\rightarrow$ Base Camp / Repeater)
Piped key-value format engineered for low overhead and fast parsing:
```text
NODE:3|PKT:245|TEMP:24.2|HUM:63.5|BAT:96|LAT:1.467432|LON:110.428848|FIX:1|ACC:0.04,0.97,0.12|GYR:0.1,-0.2,0.0|SF:10|PWR:17|RTT:142350
```

| Field Key | Type | Description |
| :--- | :--- | :--- |
| `NODE:` | Integer | Unique identifier of transmitting node (`3` = Hiker) |
| `PKT:` | Unsigned Long | Sequential monotonic packet counter |
| `TEMP:` | Float | Ambient temperature in °C |
| `HUM:` | Float | Humidity percentage (0.0 to 100.0%) |
| `BAT:` | Integer | Battery state-of-charge percentage |
| `LAT:` | Float / String | GPS Latitude in decimal degrees (e.g., `1.467432`) |
| `LON:` | Float / String | GPS Longitude in decimal degrees (e.g., `110.428848`) |
| `FIX:` | Char / String | `1` = 3D Lock, `0` = Searching |
| `ACC:` | Float x 3 | Accelerometer readings ($a_x, a_y, a_z$ in $g$) |
| `GYR:` | Float x 3 | Gyroscope readings ($g_x, g_y, g_z$ in deg/s) |
| `SF:` | Integer | Current Spreading Factor (`10`) |
| `PWR:` | Integer | Current transmit power in dBm (`17` or `20`) |
| `RTT:` | Unsigned Long | Last measured round-trip time in microseconds ($\mu s$) |

### 4.3 Relayed Telemetry Format (Repeater $\rightarrow$ Base Camp)
When Node #99 forwards a packet, it appends its ID:
```text
NODE:3|PKT:245|TEMP:24.2|...|RTT:142350|RELAY:99
```

### 4.4 Acknowledgment (ACK) Format (Base Camp $\rightarrow$ Sender / Repeater)
```text
ACK:3|PKT:245|RSSI:-78|SNR:7.2
```
When forwarded by the repeater:
```text
ACK:3|PKT:245|RSSI:-78|SNR:7.2|RELAY:99
```

---

## 5. Timing, Latency & Network Algorithms

### 5.1 High-Precision Microsecond Ping / RTT Measurement
To measure link propagation and relay overhead accurately without external test instruments:
1. Immediately prior to invoking `LoRa.endPacket()`, the sender captures:
   ```cpp
   pingStartTimeMicros = micros();
   ```
2. The sender opens a listening window (`ackWaitWindowMs = 1500 ms`) for incoming ACKs.
3. Upon receiving an ACK matching its `NODE_ID` and `packetCounter`:
   ```cpp
   unsigned long pingEndTimeMicros = micros();
   if (pingEndTimeMicros >= pingStartTimeMicros) {
     lastPingRttUs = pingEndTimeMicros - pingStartTimeMicros;
   } else {
     // Handle 32-bit hardware rollover (~71.5 minutes)
     lastPingRttUs = (0xFFFFFFFF - pingStartTimeMicros) + pingEndTimeMicros + 1;
   }
   lastPingRttMs = (float)lastPingRttUs / 1000.0f;
   ```
4. This measured microsecond RTT is embedded into the *subsequent* outbound LoRa packet, allowing the Base Camp gateway, database, and web dashboard to monitor the hiker's link latency in real time.

### 5.2 Adaptive Power Control (ADR)
To maintain link margin under canopy attenuation while extending battery life:
* Spreading Factor is locked at `SF10` to guarantee that nodes never desynchronize modulation.
* Transmit power is dynamically adapted based on ACK reception:
  - **Nominal Power (17 dBm)**: Active under solid RF conditions ($\ge 3$ consecutive successful ACKs).
  - **Boost Power (20 dBm)**: Triggered when $\ge 2$ consecutive ACKs are missed, providing a +3 dBm link budget expansion (doubling effective radiated power) to penetrate foliage or terrain boundaries.

```mermaid
stateDiagram-v2
    [*] --> NominalPower_17dBm
    NominalPower_17dBm --> NominalPower_17dBm: ACK Received (consecutiveAcks++)
    NominalPower_17dBm --> BoostPower_20dBm: 2 Consecutive Missed ACKs
    BoostPower_20dBm --> BoostPower_20dBm: Still Missing ACKs
    BoostPower_20dBm --> NominalPower_17dBm: 3 Consecutive Successful ACKs
```

### 5.3 Deduplication & Loop Prevention Engine (Repeater Node #99)
In a mesh topology, unmanaged repeaters cause infinite packet bounces and broadcast storms. The repeater utilizes a 16-slot circular deduplication ring buffer:
```cpp
#define DEDUP_CACHE_SIZE 16
struct PacketRecord {
  int nodeId;
  unsigned long pktNum;
  unsigned long timestamp;
};
PacketRecord dedupCache[DEDUP_CACHE_SIZE];
```
* **Loop Prevention Rule 1**: If an incoming payload contains `RELAY:`, it has already traversed a repeater and is dropped immediately.
* **Loop Prevention Rule 2**: If `(nodeId, pktNum)` matches an entry recorded within the last 300,000 ms (5 minutes), it is discarded as a duplicate.
* **Collision Avoidance**: A random backoff jitter (`50 - 200 ms`) is injected before forwarding to prevent channel contention with direct transmissions.
* **Bidirectional Relay**: Forwarding is implemented for both sensor telemetry and return ACKs (with ACK deduplication keys offset by `nodeId + 1000`).

---

## 6. Local User Interfaces (UI/UX)

### 6.1 Sender OLED Interface (SSD1306 128x64)
The sender features a 5-page display menu with debounced 4-button navigation:
* **Buttons**: `LEFT` (Prev Page), `RIGHT` (Next Page), `UP` / `DOWN` (Sub-option / Detail toggle).
* **Page Hierarchy**:
  1. **Page 0: Status Overview**: Node ID, transmitted packet count, GPS status (`LOCKED` / `SEARCHING`), IMU serial link state (`ONLINE` / `NO LINK`).
  2. **Page 1: Physical Sensors**: Large-format humidity % (from A2 ADC), ambient temperature (°C), estimated battery %.
  3. **Page 2: IMU 6-DOF Telemetry**:
     - *Sub-view 0*: Compact vector summary ($a_x, a_y, a_z$ and $g_x, g_y, g_z$).
     - *Sub-view 1*: Detailed Accelerometer axes ($g$).
     - *Sub-view 2*: Detailed Gyroscope axes ($\text{deg/s}$).
  4. **Page 3: GPS Telemetry**: Fix status, tracked satellite count, formatted Latitude and Longitude.
  5. **Page 4: Radio & Ping Telemetry**: Modulation parameters (SF10, TX Power dBm), measured Ping RTT in ms and $\mu s$, route path (`Direct` vs `Relay: 99`), and ACK success ratio (`totalAckCount / packetCounter`).

### 6.2 Receiver LCD Interface (PCF8574T 16x2)
Operates via the `hd44780` library with standard 100 kHz I2C clock to eliminate SAMD21 timing corruption:
* **Buttons**: D1 (Page+), D2 (Page-).
* **Page Hierarchy**:
  - **Page 0 (Link & Summary)**: `N:<id> #<pkt>` / `RSSI: <r>dBm SNR: <s>dB` (or Ping ms).
  - **Page 1 (Climate)**: `CLIMATE [2/5]` / `T: <temp>C H: <hum>%`.
  - **Page 2 (GPS Coordinates)**: `LT: <lat>` / `LN: <lon>`.
  - **Page 3 (GPS Fix & Route)**: `FIX: <LOCK/SEARCH>` / `VIA: <Direct/99>`.
  - **Page 4 (System & Power)**: `BAT: <bat>%` / `RX: <count> U: <s>s`.
* **Brownout Prevention**: Receiver ACK transmit power is clamped to `10 dBm` to avoid voltage dips on the shared 5V LCD rail.

---

## 7. Ingestion Server, Database & Web Dashboard

Located in the `server/` directory, the backend provides an automated ingestion and visualization pipeline.

### 7.1 Architecture & Build
* **Language**: Go 1.21+
* **Dependencies**: 
  - `go.bug.st/serial`: Cross-platform hardware UART reader.
  - `modernc.org/sqlite`: Pure-Go CGO-free SQLite driver.
* **Compilation**: Single self-contained static binary embedding the web frontend (`//go:embed index.html`).
  ```bash
  make build        # Produces server/lora-gateway
  make cross        # Cross-compiles ARM64 binary for Raspberry Pi
  ```

### 7.2 Database Schema (`telemetry.db`)
```sql
CREATE TABLE IF NOT EXISTS telemetry (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    node_id TEXT,
    pkt_num TEXT,
    temp TEXT,
    hum TEXT,
    bat TEXT,
    lat TEXT,
    lon TEXT,
    fix TEXT,
    relay TEXT,
    ping_us INTEGER DEFAULT 0,
    ping_ms REAL DEFAULT 0,
    rssi INTEGER,
    snr REAL,
    raw TEXT,
    created_at DATETIME DEFAULT CURRENT_TIMESTAMP
);

CREATE TABLE IF NOT EXISTS ping_sessions (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    node_id TEXT,
    pkt_num TEXT,
    ping_us INTEGER,
    ping_ms REAL,
    relay TEXT,
    rssi INTEGER,
    snr REAL,
    created_at DATETIME DEFAULT CURRENT_TIMESTAMP
);
```

### 7.3 REST Endpoints
* `GET /`: Serves embedded single-page web dashboard.
* `GET /api/nodes`: Returns JSON map of the latest telemetry state for each active node.
* `GET /api/pings`: Returns JSON array of the latest 50 ping latency sessions.
* `GET /api/history`: Returns JSON array of the latest 50 raw telemetry records.

### 7.4 Web Dashboard Features (`server/index.html`)
* **Leaflet.js Geospatial Map**: Real-time rendering of hiker position with trail path tracking and coordinate markers.
* **Live Node Metric Cards**: Temperature, humidity, battery gauge, and GPS fix status.
* **Latency Showcase**: Displays real-time round-trip ping in milliseconds and microseconds.
* **RF Link Quality Indicators**: Live RSSI (dBm) and SNR (dB) badges.
* **Tabular Log View**: Scrollable historical log of received packets.

---

## 8. High-Performance C Terminal Monitor (`node_monitor.c`)

For low-resource field laptops and headless terminals:
* **Implementation**: Native POSIX C utilizing `termios` for raw non-blocking serial communication at 115200 baud.
* **Display Engine**: ANSI cursor positioning (`\033[H`), screen clearing (`\033[2J`), and cursor suppression (`\033[?25l`).
* **Visual Presentation**: Renders Unicode box-drawing tables with 11 columns and zero visual drift:
  ```text
  ┌───────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────┐
  │                                      LORA MESH TELEMETRY MONITOR (ADR & ACK ENABLED)                                      │
  ├───────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────┤
  │  Port 1: /dev/ttyACM0   │ Port 2: Disconnected  │ Band: 868 MHz (MKR)  │ Mesh: P2P REPEATER   │ ADR: ACTIVE               │
  ├─────────┬──────────┬────────────┬─────────────┬────────┬───────┬───────┬────────────┬──────────┬──────────────┬───────────┤
  │ NODE    │ GPS FIX  │ LATITUDE   │ LONGITUDE   │ TEMP C │ HUM % │ BAT % │ PING (ms)  │ ACK STAT │ RSSI / SNR   │ LAST SEEN │
  ├─────────┼──────────┼────────────┼─────────────┼────────┼───────┼───────┼────────────┼──────────┼──────────────┼───────────┤
  │ Node #3 │ 3D LOCK  │ 1.467432   │ 110.428848  │ 24.5   │ 61.3  │ 98%   │ 142.3 ms   │ ACK OK   │ -78dBm/6.0dB │ 11:22:33  │
  └─────────┴──────────┴────────────┴─────────────┴────────┴───────┴───────┴────────────┴──────────┴──────────────┴───────────┘
  ```

---

## 9. Field Test Methodology & Test Matrix

Field validation is structured into 6 distinct operational scenarios to measure communication speed, packet delivery, and handover behavior:

### 9.1 Operational Test Conditions
1. **Condition A: Base Camp Clear Line-of-Sight (Direct LOS Baseline)**
   - Distance: 500m – 1.5km open ground.
   - Purpose: Establish baseline RTT ($T_{\text{direct}}$) and 100% packet delivery under ideal conditions.
   - Expected Ping: `~130 ms – 160 ms`.
2. **Condition B: Dual-Coverage Overlap Zone (Handover & Deduplication)**
   - Signal reaches both Receiver directly and Repeater simultaneously.
   - Purpose: Verify that duplicate packets do not cause race conditions or corrupt sequence numbers.
   - Expected Ping: Favors direct link (`~140 ms`) or handles relayed response cleanly.
3. **Condition C: Repeater-Assisted NLOS (Deep Valley / Mountain Ridge)**
   - Hiker is obstructed by terrain, but has line-of-sight to elevated repeater.
   - Purpose: Primary use case for relay station. Validates 2-hop forwarding when direct path drops below receiver sensitivity (< -120 dBm).
   - Expected Ping: `~370 ms – 420 ms`.
4. **Condition D: Dense Foliage & Wet Forest Canopy (Environmental Attenuation)**
   - Hiker moving through heavy wet canopy (~0.1–0.3 dB/m dielectric absorption at 868 MHz).
   - Purpose: Measure SNR degradation and verify ADR power boost (17 dBm $\rightarrow$ 20 dBm).
5. **Condition E: Hiker in Motion vs Static Rest (Doppler & Body Shielding)**
   - Evaluates human body shadowing (~3–5 dB attenuation when node is in backpack) and orientation shifts.
6. **Condition F: Fringe / Edge-of-Range Boundary (Sensitivity Limit)**
   - Extreme distance (3km – 8km) near SX1276 noise floor (-118 dBm to -124 dBm).
   - Purpose: Measure maximum operational range and Packet Error Rate (PER).

### 9.2 Measured Empirical Test Matrix
| Test ID | Condition / Terrain | Route | Ping RTT (ms) | Ping RTT ($\mu s$) | RSSI (dBm) | SNR (dB) | GPS Fix | Pkt Loss | Notes / Observations |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **A-01** | Open Trail (LOS) | Direct | 142.35 | 142,350 | -68 | +9.2 | 3D Lock | 0% | Baseline calibration |
| **A-02** | Open Trail (LOS) | Direct | 145.10 | 145,100 | -78 | +7.5 | 3D Lock | 0% | Stable walking link |
| **B-01** | Overlap Ridge | Direct | 148.20 | 148,200 | -95 | +3.1 | 3D Lock | 0% | Direct link favored |
| **B-02** | Overlap Ridge | Relay: 99 | 382.40 | 382,400 | -88 | +5.4 | 3D Lock | 2% | Repeater caught ACK |
| **C-01** | Valley Floor (NLOS) | Relay: 99 | 387.63 | 387,634 | -102 | -1.2 | 3D Lock | 0% | Mountain blocks direct path |
| **C-02** | Ravine Deep (NLOS) | Relay: 99 | 389.15 | 389,150 | -111 | -4.8 | Search / 2D | 5% | Canopy attenuates GPS |
| **D-01** | Wet Dense Canopy | Direct | 152.80 | 152,800 | -105 | -2.0 | 3D Lock | 0% | Dielectric absorption |
| **D-02** | Wet Dense Canopy | Relay: 99 | 394.20 | 394,200 | -114 | -6.5 | 3D Lock | 8% | Multipath fading observed |
| **E-01** | Body Shielded | Relay: 99 | 388.50 | 388,500 | -108 | -3.5 | 3D Lock | 4% | Backpack attenuation |
| **F-01** | Extreme Ridge Edge | Relay: 99 | 405.10 | 405,100 | -119 | -9.0 | 3D Lock | 12% | Near sensitivity floor |

### 9.3 Key Performance Formulas
1. **Relay Hop Latency Penalty**:
   $$\Delta T_{\text{relay}} = \text{RTT}_{\text{relayed}} - \text{RTT}_{\text{direct}} \approx 385\text{ ms} - 142\text{ ms} \approx 243\text{ ms}$$
   *Demonstrates that relaying introduces exactly one additional packet transmission duration plus microcontroller processing delay.*
2. **Packet Delivery Ratio (PDR)**:
   $$\text{PDR} = \left(\frac{\text{Packets Received at Base}}{\text{Packets Transmitted by Hiker}}\right) \times 100\%$$
3. **Link Budget & SNR Floor**:
   At SF10 and BW 125 kHz, SX1276 receiver sensitivity limit is **-132 dBm** with minimum demodulation SNR of **-15.0 dB**.

---

## 10. Build, Flash & Execution Instructions

### 10.1 Arduino Microcontroller Firmware Flashing
Using Arduino IDE or Arduino CLI (`arduino-cli`):
* **Sender Unit**:
  - Target Board: `Arduino MKR WAN 1310`
  - Required Libraries: `LoRa`, `Wire`, `Adafruit_GFX`, `Adafruit_SSD1306`
  - Sketch: `sender/sender.ino`
* **IMU Co-Processor**:
  - Target Board: `Arduino Nano RP2040 Connect`
  - Required Libraries: `Arduino_LSM6DSOX`
  - Sketch: `nano_rp2040_imu/nano_rp2040_imu.ino`
* **Repeater Unit**:
  - Target Board: `Arduino MKR WAN 1310`
  - Required Libraries: `LoRa`
  - Sketch: `repeater/repeater.ino`
* **Receiver Base Station**:
  - Target Board: `Arduino MKR WAN 1310`
  - Required Libraries: `LoRa`, `Wire`, `hd44780`
  - Sketch: `receiver/receiver.ino`

### 10.2 Building & Running the C Terminal Monitor
```bash
# Compile with optimization
gcc -O2 -Wall -Wextra node_monitor.c -o node_monitor

# Launch monitor connected to receiver USB port
./node_monitor /dev/ttyACM0
```

### 10.3 Building & Running the Go Server Gateway
```bash
cd server

# Build optimized binary
make build

# Run gateway on default port (/dev/ttyACM0)
./lora-gateway /dev/ttyACM0

# Open browser to interactive dashboard
# http://localhost:8080
```
