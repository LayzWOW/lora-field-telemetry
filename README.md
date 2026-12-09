# LoRa Telemetry & Messaging Network

An end-to-end LoRa telemetry, GPS tracking, and messaging system built around **Arduino MKR WAN 1310** nodes and a **Go** web gateway with SQLite storage.

---

## What's Inside

| Path | Description |
| :--- | :--- |
| `sender/sender.ino` | **Sender Node** (Arduino MKR WAN 1310) — OLED display, 5-button navigation menu, status LEDs, piezo buzzer, haptic vibration motor, and NEO-6M GPS. Sends telemetry (temperature, humidity, battery, GPS fix/coordinates), text messages, and ping packets. |
| `repeater/repeater.ino` | **Repeater Node** — Relays LoRa packets to extend network range. |
| `receiver/receiver.ino` | **Receiver Node** — Listens for LoRa packets and forwards them over USB serial. |
| `server/` | **Go Gateway & Web Dashboard** (`main.go`, `index.html`, `Makefile`) — Reads serial data from the receiver, logs telemetry and ping sessions to SQLite (`telemetry.db`), and serves an embedded web dashboard. |
| `nano_rp2040_imu/nano_rp2040_imu.ino` | **IMU Companion Sketch** — Arduino Nano RP2040 IMU sketch. |
| `node_monitor.cpp` | **C++ Node Monitor** — Standalone FTXUI terminal dashboard for monitoring node output. |
| `notes/` & `pictures/` | Project notes and reference images. |

---

## Hardware & Pinout (Sender Node)

Configured in `sender/sender.ino` for the **Arduino MKR WAN 1310**:

- **LoRa Radio**: `868 MHz` (`868E6`, configurable to `915E6` or `433E6`), Sync Word `0x12`, Spreading Factor `10`, Bandwidth `125 kHz`. *(Must match across sender, repeater, and receiver.)*
- **GPS (NEO-6M on `Serial1` @ `9600` baud)**:
  - Pin `13` (`RX`) → NEO-6M `TX`
  - Pin `14` (`TX`) → NEO-6M `RX`
- **OLED Display**: SSD1306 over I2C (`Adafruit_GFX` + `Adafruit_SSD1306`).
- **Status LEDs**: Green (`D3`), Yellow (`D4`), Red (`D5`).
- **Alerts**: Piezo Buzzer (`A1`), Haptic Vibration Motor (`A2`).
- **5-Button Navigation** (active `LOW` with internal pull-up):
  - Up: `D1` | Down: `A0` | Left: `D7` | Right: `D2` | Enter: `D0`

---

## Setup & How to Build

### 1. Flash the Arduino Nodes
Open the `.ino` sketches in the Arduino IDE (or `arduino-cli`):
1. Install the required libraries: `LoRa`, `Adafruit_GFX`, and `Adafruit_SSD1306`.
2. Ensure `LORA_FREQUENCY`, `LORA_SYNC_WORD`, `LORA_SPREADING_FACTOR`, and `LORA_SIGNAL_BANDWIDTH` match across `sender/sender.ino`, `repeater/repeater.ino`, and `receiver/receiver.ino`.
3. Upload each sketch to its respective board.

### 2. Build & Run the Go Gateway
Requires **Go 1.27+** (uses pure-Go SQLite via `modernc.org/sqlite` and `go.bug.st/serial`, so `CGO_ENABLED=0` works out of the box).

```bash
cd server

# Build and run locally
make run
```

Other `Makefile` targets:
- `make build` — Builds the local `lora-gateway` binary.
- `make cross` — Cross-compiles `lora-gateway-arm64` for Raspberry Pi / Linux ARM64.
- `make clean` — Removes compiled binaries and `telemetry.db`.

Connect the **Receiver** node via USB serial before starting the gateway, then open the web dashboard served by `lora-gateway`.

### 3. Build the C++ Node Monitor (Optional)
```bash
cmake -B build
cmake --build build -j4
./build/node_monitor
```
