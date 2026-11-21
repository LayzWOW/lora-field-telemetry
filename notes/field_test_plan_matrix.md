# Field Testing Plan & Test Matrix: Mobile Hiker LoRa Mesh Network

## Goal Description
Establish a comprehensive, scientifically structured field testing methodology and measurement matrix for the hiker search-and-rescue / journey tracking system.

### Deployment Topology & Assumptions:
- **Base Station (Receiver Node #0)**: **Static** at base camp / trailhead / command vehicle.
- **Relay Station (Repeater Node #99)**: **Static** elevated at an intermediate vantage point (e.g., hill crest, ridge, observation tower, or tree canopy) farther out to bridge dead zones.
- **Hiker Unit (Sender Node #3)**: **Mobile**, carried by a hiker on foot through variable terrain, elevations, forest canopies, and movement states.

---

## Field Test Conditions & Situations

To validate communication speed, packet delivery, and handover behavior, we identify **6 distinct operational scenarios/conditions**:

```mermaid
flowchart LR
    subgraph Scenario 1: Direct LOS
        H1[Hiker / Sender] -- Direct Link ~140ms --> R1[Receiver Base Camp]
    end
    subgraph Scenario 2: Intermediate Relay
        H2[Hiker / Sender] -- Relayed Link ~380ms --> REP2[Static Repeater] -- Link --> R2[Receiver Base Camp]
    end
    subgraph Scenario 3: Shadowed / Valley
        H3[Hiker behind Hill / Canopy] -. Blocked Direct .-> R3[Receiver]
        H3 -- Bounces over Ridge --> REP3[Elevated Repeater] --> R3
    end
```

### 1. Condition A: Base Camp Clear Line-of-Sight (Direct LOS Baseline)
- **Hiker Location**: Open ground within 500m – 1.5km of the receiver. Direct line-of-sight.
- **Purpose**: Measure minimum baseline round-trip latency ($T_{\text{direct}}$) and 100% packet success rate under ideal RF propagation.
- **Expected Ping**: ~130 ms – 160 ms (SF7, BW 125 kHz).

### 2. Condition B: Dual-Coverage Overlap Zone (Handover / Deduplication Test)
- **Hiker Location**: Mid-range area where RF signal can reach **both** the Receiver directly and the Repeater simultaneously.
- **Purpose**: Verify that duplicate packets do not cause race conditions, corrupt sequence numbers, or loop ACKs. Receiver deduplication and direct ACK priority are tested here.
- **Expected Ping**: Should favor direct link (~140 ms) or handle relayed response cleanly without doubling packets.

### 3. Condition C: Repeater-Assisted Non-Line-of-Sight (NLOS - Deep Valley / Ridge Obstruction)
- **Hiker Location**: Behind a terrain ridge, cliff, or hill that completely blocks RF to the receiver, but has visual/RF line to the elevated repeater.
- **Purpose**: Primary use case for the repeater. Validate seamless 2-hop forwarding when direct path RSSI drops below receiver sensitivity (< -120 dBm).
- **Expected Ping**: ~370 ms – 420 ms (2-hop LoRa round trip + repeater processing jitter).

### 4. Condition D: Dense Foliage & Wet Forest Canopy (Environmental Attenuation)
- **Hiker Location**: Moving through heavy jungle / wet tree canopy (868 MHz undergoes ~0.1–0.3 dB/m dielectric absorption in wet leaves).
- **Purpose**: Measure SNR degradation, ping consistency, and ADR power boost (17 dBm $\rightarrow$ 20 dBm) under canopy multipath and absorption.
- **Expected Ping**: ~140 ms (direct) or ~380 ms (relayed), with higher SNR variance and possible occasional retries.

### 5. Condition E: Hiker in Motion vs Static Rest (Doppler & Body Shielding)
- **Hiker Location**: 
  - Sub-case E1: Hiker briskly walking / jogging with node in backpack (human body attenuates ~3–5 dB).
  - Sub-case E2: Hiker stationary at rest stop.
- **Purpose**: Evaluate if body shadowing and orientation changes cause packet drops or spike ping latency.

### 6. Condition F: Fringe / Edge-of-Range Boundary (Sensitivity Limit & Packet Loss)
- **Hiker Location**: Extreme distance (3km – 8km depending on elevation), where RSSI hovers at -118 dBm to -124 dBm (near SX1276 noise floor).
- **Purpose**: Determine maximum operational range, packet loss percentage (PER), and whether ping latency stretches or times out.

---

## Master Field Measurement Recording Table

This table is designed for logging each trial during field testing. It captures ping speed, link budget, route, and environmental context:

| Test ID | Condition / Terrain | Hiker State | GPS Dist to Base (m) | Route Taken | Ping RTT (ms) | Ping RTT ($\mu s$) | RSSI (dBm) | SNR (dB) | GPS Fix | Pkt Loss (%) | Battery (%) | Notes / Observations |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **A-01** | Open Trail (LOS) | Static | 300 m | Direct | 142.35 | 142,350 | -68 | +9.2 | 3D Lock (8 sat) | 0% | 98% | Clear baseline |
| **A-02** | Open Trail (LOS) | Walking | 800 m | Direct | 145.10 | 145,100 | -78 | +7.5 | 3D Lock (9 sat) | 0% | 97% | Stable link |
| **B-01** | Overlap Ridge | Walking | 1,200 m | Direct | 148.20 | 148,200 | -95 | +3.1 | 3D Lock (7 sat) | 0% | 95% | Direct favored |
| **B-02** | Overlap Ridge | Static | 1,500 m | Relay: 99 | 382.40 | 382,400 | -88 | +5.4 | 3D Lock (8 sat) | 2% | 94% | Repeater caught ACK |
| **C-01** | Valley Floor (NLOS) | Walking | 2,100 m | Relay: 99 | 387.63 | 387,634 | -102 | -1.2 | 3D Lock (6 sat) | 0% | 91% | Hill blocks base camp |
| **C-02** | Ravine Deep (NLOS) | Static | 2,800 m | Relay: 99 | 389.15 | 389,150 | -111 | -4.8 | Search / 2D | 5% | 89% | GPS attenuated |
| **D-01** | Wet Dense Canopy | Walking | 1,000 m | Direct | 152.80 | 152,800 | -105 | -2.0 | 3D Lock (5 sat) | 0% | 86% | RF attenuation |
| **D-02** | Wet Dense Canopy | Walking | 2,400 m | Relay: 99 | 394.20 | 394,200 | -114 | -6.5 | 3D Lock (6 sat) | 8% | 83% | Multipath fading |
| **E-01** | Body Shielded (Backpack) | Jogging | 1,500 m | Relay: 99 | 388.50 | 388,500 | -108 | -3.5 | 3D Lock (7 sat) | 4% | 80% | Body orientation test |
| **F-01** | Extreme Ridge Edge | Static | 4,500 m | Relay: 99 | 405.10 | 405,100 | -119 | -9.0 | 3D Lock (7 sat) | 12% | 75% | Near sensitivity floor |

---

## Additional Key Metrics to Record

Beyond round-trip ping time ($ms$ / $\mu s$), the following metrics must be recorded for your report/conclusions:

1. **Hop Latency Penalty**:
   $$\Delta T_{\text{relay}} = \text{RTT}_{\text{relayed}} - \text{RTT}_{\text{direct}} \approx 385\text{ ms} - 142\text{ ms} \approx 243\text{ ms}$$
   *Proves that relaying adds exactly 1 packet transmission duration + MCU processing delay.*
2. **Packet Delivery Ratio (PDR)**:
   $$\text{PDR} = \frac{\text{Packets Received at Base}}{\text{Packets Transmitted by Hiker}} \times 100\%$$
3. **GPS Time-to-Fix (TTF) under Foliage**:
   Whether dense canopy causes fallback from 3D Lock to Searching (`FIX: 0`).
4. **Link Margin & SNR Floor**:
   SX1276 receiver sensitivity limit at SF7 is **-123 dBm** with SNR down to **-7.5 dB**. Recording SNR tells you exactly how close to link failure you are.
5. **Battery Depletion Rate**:
   Tracking battery % drop per hour while transmitting every 3 seconds + GPS active.

---

## Test Protocol Step-by-Step

1. **Pre-Test Calibration**:
   - Place Sender, Repeater, and Receiver 5 meters apart at base camp.
   - Run 20 packets to establish ground baseline: ping must be ~140ms (direct) and ~380ms (forced relay).
2. **Repeater Deployment**:
   - Carry Repeater to designated elevated point. Power up on battery/power bank. Verify built-in LED blinks on relay.
3. **Hiker Journey Execution**:
   - Hiker starts trek carrying Sender with OLED screen visible.
   - At each checkpoint (open trail, forest canopy, ridge behind hill, ravine), pause for 2 minutes (approx. 40 packets) to record steady-state metrics.
4. **Data Export**:
   - The Go server automatically records every packet and ping session into `server/telemetry.db`.
   - You can export this directly to CSV or Excel for final charting and documentation.
