# Master Mathematical Architecture & Network Computations

This document provides a comprehensive, numbered inventory and rigorous mathematical analysis of all **20 mathematical models, formulas, derivations, and algorithmic incidents** implemented across the LoRa mesh network (**Sender Node #3**, **Repeater/Relay Node #99**, **Receiver Base Station Node #0**, and the **Nano RP2040 IMU Co-Processor**).

---

## Complete Numerical Master Index (20 Mathematical Formulations)

| # | Scientific Domain | Model / Formula Title | Governing Formula | Primary Physical Node |
| :---: | :--- | :--- | :--- | :--- |
| **1** | **RF Modulation** | Chirp Symbol Duration | $T_s = \frac{2^{SF}}{BW} = 2.048\text{ ms}$ | All SX1276 Radios |
| **2** | **RF Modulation** | Raw Physical Bitrate | $R_b = SF \cdot \frac{BW}{2^{SF}} \cdot CR = 3,125\text{ bps}$ | Physical Layer |
| **3** | **RF Protocol** | Exact Time-on-Air (ToA) | $T_{\text{packet}} = T_{\text{preamble}} + N_{\text{payload}} \cdot T_s \approx 431\text{ ms}$ | Frame Scheduling |
| **4** | **RF Propagation** | Free-Space Path Loss (FSPL) | $\text{FSPL} = 20\log_{10}(d) + 20\log_{10}(f) + 32.44\text{ dB}$ | 868 MHz Channel |
| **5** | **RF Propagation** | Thermal Noise & Sensitivity Floor | $N_0 = k_B T \cdot BW = -123\text{ dBm} \implies \text{Sens} = -124.5\text{ dBm}$ | Receiver Sensitivity |
| **6** | **RF Topography** | 1st Fresnel Zone Radius | $r_1 = 17.32 \times \sqrt{\frac{d_1 \cdot d_2}{f \cdot D}}$ | Mast Height Planning |
| **7** | **RF Topography** | 60% Fresnel Obstacle Clearance | $h_{\text{clearance}} \ge 0.60 \times r_1 \approx 12.5\text{ m}$ at $5\text{ km}$ | Mountain Ridge Siting |
| **8** | **MAC Stochastics** | Pure ALOHA Collision Probability | $P_{\text{coll}} = 1 - e^{-2G} \quad (G = \lambda \cdot T_{\text{packet}})$ | Uncoordinated Channel |
| **9** | **MAC Stochastics** | CAD / Slotted Backoff Probability | $P_{\text{coll}} = 1 - \prod_{i=0}^{K-1} \left(1 - \frac{i}{S}\right)$ | Sender & Repeater Jitter |
| **10** | **Queueing Theory** | Little's Law Ring Buffer Sizing | $N \ge \lambda \times W \times \text{Safety Factor} = 256\text{ slots}$ | Repeater Cache Sizing |
| **11** | **Embedded Timing** | Modulo $2^{32}-1$ Microsecond RTT | $\text{RTT}_{\mu s} = (2^{32} - 1 - t_{\text{start}}) + t_{\text{end}} + 1$ | Sender Node #3 Timer |
| **12** | **Network Latency** | Multi-Hop Relay Latency Delta | $\Delta T_{\text{hop}} = \text{RTT}_{\text{relay}} - \text{RTT}_{\text{direct}} \approx 245.3\text{ ms}$ | 2-Hop Relay Penalty |
| **13** | **Geodesics & Nav** | Great-Circle Haversine Distance | $d = 2R\text{ atan2}(\sqrt{a}, \sqrt{1-a})$ | Receiver Node #0 (LCD Page 6) |
| **14** | **Geodesics & Nav** | Forward Azimuth Bearing ($\theta$) | $\theta = \text{atan2}(\sin\Delta\lambda\cos\phi_2, \cos\phi_1\sin\phi_2 - \sin\phi_1\cos\phi_2\cos\Delta\lambda)$ | Receiver Node #0 Azimuth |
| **15** | **Signal DSP** | Exponential Moving Average (EMA) | $\overline{X}_k = \alpha X_k + (1 - \alpha)\overline{X}_{k-1} \quad (\alpha = 0.20)$ | Repeater & Receiver RF Filters |
| **16** | **Inertial Kinematics**| Euclidean Vector Norm ($\| \mathbf{a} \|$) | $\| \mathbf{a} \| = \sqrt{a_x^2 + a_y^2 + a_z^2}$ | Nano RP2040 Shock/Fall |
| **17** | **Inertial Kinematics**| Complementary Sensor Fusion | $\theta_k = \alpha(\theta_{k-1} + g_y\Delta t) + (1-\alpha)\theta_{\text{acc}} \quad (\alpha = 0.96)$ | Nano RP2040 Pitch & Roll |
| **18** | **Energy & Power** | Cyclic Duty Battery Runtime | $T_{\text{run}} = \frac{C_{\text{bat}} \cdot \text{usable}}{I_{\text{avg}}} \approx 55.1\text{ hours}$ | Mobile Hiker Node #3 Power |
| **19** | **Energy & Power** | Solar Photovoltaic Generation | $E_{\text{harvest}} = P_{\text{panel}} \cdot \text{PSH} \cdot T_{\text{canopy}} \cdot \eta \approx 7,020\text{ mWh/day}$ | Repeater Solar Autonomy |
| **20** | **Statistical Rigor** | Cochran Sample Size & Rule of 3 | $n = \frac{z^2 p(1-p)}{E^2} = 865\text{ pkts}, \quad n_{\text{SOS}} = \frac{3}{p_{\text{fail}}} = 600\text{ trials}$ | Statistical Quality & SAR Safety |

---

## Domain 1: LoRa Physical Layer & RF Modulation

### 1. Chirp Symbol Duration ($T_s$)
A LoRa symbol represents $SF$ bits encoded over a continuous frequency sweep across bandwidth $BW$:
$$T_s = \frac{2^{SF}}{BW} = \frac{2^8}{125,000\text{ Hz}} = \frac{256}{125,000\text{ s}} = 2.048\text{ ms}$$
Symbol rate: $R_s = \frac{1}{T_s} \approx 488.28\text{ symbols/sec}$.

### 2. Raw Physical Bit Rate ($R_b$)
Accounting for the forward error correction (FEC) coding rate ($CR = 4/5$):
$$R_b = SF \times \frac{BW}{2^{SF}} \times CR = 8 \times \left(\frac{125,000}{256}\right) \times \frac{4}{5} = 3,125\text{ bps} \approx 3.125\text{ kbps}$$

### 3. Exact Time-on-Air (ToA) Calculations
$$T_{\text{packet}} = T_{\text{preamble}} + T_{\text{payload}}$$
- Preamble: $T_{\text{preamble}} = (N_{\text{preamble}} + 4.25) \times T_s = (8 + 4.25) \times 2.048\text{ ms} = 25.088\text{ ms}$
- Payload symbol count for explicit header, CRC enabled ($SF=8, CR=4/5$):
  $$N_{\text{payload}} = 8 + \max\left(\left\lceil \frac{8PL - 4SF + 28 + 16(CRC) - 20H}{4(SF - 2DE)} \right\rceil \times 5, 0\right) = 8 + \max\left(\left\lceil \frac{8PL + 12}{24} \right\rceil \times 5, 0\right)$$

- **Uplink Telemetry ($PL \approx 110\text{ bytes}$)**:
  $$\lceil (8(110) + 12) / 24 \rceil = 38 \implies N_{\text{payload}} = 8 + 190 = 198\text{ symbols}$$
  $$T_{\text{packet (Uplink)}} = 25.088\text{ ms} + (198 \times 2.048\text{ ms}) \approx 430.59\text{ ms} \approx 0.431\text{ s}$$
- **Downlink ACK ($PL \approx 30\text{ bytes}$)**:
  $$\lceil (8(30) + 12) / 24 \rceil = 11 \implies N_{\text{payload}} = 8 + 55 = 63\text{ symbols}$$
  $$T_{\text{packet (ACK)}} = 25.088\text{ ms} + (63 \times 2.048\text{ ms}) \approx 154.11\text{ ms} \approx 0.154\text{ s}$$

---

## Domain 2: RF Propagation, Topography & Link Budget

### 4. Free-Space Path Loss (FSPL) & Friis Equation
$$\text{FSPL (dB)} = 20\log_{10}(d) + 20\log_{10}(f) + 20\log_{10}\left(\frac{4\pi}{c}\right) \approx 20\log_{10}(d\text{ [km]}) + 91.23\text{ dB} \quad (\text{at } 868\text{ MHz})$$

### 5. Thermal Noise Floor & Sensitivity Floor
$$N_0 = k_B \cdot T \cdot BW = (1.38 \times 10^{-23}) \times 290 \times 125,000 \approx -123\text{ dBm}$$
With Semtech receiver noise figure $NF \approx 6\text{ dB}$ and minimum demodulation limit $\text{SNR}_{\text{limit}} = -7.5\text{ dB}$:
$$\text{Theoretical Sensitivity} = -123\text{ dBm} + 6\text{ dB} - 7.5\text{ dB} = \mathbf{-124.5\text{ dBm}}$$

### 6. First Fresnel Zone Radius ($r_1$)
$$r_1 = 17.32 \times \sqrt{\frac{d_1 \cdot d_2}{f \cdot D}}$$
At link midpoint ($d_1 = d_2 = D/2$):
$$r_{1, \text{max}} = 17.32 \times \sqrt{\frac{D}{4f}} = 9.29 \times \sqrt{D\text{ [km]}}$$

### 7. 60% Fresnel Obstacle Clearance Rule
$$h_{\text{clearance}} \ge 0.60 \times r_1$$
For a $D = 5\text{ km}$ mountain hop:
$$r_1 = 9.29 \times \sqrt{5} \approx 20.77\text{ m} \implies h_{\text{clearance}} \ge 0.60 \times 20.77\text{ m} \approx \mathbf{12.46\text{ meters}}$$
With forest trees at $15\text{ m}$, the repeater mast must stand at $H_{\text{mast}} \ge 15 + 12.46 = 27.5\text{ m}$, or occupy a natural ridge $\ge 30\text{ m}$ higher than the valley.

---

## Domain 3: Contention, Queueing & Cache Sizing

### 8. Pure ALOHA Collision Stochastics
Channel load: $G = \lambda \cdot T_{\text{packet}}$.
$$P_{\text{success}} = e^{-2G}, \quad P_{\text{collision}} = 1 - e^{-2G}$$
When retransmission jitter is smaller than frame Time-on-Air ($W_{\text{jitter}} < T_{\text{packet}} \approx 431\text{ ms}$), packets overlap in the time domain, forcing collision probability toward $100\%$.

### 9. CAD-Assisted / Slotted Backoff Probability
Dividing the channel into $S$ orthogonal slots ($T_{\text{slot}} \ge T_{\text{packet}}$) for $K$ contending nodes:
$$P_{\text{collision}} = 1 - \prod_{i=0}^{K-1} \left(1 - \frac{i}{S}\right)$$
- Setting sender jitter to $[0, 1500\text{ ms}]$ provides $S = 4$ independent $430\text{ ms}$ slots, dropping collision probability from $100\%$ down to $34\%-62\%$ under heavy contention.
- Setting repeater relay delay to $[450\text{ ms}, 900\text{ ms}]$ guarantees the incoming direct transmission has completely cleared the ether before forwarding.

### 10. Little's Law Cache Buffer Sizing (Repeater Node #99)
$$N \ge \lambda \times W \times \text{Safety Factor}$$
For $N_{\text{nodes}} = 60\text{ hikers}$ sending every $3\text{ s}$, arrival rate is $\lambda = 20\text{ pkts/s}$.
- A 16-slot cache holds entries for only $W = 16 / 20 = \mathbf{0.8\text{ seconds}}$ (fails the 5-minute deduplication window).
- Sizing for $W = 10\text{ s}$ burst window with $1.28\times$ safety factor:
  $$N = 20 \times 10 \times 1.28 = \mathbf{256\text{ slots}}$$
- Memory allocation on SAMD21: $256 \times 16\text{ bytes} = 4.0\text{ KB}$ SRAM ($12.5\%$ of $32\text{ KB}$ SRAM), leaving $> 25\text{ KB}$ free.

---

## Domain 4: Network Latency, Timing & Signal DSP

### 11. Modulo $2^{32}-1$ Microsecond RTT Subtraction
Because SAMD21 `micros()` overflows every $\approx 71.58\text{ minutes}$:
$$\text{RTT}_{\mu s} = \begin{cases} t_{\text{end}} - t_{\text{start}} & \text{if } t_{\text{end}} \ge t_{\text{start}} \\ (2^{32} - 1 - t_{\text{start}}) + t_{\text{end}} + 1 & \text{if } t_{\text{end}} < t_{\text{start}} \end{cases}$$

### 12. Multi-Hop Relayed Latency Penalty
$$\Delta T_{\text{hop}} = \text{RTT}_{\text{relay}} - \text{RTT}_{\text{direct}} = 387.6\text{ ms} - 142.3\text{ ms} \approx \mathbf{245.3\text{ ms}}$$
Directly equals one additional packet Time-on-Air plus MCU firmware turnaround delay.

### 13. Great-Circle Haversine Distance (Receiver Node #0)
$$\Delta\phi = (\phi_2 - \phi_1)\frac{\pi}{180}, \quad \Delta\lambda = (\lambda_2 - \lambda_1)\frac{\pi}{180}$$
$$a = \sin^2\left(\frac{\Delta\phi}{2}\right) + \cos(\phi_1)\cos(\phi_2)\sin^2\left(\frac{\Delta\lambda}{2}\right)$$
$$d = 2 \cdot R_{\text{Earth}} \cdot \text{atan2}\left(\sqrt{a}, \sqrt{1 - a}\right) \quad (R_{\text{Earth}} = 6371.0\text{ km})$$
Computed live and displayed on **Page 6** of the receiver LCD.

### 14. Forward Azimuth Navigation Bearing ($\theta$)
$$y = \sin(\Delta\lambda)\cos(\phi_2), \quad x = \cos(\phi_1)\sin(\phi_2) - \sin(\phi_1)\cos(\phi_2)\cos(\Delta\lambda)$$
$$\theta = \left(\text{atan2}(y, x) \times \frac{180}{\pi} + 360\right) \pmod{360}$$

### 15. Exponential Moving Average (EMA) RF Link Filter
$$\overline{\text{RSSI}}_k = \alpha \cdot \text{RSSI}_k + (1 - \alpha) \cdot \overline{\text{RSSI}}_{k-1}$$
$$\overline{\text{SNR}}_k = \alpha \cdot \text{SNR}_k + (1 - \alpha) \cdot \overline{\text{SNR}}_{k-1}$$
Where $\alpha = 0.20$ (80% historical dampening) eliminates multipath foliage flicker.

---

## Domain 5: Inertial Kinematics & Energy Budgets

### 16. Euclidean Acceleration Vector Norm
$$\| \mathbf{a} \| = \sqrt{a_x^2 + a_y^2 + a_z^2}$$
- Equilibrium at rest: $\| \mathbf{a} \| \approx 1.0\text{ }g$
- Freefall emergency condition: $\| \mathbf{a} \| < 0.25\text{ }g$
- Violent impact threshold: $\| \mathbf{a} \| > 2.50\text{ }g$

### 17. Complementary Sensor Fusion (Pitch & Roll)
$$\theta_{\text{acc}} = \text{atan2}\left(-a_x, \sqrt{a_y^2 + a_z^2}\right) \times \frac{180}{\pi}, \quad \phi_{\text{acc}} = \text{atan2}(a_y, a_z) \times \frac{180}{\pi}$$
$$\theta_k = \alpha \cdot (\theta_{k-1} + g_y \cdot \Delta t) + (1 - \alpha) \cdot \theta_{\text{acc}} \quad (\alpha = 0.96, \Delta t = 25\text{ ms})$$

### 18. Cyclic Duty Battery Operating Lifetime
$$I_{\text{avg}} = \frac{(I_{\text{tx}} T_{\text{tx}}) + (I_{\text{rx}} T_{\text{rx}}) + (I_{\text{sense}} T_{\text{sense}}) + (I_{\text{idle}} T_{\text{idle}})}{T_{\text{period}}} \approx \mathbf{38.57\text{ mA}}$$
$$T_{\text{runtime}} = \frac{C_{\text{bat}} \times \text{usable}}{I_{\text{avg}}} = \frac{2500\text{ mAh} \times 0.85}{38.57\text{ mA}} \approx \mathbf{55.09\text{ hours}} \approx 2.29\text{ days}$$

### 19. Mountaintop Solar Energy Harvesting Equilibrium
$$E_{\text{harvest}} = P_{\text{panel}} \times \text{PSH} \times T_{\text{canopy}} \times \eta_{\text{sys}} = 5\text{ W} \times 4.5\text{ h} \times 0.40 \times 0.78 = \mathbf{7,020\text{ mWh/day}}$$
Daily consumption of continuous receive repeater ($28\text{ mA}$ at $3.7\text{ V}$):
$$E_{\text{consume}} = 3.7\text{ V} \times 0.028\text{ A} \times 24\text{ h} = 2,486\text{ mWh/day}$$
$$\text{Autonomy Margin} = \frac{7020}{2486} = \mathbf{2.82\times} \quad (\text{Perpetual self-powered operation})$$

---

## Domain 6: Statistical Rigor & Search-and-Rescue Reliability

### 20. Cochran Sample Sizing & Rule of Three
- **Field Test Statistical Significance**:
  $$n = \frac{z^2 \cdot p(1 - p)}{E^2} = \frac{(1.96)^2 \cdot 0.90(0.10)}{(0.02)^2} = \mathbf{865\text{ packets}}$$
  Every test terrain scenario requires at least 865 packets to claim $\pm 2\%$ error margin at $95\%$ confidence.
- **Life-Safety SOS Verification (Rule of Three)**:
  $$p_{\text{failure}} \le \frac{3}{n} \implies 0.005 = \frac{3}{n} \implies n = \mathbf{600\text{ consecutive successful emergency trials}}$$
- **Parallel Path Reliability ($R_{\text{sys}})**:
  $$R_{\text{sys}} = 1 - (1 - R_{\text{direct}})(1 - R_{\text{relay}}) = 1 - (1 - 0.70)(1 - 0.80) = \mathbf{94.0\%}$$
  Proves that deploying the mountain repeater cuts packet loss rate by a factor of 5 ($30\% \rightarrow 6\%$).
