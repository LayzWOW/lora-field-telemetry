# Plans to be added/discuss after lecturer meeting

---

## 1) Fixing the timing problem
The reported 142ms direct to RTT is way below the physical minimum (over 1000ms for a ~133byte packet at SF10). Before anything else, bring a plan for measuring it with a **logic analyzer**. 

## 2) Design the 20 byte binary payload  
The document has a field layout (node ID, message ID, flags, etc.). Good output would be:
* A byte level specification with bit flags for telemetry, ACK, SOS, and relayed
* A decision on whether the 4 byte MAC is worth the airtime (OTA reference) cost
* A quick comparison table of airtime versus the current ASCII format

## 3) Measure the path loss exponent from data that I already have 
Existing logs contains coordinates and RSSI, so that it could fit RSSI = a - 10n*log10(d) with separate LOS (Line-of-Sight) and NLOS (Non-Line-of-Sight). This turns anecdotes into a model that can use to space repeaters. We'll need at least 200 packets across five distance checkpoints
