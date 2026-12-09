package main

import (
	"bufio"
	"database/sql"
	_ "embed"
	"encoding/json"
	"fmt"
	"log"
	"net/http"
	"os"
	"strconv"
	"strings"
	"sync"
	"time"

	"go.bug.st/serial"
	_ "modernc.org/sqlite"
)

//go:embed index.html
var htmlDashboard string

type TelemetryRecord struct {
	ID        int64     `json:"id"`
	NodeID    string    `json:"node_id"`
	PktNum    string    `json:"pkt_num"`
	Temp      string    `json:"temp"`
	Hum       string    `json:"hum"`
	Bat       string    `json:"bat"`
	Lat       string    `json:"lat"`
	Lon       string    `json:"lon"`
	Fix       string    `json:"fix"`
	Message   string    `json:"message"`
	Relay     string    `json:"relay"`
	PingUs    int64     `json:"ping_us"`
	PingMs    float64   `json:"ping_ms"`
	RSSI      int       `json:"rssi"`
	SNR       float64   `json:"snr"`
	Raw       string    `json:"raw"`
	CreatedAt time.Time `json:"created_at"`
}

type PingSession struct {
	ID        int64     `json:"id"`
	NodeID    string    `json:"node_id"`
	PktNum    string    `json:"pkt_num"`
	PingUs    int64     `json:"ping_us"`
	PingMs    float64   `json:"ping_ms"`
	Relay     string    `json:"relay"`
	RSSI      int       `json:"rssi"`
	SNR       float64   `json:"snr"`
	CreatedAt time.Time `json:"created_at"`
}

var (
	db          *sql.DB
	liveLock    sync.RWMutex
	liveData    = make(map[string]TelemetryRecord)
	pingHistory []PingSession
)

func initDB() {
	var err error
	db, err = sql.Open("sqlite", "telemetry.db")
	if err != nil {
		log.Fatalf("Failed to open sqlite db: %v", err)
	}

	createTableQuery := `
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
		message TEXT DEFAULT '',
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
	);`
	if _, err := db.Exec(createTableQuery); err != nil {
		log.Fatalf("Failed to create tables: %v", err)
	}

	db.Exec("ALTER TABLE telemetry ADD COLUMN ping_us INTEGER DEFAULT 0;")
	db.Exec("ALTER TABLE telemetry ADD COLUMN ping_ms REAL DEFAULT 0;")
	db.Exec("ALTER TABLE telemetry ADD COLUMN message TEXT DEFAULT '';")

	log.Println("[DB] SQLite database initialized (telemetry.db)")
}

func extractField(line, key string) string {
	idx := strings.Index(line, key)
	if idx == -1 {
		return "--"
	}
	start := idx + len(key)
	end := strings.Index(line[start:], "|")
	if end == -1 {
		return strings.TrimSpace(line[start:])
	}
	return strings.TrimSpace(line[start : start+end])
}

func recordPingSession(nodeId, pktNum, relay string, pingUs int64, pingMs float64, rssi int, snr float64, t time.Time) {
	session := PingSession{
		NodeID:    nodeId,
		PktNum:    pktNum,
		PingUs:    pingUs,
		PingMs:    pingMs,
		Relay:     relay,
		RSSI:      rssi,
		SNR:       snr,
		CreatedAt: t,
	}

	liveLock.Lock()
	pingHistory = append([]PingSession{session}, pingHistory...)
	if len(pingHistory) > 100 {
		pingHistory = pingHistory[:100]
	}
	liveLock.Unlock()

	insertPingSQL := `INSERT INTO ping_sessions(node_id, pkt_num, ping_us, ping_ms, relay, rssi, snr, created_at)
	VALUES(?, ?, ?, ?, ?, ?, ?, ?)`
	if _, err := db.Exec(insertPingSQL, nodeId, pktNum, pingUs, pingMs, relay, rssi, snr, t); err != nil {
		log.Printf("[DB ERROR] Insert ping_session failed: %v", err)
	}
}

var presetMessages = map[string]string{
	"1": "EMERGENCY: SOS HELP",
	"2": "INJURY: MEDICAL NEED",
	"3": "LOST: NEED NAV HELP",
	"4": "BAD WEATHER: SHELTER",
	"5": "LOW SUPPLIES / WATER",
	"6": "ALL OK: AT CHECKPOINT",
}

func parseAndSave(rawLine string, rssi int, snr float64) {
	node := extractField(rawLine, "NODE:")
	pkt := extractField(rawLine, "PKT:")
	temp := extractField(rawLine, "TEMP:")
	hum := extractField(rawLine, "HUM:")
	bat := extractField(rawLine, "BAT:")
	lat := extractField(rawLine, "LAT:")
	lon := extractField(rawLine, "LON:")
	fix := extractField(rawLine, "FIX:")
	message := extractField(rawLine, "MSG:")
	if message == "--" {
		message = ""
	} else if expanded, ok := presetMessages[message]; ok {
		message = expanded
	}
	relay := extractField(rawLine, "RELAY:")
	if relay == "--" {
		relay = "Direct"
	}
	rttStr := extractField(rawLine, "RTT:")
	pingUs := int64(0)
	pingMs := 0.0
	if rttStr != "--" {
		if us, err := strconv.ParseInt(rttStr, 10, 64); err == nil && us > 0 {
			pingUs = us
			pingMs = float64(us) / 1000.0
		}
	}

	record := TelemetryRecord{
		NodeID:    node,
		PktNum:    pkt,
		Temp:      temp,
		Hum:       hum,
		Bat:       bat,
		Lat:       lat,
		Lon:       lon,
		Fix:       fix,
		Message:   message,
		Relay:     relay,
		PingUs:    pingUs,
		PingMs:    pingMs,
		RSSI:      rssi,
		SNR:       snr,
		Raw:       rawLine,
		CreatedAt: time.Now(),
	}

	liveLock.Lock()
	if prev, exists := liveData[node]; exists {
		if pingUs == 0 && prev.PingUs > 0 {
			record.PingUs = prev.PingUs
			record.PingMs = prev.PingMs
		}
		if message == "" && prev.Message != "" {
			record.Message = prev.Message
		}
	}
	liveData[node] = record
	liveLock.Unlock()

	if pingUs > 0 {
		recordPingSession(node, pkt, relay, pingUs, pingMs, rssi, snr, record.CreatedAt)
	}

	insertSQL := `INSERT INTO telemetry(node_id, pkt_num, temp, hum, bat, lat, lon, fix, message, relay, ping_us, ping_ms, rssi, snr, raw, created_at)
	VALUES(?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)`
	res, err := db.Exec(insertSQL, node, pkt, temp, hum, bat, lat, lon, fix, message, relay, pingUs, pingMs, rssi, snr, rawLine, record.CreatedAt)
	if err != nil {
		log.Printf("[DB ERROR] Insert failed: %v", err)
	} else {
		id, _ := res.LastInsertId()
		record.ID = id
		if pingUs > 0 {
			log.Printf("[INGEST] Saved Node #%s Pkt #%s (ID: %d) | Ping: %.2f ms (%d µs)", node, pkt, id, pingMs, pingUs)
		} else {
			log.Printf("[INGEST] Saved Node #%s Pkt #%s (ID: %d)", node, pkt, id)
		}
	}
}

func startSerialReader(portName string, baudRate int) {
	mode := &serial.Mode{
		BaudRate: baudRate,
	}

	for {
		log.Printf("[SERIAL] Connecting to %s at %d baud...", portName, baudRate)
		port, err := serial.Open(portName, mode)
		if err != nil {
			log.Printf("[SERIAL ERROR] Could not open %s: %v. Retrying in 3s...", portName, err)
			time.Sleep(3 * time.Second)
			continue
		}

		log.Printf("[SERIAL] Connected to %s successfully!", portName)
		scanner := bufio.NewScanner(port)
		pendingRSSI := 0
		pendingSNR := 0.0

		for scanner.Scan() {
			line := strings.TrimSpace(scanner.Text())
			if line == "" {
				continue
			}

			if strings.Contains(line, "RSSI =") && strings.Contains(line, "SNR =") {
				for _, p := range strings.Split(line, "|") {
					if strings.Contains(p, "RSSI =") {
						rssiStr := strings.TrimSpace(strings.ReplaceAll(strings.ReplaceAll(p, "RF Quality :", ""), "RSSI =", ""))
						rssiStr = strings.TrimSuffix(rssiStr, " dBm")
						pendingRSSI, _ = strconv.Atoi(strings.TrimSpace(rssiStr))
					}
					if strings.Contains(p, "SNR =") {
						snrStr := strings.TrimSpace(strings.ReplaceAll(p, "SNR =", ""))
						snrStr = strings.TrimSuffix(snrStr, " dB")
						pendingSNR, _ = strconv.ParseFloat(strings.TrimSpace(snrStr), 64)
					}
				}
			}

			if strings.Contains(line, "Ping (RTT) :") && strings.Contains(line, "us)") {
				idxStart := strings.Index(line, "(")
				idxEnd := strings.Index(line, "us)")
				if idxStart != -1 && idxEnd > idxStart {
					usStr := strings.TrimSpace(line[idxStart+1 : idxEnd])
					if usVal, err := strconv.ParseInt(usStr, 10, 64); err == nil && usVal > 0 {
						liveLock.Lock()
						for k, nodeRec := range liveData {
							nodeRec.PingUs = usVal
							nodeRec.PingMs = float64(usVal) / 1000.0
							liveData[k] = nodeRec
						}
						liveLock.Unlock()
					}
				}
			}

			if strings.Contains(line, "NODE:") && strings.Contains(line, "PKT:") {
				rawPayload := line
				if idx := strings.Index(line, "NODE:"); idx != -1 {
					rawPayload = line[idx:]
				}
				parseAndSave(rawPayload, pendingRSSI, pendingSNR)
			}
		}

		if err := scanner.Err(); err != nil {
			log.Printf("[SERIAL DISCONNECT] Scanner error: %v", err)
		}
		port.Close()
		time.Sleep(2 * time.Second)
	}
}

func main() {
	initDB()

	portName := "/dev/ttyACM0"
	if len(os.Args) > 1 {
		portName = os.Args[1]
	}

	go startSerialReader(portName, 115200)

	http.HandleFunc("/api/nodes", func(w http.ResponseWriter, r *http.Request) {
		liveLock.RLock()
		defer liveLock.RUnlock()
		w.Header().Set("Content-Type", "application/json")
		json.NewEncoder(w).Encode(liveData)
	})

	http.HandleFunc("/api/pings", func(w http.ResponseWriter, r *http.Request) {
		liveLock.RLock()
		defer liveLock.RUnlock()

		if len(pingHistory) > 0 {
			w.Header().Set("Content-Type", "application/json")
			json.NewEncoder(w).Encode(pingHistory)
			return
		}

		rows, err := db.Query(`SELECT id, node_id, pkt_num, ping_us, ping_ms, relay, rssi, snr, created_at 
		FROM ping_sessions ORDER BY id DESC LIMIT 50`)
		if err != nil {
			http.Error(w, err.Error(), http.StatusInternalServerError)
			return
		}
		defer rows.Close()

		var list []PingSession
		for rows.Next() {
			var rec PingSession
			rows.Scan(&rec.ID, &rec.NodeID, &rec.PktNum, &rec.PingUs, &rec.PingMs, &rec.Relay, &rec.RSSI, &rec.SNR, &rec.CreatedAt)
			list = append(list, rec)
		}

		if err := rows.Err(); err != nil {
			http.Error(w, err.Error(), http.StatusInternalServerError)
			return
		}

		w.Header().Set("Content-Type", "application/json")
		json.NewEncoder(w).Encode(list)
	})

	http.HandleFunc("/api/history", func(w http.ResponseWriter, r *http.Request) {
		rows, err := db.Query(`SELECT id, node_id, pkt_num, temp, hum, bat, lat, lon, fix, COALESCE(message, ''), relay, ping_us, ping_ms, rssi, snr, raw, created_at 
		FROM telemetry ORDER BY id DESC LIMIT 50`)
		if err != nil {
			http.Error(w, err.Error(), http.StatusInternalServerError)
			return
		}
		defer rows.Close()

		var list []TelemetryRecord
		for rows.Next() {
			var rec TelemetryRecord
			rows.Scan(&rec.ID, &rec.NodeID, &rec.PktNum, &rec.Temp, &rec.Hum, &rec.Bat,
			&rec.Lat, &rec.Lon, &rec.Fix, &rec.Message, &rec.Relay, &rec.PingUs, &rec.PingMs, &rec.RSSI, &rec.SNR, &rec.Raw, &rec.CreatedAt)
			list = append(list, rec)
		}

		if err := rows.Err(); err != nil {
			http.Error(w, err.Error(), http.StatusInternalServerError)
			return
		}

		w.Header().Set("Content-Type", "application/json")
		json.NewEncoder(w).Encode(list)
	})

	http.HandleFunc("/", func(w http.ResponseWriter, r *http.Request) {
		w.Header().Set("Content-Type", "text/html")
		fmt.Fprint(w, htmlDashboard)
	})

	listenAddr := "0.0.0.0:8080"
	log.Printf("[HTTP] Web Dashboard running at http://%s", listenAddr)
	log.Fatal(http.ListenAndServe(listenAddr, nil))
}
