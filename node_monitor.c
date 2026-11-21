#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <signal.h>
#include <time.h>
#include <sys/select.h>
// #include <errno.h>

// Screen position & cursor controls (No colors)
#define ANSI_CLEAR        "\033[2J"
#define ANSI_HOME         "\033[H"
#define ANSI_HIDE_CURSOR  "\033[?25l"
#define ANSI_SHOW_CURSOR  "\033[?25h"

// Unicode Box Drawing characters
#define B_TL "┌"
#define B_TR "┐"
#define B_BL "└"
#define B_BR "┘"
#define B_H  "─"
#define B_V  "│"
#define B_TJ "┬"
#define B_BJ "┴"
#define B_LJ "├"
#define B_RJ "┤"
#define B_X  "┼"

#define MAX_NODES 4

// Printable column widths:
// W0:  NODE         = 9  (" %-7.7s ")   -> " Node #1 "
// W1:  GPS FIX      = 10 (" %-8.8s ")   -> " 3D LOCK  "
// W2:  LATITUDE     = 12 (" %-10.10s ") -> " 1.467432   "
// W3:  LONGITUDE    = 13 (" %-11.11s ") -> " 110.428848  "
// W4:  TEMP(C)      = 8  (" %-6.6s ")   -> " 24.5   "
// W5:  HUM(%)       = 7  (" %-5.5s ")   -> " 61.3  "
// W6:  BAT(%)       = 7  (" %-5.5s ")   -> " 100%  "
// W7:  PING (ms/us) = 12 (" %-10.10s ") -> " 142.3 ms  "
// W8:  ACK STAT     = 10 (" %-8.8s ")   -> " ACK OK   "
// W9:  SIG RSSI/SNR = 14 (" %-12.12s ") -> " -78dBm/6.0dB "
// W10: LAST SEEN    = 11 (" %-9.9s ")   -> " 11:22:33  "
#define W0 9
#define W1 10
#define W2 12
#define W3 13
#define W4 8
#define W5 7
#define W6 7
#define W7 12
#define W8 10
#define W9 14
#define W10 11

// Total inner width = sum(W0..W10) + 10 interior borders = 113 + 10 = 123 printable columns
#define TOTAL_INNER (W0 + W1 + W2 + W3 + W4 + W5 + W6 + W7 + W8 + W9 + W10 + 10)

typedef struct {
    int active;
    char node_id[16];
    char pkt_num[16];
    char temp[16];
    char hum[16];
    char bat[16];
    char lat[32];
    char lon[32];
    char fix[16];
    char sf[8];
    char pwr[8];
    char ping_ms[16];
    char ping_us[16];
    char ack[16];
    char rssi[16];
    char snr[16];
    char last_seen[32];
    char raw_payload[140];
    unsigned long packet_count;
} NodeData;

static volatile int keep_running = 1;
static NodeData nodes[MAX_NODES];

void handle_signal(int sig) {
    (void)sig;
    keep_running = 0;
}

static void safe_copy(char *dest, size_t dest_size, const char *src) {
    if (!dest || dest_size == 0) return;
    size_t i = 0;
    while (i < dest_size - 1 && src[i] != '\0') {
        dest[i] = src[i];
        i++;
    }
    dest[i] = '\0';
}

int open_serial_port(const char *port_path) {
    int fd = open(port_path, O_RDWR | O_NOCTTY | O_NDELAY);
    if (fd == -1) return -1;

    struct termios options;
    if (tcgetattr(fd, &options) != 0) {
        close(fd);
        return -1;
    }

    cfsetispeed(&options, B115200);
    cfsetospeed(&options, B115200);

    options.c_cflag &= ~PARENB;
    options.c_cflag &= ~CSTOPB;
    options.c_cflag &= ~CSIZE;
    options.c_cflag |= CS8;
    options.c_cflag &= ~CRTSCTS;
    options.c_cflag |= (CLOCAL | CREAD);

    options.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    options.c_iflag &= ~(IXON | IXOFF | IXANY | ICRNL | INLCR | IGNCR);
    options.c_oflag &= ~OPOST;

    options.c_cc[VMIN] = 0;
    options.c_cc[VTIME] = 0;

    tcflush(fd, TCIFLUSH);
    if (tcsetattr(fd, TCSANOW, &options) != 0) {
        close(fd);
        return -1;
    }

    return fd;
}

int extract_field(const char *line, const char *key, char *out_val, size_t max_len) {
    const char *start = strstr(line, key);
    if (!start) return 0;

    start += strlen(key);
    const char *end = strchr(start, '|');
    if (!end) end = strchr(start, '\r');
    if (!end) end = strchr(start, '\n');
    if (!end) end = start + strlen(start);

    size_t len = (size_t)(end - start);
    if (len >= max_len) len = max_len - 1;
    strncpy(out_val, start, len);
    out_val[len] = '\0';
    return 1;
}

void parse_incoming_line(const char *line) {
    // Check for standard structured payload: "NODE:x|PKT:x|..."
    if (strstr(line, "NODE:")) {
        char nid[16];
        if (!extract_field(line, "NODE:", nid, sizeof(nid))) return;

        int node_num = atoi(nid);
        if (node_num < 1 || node_num > MAX_NODES) return;
        int idx = node_num - 1;

        NodeData *n = &nodes[idx];
        n->active = 1;
        safe_copy(n->node_id, sizeof(n->node_id), nid);

        char val[64];
        if (extract_field(line, "PKT:", val, sizeof(val)))  safe_copy(n->pkt_num, sizeof(n->pkt_num), val);
        if (extract_field(line, "TEMP:", val, sizeof(val))) safe_copy(n->temp, sizeof(n->temp), val);
        if (extract_field(line, "HUM:", val, sizeof(val)))  safe_copy(n->hum, sizeof(n->hum), val);
        if (extract_field(line, "BAT:", val, sizeof(val)))  safe_copy(n->bat, sizeof(n->bat), val);
        if (extract_field(line, "LAT:", val, sizeof(val)))  safe_copy(n->lat, sizeof(n->lat), val);
        if (extract_field(line, "LON:", val, sizeof(val)))  safe_copy(n->lon, sizeof(n->lon), val);
        if (extract_field(line, "FIX:", val, sizeof(val)))  safe_copy(n->fix, sizeof(n->fix), val);
        if (extract_field(line, "SF:", val, sizeof(val)))   safe_copy(n->sf, sizeof(n->sf), val);
        if (extract_field(line, "PWR:", val, sizeof(val)))  safe_copy(n->pwr, sizeof(n->pwr), val);

        if (extract_field(line, "RTT:", val, sizeof(val))) {
            safe_copy(n->ping_us, sizeof(n->ping_us), val);
            double ms = atof(val) / 1000.0;
            snprintf(n->ping_ms, sizeof(n->ping_ms), "%.1f ms", ms);
        }

        safe_copy(n->ack, sizeof(n->ack), "ACK OK");

        n->packet_count++;
        safe_copy(n->raw_payload, sizeof(n->raw_payload), line);
        char *nl = strpbrk(n->raw_payload, "\r\n");
        if (nl) *nl = '\0';

        time_t now = time(NULL);
        struct tm *t = localtime(&now);
        if (t) {
            strftime(n->last_seen, sizeof(n->last_seen), "%H:%M:%S", t);
        }
    }
    // Also parse receiver Ping output:
    // "Ping (RTT) : 142.35 ms (142350 us)"
    if (strstr(line, "Ping (RTT) :") && strstr(line, "us)")) {
        const char *p_us = strstr(line, "(");
        if (p_us) {
            long us_val = 0;
            if (sscanf(p_us + 1, "%ld", &us_val) == 1 && us_val > 0) {
                for (int i = 0; i < MAX_NODES; i++) {
                    if (nodes[i].active) {
                        snprintf(nodes[i].ping_us, sizeof(nodes[i].ping_us), "%ld", us_val);
                        snprintf(nodes[i].ping_ms, sizeof(nodes[i].ping_ms), "%.1f ms", (double)us_val / 1000.0);
                    }
                }
            }
        }
    }

    // Also parse receiver RF telemetry output:
    // "RF Quality : RSSI = -78 dBm | SNR = 6.20 dB"
    if (strstr(line, "RSSI = ")) {
        const char *p_rssi = strstr(line, "RSSI = ");
        const char *p_snr = strstr(line, "SNR = ");
        if (p_rssi && p_snr) {
            char r_buf[16] = {0};
            char s_buf[16] = {0};
            sscanf(p_rssi, "RSSI = %15s", r_buf);
            sscanf(p_snr, "SNR = %15s", s_buf);
            for (int i = 0; i < MAX_NODES; i++) {
                if (nodes[i].active) {
                    safe_copy(nodes[i].rssi, sizeof(nodes[i].rssi), r_buf);
                    safe_copy(nodes[i].snr, sizeof(nodes[i].snr), s_buf);
                }
            }
        }
    }
}

static void print_h(int count) {
    for (int i = 0; i < count; i++) {
        fputs(B_H, stdout);
    }
}

void render_dashboard(const char *port0, const char *port1) {
    printf(ANSI_HOME);

    // 1. Top border
    printf(B_TL);
    print_h(TOTAL_INNER);
    printf(B_TR "\n");

    // 2. Main title row (exact 123 printable chars inside border)
    // 38 spaces + 47 title text + 38 spaces = 123
    printf(B_V "                                      LORA MESH TELEMETRY MONITOR (ADR & ACK ENABLED)                                      " B_V "\n");

    // 3. Title divider
    printf(B_LJ);
    print_h(TOTAL_INNER);
    printf(B_RJ "\n");

    // 4. Port metadata row (exact 123 printable chars)
    // 10 + 14 + 11 + 14 + 9 + 14 + 9 + 14 + 8 + 8 + 12 spaces = 123
    char p1_buf[16], p2_buf[16];
    snprintf(p1_buf, sizeof(p1_buf), "%-14.14s", port0 ? port0 : "Disconnected");
    snprintf(p2_buf, sizeof(p2_buf), "%-14.14s", port1 ? port1 : "Disconnected");

    printf(B_V "  Port 1: %-14.14s │ Port 2: %-14.14s │ Band: %-14.14s │ Mesh: %-14.14s │ ADR: %-8.8s            " B_V "\n",
           p1_buf, p2_buf, "868 MHz (MKR)", "P2P REPEATER", "ACTIVE");

    // 5. Column top header divider
    printf(B_LJ);
    print_h(W0);  printf(B_TJ);
    print_h(W1);  printf(B_TJ);
    print_h(W2);  printf(B_TJ);
    print_h(W3);  printf(B_TJ);
    print_h(W4);  printf(B_TJ);
    print_h(W5);  printf(B_TJ);
    print_h(W6);  printf(B_TJ);
    print_h(W7);  printf(B_TJ);
    print_h(W8);  printf(B_TJ);
    print_h(W9);  printf(B_TJ);
    print_h(W10);
    printf(B_RJ "\n");

    // 6. Column header text (exact field widths matching W0..W10)
    printf(B_V " %-7.7s "
           B_V " %-8.8s "
           B_V " %-10.10s "
           B_V " %-11.11s "
           B_V " %-6.6s "
           B_V " %-5.5s "
           B_V " %-5.5s "
           B_V " %-10.10s "
           B_V " %-8.8s "
           B_V " %-12.12s "
           B_V " %-9.9s " B_V "\n",
           "NODE", "GPS FIX", "LATITUDE", "LONGITUDE", "TEMP C", "HUM %", "BAT %", "PING (ms)", "ACK STAT", "RSSI / SNR", "LAST SEEN");

    // 7. Divider before Data Rows
    printf(B_LJ);
    print_h(W0);  printf(B_X);
    print_h(W1);  printf(B_X);
    print_h(W2);  printf(B_X);
    print_h(W3);  printf(B_X);
    print_h(W4);  printf(B_X);
    print_h(W5);  printf(B_X);
    print_h(W6);  printf(B_X);
    print_h(W7);  printf(B_X);
    print_h(W8);  printf(B_X);
    print_h(W9);  printf(B_X);
    print_h(W10);
    printf(B_RJ "\n");

    // 8. Data Rows (Nodes 1 to MAX_NODES)
    for (int i = 0; i < MAX_NODES; i++) {
        NodeData *n = &nodes[i];
        const char *fix_txt = "NO DATA";
        if (n->active) {
            if (strcmp(n->fix, "1") == 0) fix_txt = "3D LOCK";
            else fix_txt = "SEARCH";
        }

        char c_node[16], c_fix[16], c_lat[20], c_lon[20], c_temp[16], c_hum[16], c_bat[16];
        char c_ping[20], c_ack[16], c_sig[20], c_seen[16];

        snprintf(c_node, sizeof(c_node), "Node #%d", i + 1);
        snprintf(c_fix,  sizeof(c_fix),  "%s", fix_txt);
        snprintf(c_lat,  sizeof(c_lat),  "%s", n->active ? n->lat : "--");
        snprintf(c_lon,  sizeof(c_lon),  "%s", n->active ? n->lon : "--");
        snprintf(c_temp, sizeof(c_temp), "%s", n->active ? n->temp : "--");
        snprintf(c_hum,  sizeof(c_hum),  "%s", n->active ? n->hum : "--");
        snprintf(c_bat,  sizeof(c_bat),  "%s%s", n->active ? n->bat : "--", n->active ? "%" : "");

        if (n->active && strlen(n->ping_ms) > 0) {
            snprintf(c_ping, sizeof(c_ping), "%s", n->ping_ms);
        } else {
            snprintf(c_ping, sizeof(c_ping), "%s", n->active ? "--" : "--");
        }

        snprintf(c_ack, sizeof(c_ack), "%s", n->active ? (strlen(n->ack) > 0 ? n->ack : "OK") : "--");

        if (n->active && strlen(n->rssi) > 0) {
            snprintf(c_sig, sizeof(c_sig), "%sdB/%sdB", n->rssi, n->snr);
        } else {
            snprintf(c_sig, sizeof(c_sig), "%s", n->active ? "ACTIVE" : "--");
        }

        snprintf(c_seen, sizeof(c_seen), "%s", n->active ? n->last_seen : "--");

        // Exact width matching with %-N.Ns ensures zero drift
        printf(B_V " %-7.7s "
               B_V " %-8.8s "
               B_V " %-10.10s "
               B_V " %-11.11s "
               B_V " %-6.6s "
               B_V " %-5.5s "
               B_V " %-5.5s "
               B_V " %-10.10s "
               B_V " %-8.8s "
               B_V " %-12.12s "
               B_V " %-9.9s " B_V "\n",
               c_node, c_fix, c_lat, c_lon, c_temp, c_hum, c_bat, c_ping, c_ack, c_sig, c_seen);

        if (i < MAX_NODES - 1) {
            printf(B_LJ);
            print_h(W0);  printf(B_X);
            print_h(W1);  printf(B_X);
            print_h(W2);  printf(B_X);
            print_h(W3);  printf(B_X);
            print_h(W4);  printf(B_X);
            print_h(W5);  printf(B_X);
            print_h(W6);  printf(B_X);
            print_h(W7);  printf(B_X);
            print_h(W8);  printf(B_X);
            print_h(W9);  printf(B_X);
            print_h(W10);
            printf(B_RJ "\n");
        }
    }

    // 9. Close column headers into raw data section
    printf(B_LJ);
    print_h(W0);  printf(B_BJ);
    print_h(W1);  printf(B_BJ);
    print_h(W2);  printf(B_BJ);
    print_h(W3);  printf(B_BJ);
    print_h(W4);  printf(B_BJ);
    print_h(W5);  printf(B_BJ);
    print_h(W6);  printf(B_BJ);
    print_h(W7);  printf(B_BJ);
    print_h(W8);  printf(B_BJ);
    print_h(W9);  printf(B_BJ);
    print_h(W10);
    printf(B_RJ "\n");

    // 10. Raw stream rows (exact 123 printable chars)
    // 2 spaces + 11 tag + 108 payload + 2 spaces = 123
    for (int i = 0; i < (MAX_NODES > 4 ? 4 : MAX_NODES); i++) {
        char r_buf[110];
        if (nodes[i].active) {
            snprintf(r_buf, sizeof(r_buf), "%-108.108s", nodes[i].raw_payload);
        } else {
            char wait_msg[64];
            snprintf(wait_msg, sizeof(wait_msg), "Waiting for Node %d telemetry stream...", i + 1);
            snprintf(r_buf, sizeof(r_buf), "%-108.108s", wait_msg);
        }
        printf(B_V "  [NODE #%d]  %-108.108s  " B_V "\n", i + 1, r_buf);
    }

    // 11. Footer divider
    printf(B_LJ);
    print_h(TOTAL_INNER);
    printf(B_RJ "\n");

    // 12. Bottom status bar (exact 123 printable chars)
    // 48 chars text + 75 spaces = 123
    printf(B_V "  Status: Mesh ADR & ACK Active  │  Exit: Ctrl+C                                                                           " B_V "\n");

    // 13. Bottom border
    printf(B_BL);
    print_h(TOTAL_INNER);
    printf(B_BR "\n");

    fflush(stdout);
}

int main(int argc, char *argv[]) {
    signal(SIGINT, handle_signal);
    signal(SIGTERM, handle_signal);

    memset(nodes, 0, sizeof(nodes));

    const char *p0 = "/dev/ttyACM0";
    const char *p1 = "/dev/ttyACM1";

    if (argc >= 2) p0 = argv[1];
    if (argc >= 3) p1 = argv[2];

    int fd0 = open_serial_port(p0);
    int fd1 = open_serial_port(p1);

    if (fd0 < 0 && fd1 < 0) {
        fprintf(stderr, "Error: Could not open either %s or %s.\n", p0, p1);
        return 1;
    }

    printf(ANSI_CLEAR ANSI_HIDE_CURSOR);
    render_dashboard(fd0 >= 0 ? p0 : NULL, fd1 >= 0 ? p1 : NULL);

    char rx[256];
    char line0[256]; size_t pos0 = 0;
    char line1[256]; size_t pos1 = 0;

    while (keep_running) {
        fd_set fds;
        FD_ZERO(&fds);
        int maxfd = -1;

        if (fd0 >= 0) { FD_SET(fd0, &fds); if (fd0 > maxfd) maxfd = fd0; }
        if (fd1 >= 0) { FD_SET(fd1, &fds); if (fd1 > maxfd) maxfd = fd1; }

        struct timeval tv = {1, 0};
        int sel = select(maxfd + 1, &fds, NULL, NULL, &tv);

        int updated = 0;
        if (sel > 0) {
            if (fd0 >= 0 && FD_ISSET(fd0, &fds)) {
                ssize_t n = read(fd0, rx, sizeof(rx) - 1);
                for (ssize_t i = 0; i < n; i++) {
                    if (rx[i] == '\n' || rx[i] == '\r') {
                        if (pos0 > 0) {
                            line0[pos0] = '\0';
                            parse_incoming_line(line0);
                            pos0 = 0;
                            updated = 1;
                        }
                    } else if (pos0 < sizeof(line0) - 1) {
                        line0[pos0++] = rx[i];
                    }
                }
            }

            if (fd1 >= 0 && FD_ISSET(fd1, &fds)) {
                ssize_t n = read(fd1, rx, sizeof(rx) - 1);
                for (ssize_t i = 0; i < n; i++) {
                    if (rx[i] == '\n' || rx[i] == '\r') {
                        if (pos1 > 0) {
                            line1[pos1] = '\0';
                            parse_incoming_line(line1);
                            pos1 = 0;
                            updated = 1;
                        }
                    } else if (pos1 < sizeof(line1) - 1) {
                        line1[pos1++] = rx[i];
                    }
                }
            }
        }

        if (updated || sel == 0) {
            render_dashboard(fd0 >= 0 ? p0 : NULL, fd1 >= 0 ? p1 : NULL);
        }
    }

    if (fd0 >= 0) close(fd0);
    if (fd1 >= 0) close(fd1);

    printf(ANSI_SHOW_CURSOR "\nExited spatial monitor.\n");
    return 0;
}
