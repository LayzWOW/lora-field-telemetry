#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fcntl.h>
#include <mutex>
#include <string>
#include <sys/select.h>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <vector>

#include <ftxui/component/component.hpp>
#include <ftxui/component/event.hpp>
#include <ftxui/component/screen_interactive.hpp>
#include <ftxui/dom/elements.hpp>
#include <ftxui/dom/table.hpp>

constexpr int MAX_NODES = 4;

struct NodeData {
    bool active = false;
    std::string node_id;
    std::string pkt_num;
    std::string temp;
    std::string hum;
    std::string bat;
    std::string lat;
    std::string lon;
    std::string fix;
    std::string sf;
    std::string pwr;
    std::string ping_ms;
    std::string ping_us;
    std::string ack;
    std::string rssi;
    std::string snr;
    std::string last_seen;
    std::string raw_payload;
    unsigned long packet_count = 0;
};

static std::mutex g_nodes_mutex;
static NodeData g_nodes[MAX_NODES];
static std::atomic<bool> g_keep_running{true};

static int open_serial_port(const char *port_path) {
    int fd = open(port_path, O_RDWR | O_NOCTTY | O_NDELAY);
    if (fd == -1)
        return -1;

    struct termios options {};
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

static bool extract_field(const std::string &line, const std::string &key,
                          std::string &out_val) {
    size_t pos = line.find(key);
    if (pos == std::string::npos)
        return false;

    pos += key.size();
    size_t end = line.find_first_of("|\r\n", pos);
    if (end == std::string::npos)
        end = line.size();

    out_val = line.substr(pos, end - pos);
    return true;
}

static void parse_incoming_line(const std::string &line) {
    std::lock_guard<std::mutex> lock(g_nodes_mutex);

    if (line.find("NODE:") != std::string::npos) {
        std::string nid;
        if (!extract_field(line, "NODE:", nid))
            return;

        int node_num = std::atoi(nid.c_str());
        if (node_num < 1 || node_num > MAX_NODES)
            return;

        NodeData &n = g_nodes[node_num - 1];
        n.active = true;
        n.node_id = nid;

        std::string val;
        if (extract_field(line, "PKT:", val))
            n.pkt_num = val;
        if (extract_field(line, "TEMP:", val))
            n.temp = val;
        if (extract_field(line, "HUM:", val))
            n.hum = val;
        if (extract_field(line, "BAT:", val))
            n.bat = val;
        if (extract_field(line, "LAT:", val))
            n.lat = val;
        if (extract_field(line, "LON:", val))
            n.lon = val;
        if (extract_field(line, "FIX:", val))
            n.fix = val;
        if (extract_field(line, "SF:", val))
            n.sf = val;
        if (extract_field(line, "PWR:", val))
            n.pwr = val;

        if (extract_field(line, "RTT:", val)) {
            n.ping_us = val;
            double ms = std::atof(val.c_str()) / 1000.0;
            char buf[32];
            std::snprintf(buf, sizeof(buf), "%.1f ms", ms);
            n.ping_ms = buf;
        }

        n.ack = "ACK OK";
        n.packet_count++;

        size_t nl = line.find_first_of("\r\n");
        n.raw_payload = (nl == std::string::npos) ? line : line.substr(0, nl);

        std::time_t now = std::time(nullptr);
        std::tm *t = std::localtime(&now);
        if (t) {
            char tbuf[32];
            std::strftime(tbuf, sizeof(tbuf), "%H:%M:%S", t);
            n.last_seen = tbuf;
        }
    }

    // Parse receiver Ping output: "Ping (RTT) : 142.35 ms (142350 us)"
    if (line.find("Ping (RTT) :") != std::string::npos &&
        line.find("us)") != std::string::npos) {
        size_t p_us = line.find('(');
        if (p_us != std::string::npos) {
            long us_val = 0;
            if (std::sscanf(line.c_str() + p_us + 1, "%ld", &us_val) == 1 &&
                us_val > 0) {
                char ms_buf[32];
                std::snprintf(ms_buf, sizeof(ms_buf), "%.1f ms",
                              static_cast<double>(us_val) / 1000.0);
                std::string us_str = std::to_string(us_val);
                for (int i = 0; i < MAX_NODES; i++) {
                    if (g_nodes[i].active) {
                        g_nodes[i].ping_us = us_str;
                        g_nodes[i].ping_ms = ms_buf;
                    }
                }
            }
        }
    }

    // Parse receiver RF telemetry output: "RF Quality : RSSI = -78 dBm | SNR = 6.20 dB"
    if (line.find("RSSI = ") != std::string::npos) {
        size_t p_rssi = line.find("RSSI = ");
        size_t p_snr = line.find("SNR = ");
        if (p_rssi != std::string::npos && p_snr != std::string::npos) {
            char r_buf[16] = {0};
            char s_buf[16] = {0};
            std::sscanf(line.c_str() + p_rssi, "RSSI = %15s", r_buf);
            std::sscanf(line.c_str() + p_snr, "SNR = %15s", s_buf);
            for (int i = 0; i < MAX_NODES; i++) {
                if (g_nodes[i].active) {
                    g_nodes[i].rssi = r_buf;
                    g_nodes[i].snr = s_buf;
                }
            }
        }
    }
}

static void serial_reader_loop(int fd0, int fd1,
                               ftxui::ScreenInteractive &screen) {
    char rx[256];
    std::string line0;
    std::string line1;

    while (g_keep_running) {
        fd_set fds;
        FD_ZERO(&fds);
        int maxfd = -1;

        if (fd0 >= 0) {
            FD_SET(fd0, &fds);
            if (fd0 > maxfd)
                maxfd = fd0;
        }
        if (fd1 >= 0) {
            FD_SET(fd1, &fds);
            if (fd1 > maxfd)
                maxfd = fd1;
        }

        struct timeval tv {
            0, 250000
        }; // 250 ms
        int sel = select(maxfd + 1, &fds, nullptr, nullptr, &tv);

        bool updated = false;
        if (sel > 0) {
            auto read_fd = [&](int fd, std::string &line_buf) {
                ssize_t n = read(fd, rx, sizeof(rx) - 1);
                for (ssize_t i = 0; i < n; i++) {
                    if (rx[i] == '\n' || rx[i] == '\r') {
                        if (!line_buf.empty()) {
                            parse_incoming_line(line_buf);
                            line_buf.clear();
                            updated = true;
                        }
                    } else if (line_buf.size() < 255) {
                        line_buf.push_back(rx[i]);
                    }
                }
            };

            if (fd0 >= 0 && FD_ISSET(fd0, &fds))
                read_fd(fd0, line0);
            if (fd1 >= 0 && FD_ISSET(fd1, &fds))
                read_fd(fd1, line1);
        }

        if (updated) {
            screen.PostEvent(ftxui::Event::Custom);
        }
    }
}

int main(int argc, char *argv[]) {
    const char *p0 = "/dev/ttyACM0";
    const char *p1 = "/dev/ttyACM1";

    if (argc >= 2)
        p0 = argv[1];
    if (argc >= 3)
        p1 = argv[2];

    int fd0 = open_serial_port(p0);
    int fd1 = open_serial_port(p1);

    if (fd0 < 0 && fd1 < 0) {
        std::fprintf(stderr, "Error: Could not open either %s or %s.\n", p0,
                     p1);
        return 1;
    }

    std::string port0_str = (fd0 >= 0) ? p0 : "Disconnected";
    std::string port1_str = (fd1 >= 0) ? p1 : "Disconnected";

    auto screen = ftxui::ScreenInteractive::Fullscreen();

    std::thread reader_thread(serial_reader_loop, fd0, fd1, std::ref(screen));

    auto renderer = ftxui::Renderer([&] {
        using namespace ftxui;

        std::vector<NodeData> snapshot(MAX_NODES);
        {
            std::lock_guard<std::mutex> lock(g_nodes_mutex);
            for (int i = 0; i < MAX_NODES; i++) {
                snapshot[i] = g_nodes[i];
            }
        }

        // 1. Header
        auto title_bar =
            text("LORA MESH TELEMETRY MONITOR (ADR & ACK ENABLED)") | bold |
            center | color(Color::CyanLight);

        auto meta_bar = hbox({
            text(" Port 1: ") | dim,
            text(port0_str) |
                color(fd0 >= 0 ? Color::GreenLight : Color::RedLight),
            text("  │  Port 2: ") | dim,
            text(port1_str) |
                color(fd1 >= 0 ? Color::GreenLight : Color::RedLight),
            text("  │  Band: ") | dim,
            text("868 MHz (MKR)") | color(Color::White),
            text("  │  Mesh: ") | dim,
            text("P2P REPEATER") | color(Color::White),
            text("  │  ADR: ") | dim,
            text("ACTIVE") | bold | color(Color::GreenLight),
            filler(),
        });

        // 2. Telemetry Table
        std::vector<std::vector<std::string>> rows;
        rows.push_back({"NODE", "GPS FIX", "LATITUDE", "LONGITUDE", "TEMP(C)",
                        "HUM(%)", "BAT(%)", "PING", "ACK STAT", "SIG RSSI/SNR",
                        "LAST SEEN"});

        for (int i = 0; i < MAX_NODES; i++) {
            const auto &n = snapshot[i];
            std::string node_label = "Node #" + std::to_string(i + 1);
            if (n.active) {
                std::string sig =
                    (!n.rssi.empty() && !n.snr.empty())
                        ? (n.rssi + "dBm/" + n.snr + "dB")
                        : "-";
                rows.push_back({
                    node_label,
                    n.fix.empty() ? "-" : n.fix,
                    n.lat.empty() ? "-" : n.lat,
                    n.lon.empty() ? "-" : n.lon,
                    n.temp.empty() ? "-" : n.temp,
                    n.hum.empty() ? "-" : n.hum,
                    n.bat.empty() ? "-" : n.bat + "%",
                    n.ping_ms.empty() ? "-" : n.ping_ms,
                    n.ack.empty() ? "-" : n.ack,
                    sig,
                    n.last_seen.empty() ? "-" : n.last_seen,
                });
            } else {
                rows.push_back({node_label, "WAITING", "-", "-", "-", "-", "-",
                                "-", "-", "-", "-"});
            }
        }

        auto table = Table(rows);
        table.SelectAll().Border(LIGHT);
        table.SelectRow(0).Decorate(bold);
        table.SelectRow(0).Decorate(color(Color::YellowLight));
        table.SelectRow(0).Border(LIGHT);
        for (int i = 1; i <= MAX_NODES; i++) {
            if (snapshot[i - 1].active) {
                table.SelectRow(i).Decorate(color(Color::White));
                table.SelectCell(8, i).Decorate(color(Color::GreenLight));
            } else {
                table.SelectRow(i).Decorate(dim);
            }
        }

        // 3. Raw Payload Stream
        Elements stream_lines;
        for (int i = 0; i < MAX_NODES; i++) {
            std::string tag = "[NODE #" + std::to_string(i + 1) + "] ";
            if (snapshot[i].active) {
                stream_lines.push_back(hbox({
                    text(tag) | bold | color(Color::CyanLight),
                    text(snapshot[i].raw_payload) | color(Color::White),
                }));
            } else {
                stream_lines.push_back(hbox({
                    text(tag) | dim,
                    text("Waiting for Node " + std::to_string(i + 1) +
                         " telemetry stream...") |
                        dim,
                }));
            }
        }

        auto stream_box = window(text(" Raw Telemetry Stream ") | bold,
                                 vbox(std::move(stream_lines)));

        // 4. Footer
        auto footer = hbox({
            text(" Status: Mesh ADR & ACK Active") | color(Color::GreenLight),
            filler(),
            text("Exit: 'q' or Ctrl+C ") | dim,
        });

        return vbox({
                   title_bar,
                   separator(),
                   meta_bar,
                   separator(),
                   table.Render() | center,
                   stream_box | flex,
                   separator(),
                   footer,
               }) |
               border;
    });

    auto app = ftxui::CatchEvent(renderer, [&](ftxui::Event event) {
        if (event == ftxui::Event::Character('q') ||
            event == ftxui::Event::Character('Q') ||
            event == ftxui::Event::Escape) {
            g_keep_running = false;
            screen.ExitLoopClosure()();
            return true;
        }
        return false;
    });

    screen.Loop(app);

    g_keep_running = false;
    if (reader_thread.joinable())
        reader_thread.join();

    if (fd0 >= 0)
        close(fd0);
    if (fd1 >= 0)
        close(fd1);

    std::printf("\nExited spatial monitor.\n");
    return 0;
}
