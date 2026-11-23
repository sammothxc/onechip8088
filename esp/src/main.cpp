// onechip-esp: ESP-01S firmware for the OneChipBook-12: the FPGA's link to the host, and its
// network router.
//
// The OneChipBook's ESP-01S header wires the module's UART to the FPGA (schematic p.17):
//   FPGA pin 236 (net USBN1)  ->  ESP RXD (GPIO3)
//   FPGA pin 237 (net USBP1)  <-  ESP TXD (GPIO1)
//
// The UART carries the onechip8088 link: SLIP frames of {channel, payload, CRC-16/CCITT-FALSE}
// (docs/link-protocol.md). This firmware splits it at frame boundaries:
//   - channel 2 (Ethernet frames) is the 8088's network card. It ends here, at "onechip0", an
//     lwIP interface (10.0.2.2/24) that routes, with NAPT, out through the Wi-Fi station. Port
//     maps forward the station's TCP ports 22 and 23 to the 8088 (10.0.2.15), so
//     ssh/telnet onechip-esp.local reach ELKS.
//   - every other channel passes through, unchanged, to the host on TCP port 2323 (the debug
//     bridge and COM1; host/ocb.py). Our own frames go to the FPGA only between whole host frames.
//
//   Firmware updates:  ArduinoOTA (PlatformIO "espota") or HTTP POST to /update
//   Status:            GET /            (plain text)
//   UART baud:         GET /baud        GET /baud?set=N   (needs auth, persisted in flash)
//   Network test:      GET /nettest?on=1|0  (needs auth): channel 2 to and from the HOST instead
//                      of the FPGA, so the router can be tested before the FPGA has a NIC
//   Reboot:            GET /reboot      (needs auth)
//   Safe mode:         after a crash or watchdog reset the router stays off; OTA still works.
//
// Deliberate choices that look odd:
//  - Serial carries only link data, plus ONE banner line once Wi-Fi is up. The FPGA ignores it,
//    along with the ROM's 74880-baud boot output on every reset (neither is a valid frame).
//  - The LED is GPIO2. On the ESP-01S, GPIO1 is UART TX, so blinking it would send garbage
//    down the link.
//  - A new TCP client always replaces the old one, so a half-dead socket can never lock you out.
//  - UART writes never exceed the free space in the UART TX FIFO, and frames go out piecewise
//    across loop() calls. The loop never blocks, so Wi-Fi and OTA stay responsive.

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <ESP8266mDNS.h>
#include <ArduinoOTA.h>
#include <ESP8266WebServer.h>
#include <ESP8266HTTPUpdateServer.h>
#include <EEPROM.h>

extern "C" {
#include "lwip/netif.h"
#include "lwip/etharp.h"
#include "lwip/pbuf.h"
#include "lwip/ip_addr.h"
#include "lwip/prot/ip.h"
#include "lwip/napt.h"
#include "netif/ethernet.h"
}

#if !IP_NAPT
#error "build with -D PIO_FRAMEWORK_ARDUINO_LWIP2_HIGHER_BANDWIDTH (lwIP with NAPT)"
#endif

#if __has_include("secrets.h")
#include "secrets.h"
#else
#warning "src/secrets.h not found: using placeholder credentials from secrets.h.example"
#include "secrets.h.example"
#endif

static const char     FW_VERSION[]   = "0.2.0";
static const char     HOSTNAME[]     = "onechip-esp";
static const char     HTTP_USER[]    = "admin";
static const uint16_t BRIDGE_PORT    = 2323;
static const uint32_t DEFAULT_BAUD   = 115200;
static const uint32_t MIN_BAUD       = 9600;
static const uint32_t MAX_BAUD       = 3000000;
static const size_t   UART_RX_BUF    = 4096;   // 20 ms at 2 Mbaud
static const uint8_t  LED_PIN        = 2;      // ESP-01S blue LED, active-low
static const uint32_t STA_TIMEOUT_MS = 30000;  // then also start the fallback AP

// the 8088's network
static const uint8_t  CH_ETH         = 2;
static const size_t   ETH_MAX        = 1514;   // Ethernet frame without FCS
static const size_t   TXQ_FRAMES     = 4;      // our frames waiting for the UART
static const uint16_t NAPT_MAX       = 128;
static const uint8_t  PORTMAP_MAX    = 4;
static const IPAddress NET_IP(10, 0, 2, 2), NET_MASK(255, 255, 255, 0), PC_IP(10, 0, 2, 15);

// Persisted settings. Change CFG_MAGIC whenever this struct changes.
static const uint32_t CFG_MAGIC = 0x0C880001;
struct Config {
    uint32_t magic;
    uint32_t baud;
};

static WiFiServer              bridgeServer(BRIDGE_PORT);
static WiFiClient              bridgeClient;
static ESP8266WebServer        http(80);
static ESP8266HTTPUpdateServer httpUpdater;

static uint32_t uartBaud        = DEFAULT_BAUD;
static bool     servicesStarted = false;
static bool     apTried         = false;
static bool     apStarted       = false;
static bool     netTest         = false;   // channel 2 <-> host instead of FPGA
static bool     safeMode        = false;   // the last reset was a crash: no router, OTA only
static uint32_t lastTrafficMs   = 0;
static uint32_t tcpToUart       = 0;       // byte counters; wrap at 4 GiB
static uint32_t uartToTcp       = 0;
static uint32_t uartDropped     = 0;       // host-bound bytes that arrived with no client
static uint32_t uartOverruns    = 0;
static uint32_t clientsAccepted = 0;
static uint32_t ethIn = 0, ethOut = 0, ethBadCrc = 0, ethDropped = 0;
static uint8_t  xfer[1024];

// ------------------------------------------------------------------------------- helpers

static void setLed(bool on) { digitalWrite(LED_PIN, on ? LOW : HIGH); }
static bool validBaud(uint32_t b) { return b >= MIN_BAUD && b <= MAX_BAUD; }
static bool clientUp() { return bridgeClient && bridgeClient.connected(); }

static void loadConfig() {
    EEPROM.begin(sizeof(Config));
    Config c;
    EEPROM.get(0, c);
    uartBaud = (c.magic == CFG_MAGIC && validBaud(c.baud)) ? c.baud : DEFAULT_BAUD;
}

static void saveConfig() {
    Config c = { CFG_MAGIC, uartBaud };
    EEPROM.put(0, c);
    EEPROM.commit();
}

static void startUart() {
    Serial.end();
    Serial.setRxBufferSize(UART_RX_BUF);   // must come before begin()
    Serial.begin(uartBaud);
    Serial.setDebugOutput(false);          // core debug prints would corrupt the link
}

static bool requireAuth() {
    if (http.authenticate(HTTP_USER, OTA_PASS)) return true;
    http.requestAuthentication();
    return false;
}

// ----------------------------------------------------------------------- link framing
// SLIP: END C0, ESC DB, ESC_END DC, ESC_ESC DD. Frames are END payload END.

static const uint8_t END = 0xC0, ESC = 0xDB, ESC_END = 0xDC, ESC_ESC = 0xDD;

static uint16_t crc16(const uint8_t *d, size_t n, uint16_t crc = 0xFFFF) {
    while (n--) {
        crc ^= (uint16_t)(*d++) << 8;
        for (int i = 0; i < 8; i++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
    }
    return crc;
}

// Our frames for the FPGA (or, in net test mode, the host), kept raw and SLIP-encoded while
// they go out: the heap is the scarce thing here (the Wi-Fi SDK fails, badly, without it).
struct OutFrame { uint16_t n; uint16_t crc; uint8_t ch; uint8_t data[ETH_MAX]; };
static OutFrame txq[TXQ_FRAMES];
static uint8_t  txqHead = 0, txqCount = 0;
static uint16_t txPos = 0;                   // in txq[txqHead]: 0 END, 1 ch, data, crc, END
static uint8_t  txEsc = 0;                   // second byte of an escape pair still to go

static uint8_t rawAt(const OutFrame &f, uint16_t pos) {
    if (pos == 1) return f.ch;
    if (pos < f.n + 2) return f.data[pos - 2];
    return (pos == f.n + 2) ? (f.crc >> 8) : (f.crc & 0xFF);
}

// Encode up to `room` bytes of the head frame into out; true once the frame is complete.
static bool encodeOut(uint8_t *out, size_t room, size_t *got) {
    OutFrame &f = txq[txqHead];
    size_t k = 0;
    const uint16_t last = f.n + 4;           // the trailing END
    while (k < room) {
        if (txEsc) { out[k++] = txEsc; txEsc = 0; continue; }
        if (txPos > last) break;
        if (txPos == 0 || txPos == last) { out[k++] = END; txPos++; continue; }
        uint8_t b = rawAt(f, txPos++);
        if (b == END)      { out[k++] = ESC; txEsc = ESC_END; }
        else if (b == ESC) { out[k++] = ESC; txEsc = ESC_ESC; }
        else               out[k++] = b;
    }
    *got = k;
    if (txPos > last && !txEsc) {
        txqHead = (txqHead + 1) % TXQ_FRAMES; txqCount--; txPos = 0;
        return true;
    }
    return false;
}

// A free queue slot to fill, or nullptr (counted as a drop) if the queue is full.
static OutFrame *queueSlot() {
    if (txqCount == TXQ_FRAMES) { ethDropped++; return nullptr; }
    return &txq[(txqHead + txqCount) % TXQ_FRAMES];
}
static void queueCommit(OutFrame *f, uint8_t ch, size_t n) {
    f->ch = ch; f->n = n;
    f->crc = crc16(f->data, n, crc16(&ch, 1));
    txqCount++;
}

// A frame arriving from either side, decoded as it comes in.
struct InFrame {
    uint8_t  buf[ETH_MAX + 8];
    size_t   len = 0;
    bool     esc = false, over = false;
    void reset() { len = 0; esc = false; over = false; }
    void add(uint8_t b) {           // a non-END byte
        if (esc) { b = (b == ESC_END) ? END : (b == ESC_ESC) ? ESC : b; esc = false; }
        else if (b == ESC) { esc = true; return; }
        if (len < sizeof(buf)) buf[len++] = b; else over = true;
    }
    // a complete channel-2 frame with a good CRC -> the Ethernet frame
    bool eth(const uint8_t **p, size_t *n) {
        if (over || len < 3 + 14 || buf[0] != CH_ETH) return false;
        if (crc16(buf, len) != 0) { ethBadCrc++; return false; }
        *p = buf + 1; *n = len - 3;
        return true;
    }
};

// ------------------------------------------------------------------ the 8088's network
static struct netif pcif;
static bool         pcifUp = false;

static err_t pcifLinkOutput(struct netif *, struct pbuf *p) {
    if (p->tot_len > ETH_MAX) { ethDropped++; return ERR_IF; }
    OutFrame *f = queueSlot();
    if (!f) return ERR_OK;                   // (dropped, like a busy wire)
    pbuf_copy_partial(p, f->data, p->tot_len, 0);
    queueCommit(f, CH_ETH, p->tot_len);
    ethOut++;
    return ERR_OK;
}

static err_t pcifInit(struct netif *n) {
    n->name[0] = 'o'; n->name[1] = 'c';
    n->output = etharp_output;
    n->linkoutput = pcifLinkOutput;
    n->mtu = 1500;
    n->hwaddr_len = 6;
    const uint8_t mac[6] = { 0x02, 0x0C, 0x88, 0x00, 0x00, 0x02 };   // locally administered
    memcpy(n->hwaddr, mac, 6);
    n->flags = NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP | NETIF_FLAG_LINK_UP;
    return ERR_OK;
}

static void ethInput(const uint8_t *p, size_t n) {
    if (!pcifUp) return;
    // PBUF_RAW_TX: 36 spare bytes in front of the Ethernet header. When NAPT forwards the packet
    // out to Wi-Fi, the SDK writes its 802.11 header there (lwip2 glue, new_linkoutput()); with
    // no headroom it wrote before the buffer and wrecked the heap (exception 29 in memcpy).
    struct pbuf *b = pbuf_alloc(PBUF_RAW_TX, n, PBUF_RAM);
    if (!b) { ethDropped++; return; }
    pbuf_take(b, p, n);
    if (pcif.input(b, &pcif) != ERR_OK) pbuf_free(b);
    ethIn++;
}

static void startPcNet() {
    ip4_addr_t ip, mask, gw;
    IP4_ADDR(&ip, 10, 0, 2, 2);
    IP4_ADDR(&mask, 255, 255, 255, 0);
    IP4_ADDR(&gw, 0, 0, 0, 0);
    netif_add(&pcif, &ip, &mask, &gw, nullptr, pcifInit, ethernet_input);
    netif_set_up(&pcif);
    ip_napt_init(NAPT_MAX, PORTMAP_MAX);
    ip_napt_enable_no(pcif.num, 1);
    pcifUp = true;
}

// Port maps follow the station address: ssh/telnet onechip-esp.local reach ELKS.
static uint32_t portmapIp = 0;
static void servicePortmaps() {
    if (!pcifUp || !WiFi.isConnected()) return;   // (no router in safe mode: pcifUp stays false)
    uint32_t sta = WiFi.localIP().v4();
    if (sta == portmapIp) return;
    if (portmapIp) {
        ip_portmap_remove(IP_PROTO_TCP, 22);
        ip_portmap_remove(IP_PROTO_TCP, 23);
    }
    ip_portmap_add(IP_PROTO_TCP, sta, 22, PC_IP.v4(), 22);
    ip_portmap_add(IP_PROTO_TCP, sta, 23, PC_IP.v4(), 23);
    portmapIp = sta;
}

// -------------------------------------------------------------------------- HTTP handlers

static void handleStatus() {
    String s;
    s.reserve(900);
    s += F("onechip-esp ");        s += FW_VERSION; s += '\n';
    s += F("sta_ip: ");            s += WiFi.isConnected() ? WiFi.localIP().toString() : String('-'); s += '\n';
    s += F("ap: ");                s += apStarted ? WiFi.softAPIP().toString() : String(F("off")); s += '\n';
    s += F("rssi_dbm: ");          s += WiFi.isConnected() ? String(WiFi.RSSI()) : String('-'); s += '\n';
    s += F("uptime_s: ");          s += millis() / 1000; s += '\n';
    s += F("baud: ");              s += uartBaud; s += '\n';
    s += F("client: ");            s += clientUp() ? bridgeClient.remoteIP().toString() : String(F("none")); s += '\n';
    s += F("clients_accepted: ");  s += clientsAccepted; s += '\n';
    s += F("tcp_to_uart: ");       s += tcpToUart; s += '\n';
    s += F("uart_to_tcp: ");       s += uartToTcp; s += '\n';
    s += F("uart_dropped: ");      s += uartDropped; s += F("  (host-bound, with no client)\n");
    s += F("uart_overruns: ");     s += uartOverruns; s += '\n';
    if (safeMode) s += F("net: OFF (safe mode: the last reset was a crash; OTA a fix, then reboot)\n");
    else { s += F("net: 10.0.2.2/24, pc 10.0.2.15, napt "); s += NAPT_MAX; s += netTest ? F(" (TEST MODE: channel 2 <-> host)\n") : F("\n"); }
    s += F("eth_in: ");            s += ethIn; s += F("  eth_out: "); s += ethOut;
    s += F("  bad_crc: ");         s += ethBadCrc; s += F("  dropped: "); s += ethDropped; s += '\n';
    s += F("free_heap: ");         s += ESP.getFreeHeap(); s += '\n';
    s += F("reset_reason: ");      s += ESP.getResetReason(); s += '\n';
    s += F("reset_info: ");        s += ESP.getResetInfo(); s += '\n';
    http.send(200, "text/plain", s);
}

static void handleBaud() {
    if (http.hasArg("set")) {
        if (!requireAuth()) return;
        uint32_t b = strtoul(http.arg("set").c_str(), nullptr, 10);
        if (!validBaud(b)) {
            http.send(400, "text/plain", "baud must be 9600..3000000\n");
            return;
        }
        uartBaud = b;
        saveConfig();
        startUart();
    }
    http.send(200, "text/plain", String(uartBaud) + '\n');
}

static void handleNetTest() {
    if (!requireAuth()) return;
    if (http.hasArg("on")) netTest = http.arg("on") == "1";
    http.send(200, "text/plain", netTest ? "on\n" : "off\n");
}

static void handleReboot() {
    if (!requireAuth()) return;
    http.send(200, "text/plain", "rebooting\n");
    delay(100);
    ESP.restart();
}

// ------------------------------------------------------------------------------ services

// Runs once, when the module first has an IP (station or fallback AP).
static void startServices() {
    ArduinoOTA.setHostname(HOSTNAME);
    ArduinoOTA.setPassword(OTA_PASS);
    ArduinoOTA.onStart([]() {
        if (bridgeClient) bridgeClient.stop();   // give the update the radio to itself
        setLed(true);
    });
    ArduinoOTA.begin();                          // also starts mDNS as onechip-esp.local
    MDNS.addService("http", "tcp", 80);
    MDNS.addService("onechip", "tcp", BRIDGE_PORT);

    httpUpdater.setup(&http, "/update", HTTP_USER, OTA_PASS);
    http.on("/", handleStatus);
    http.on("/baud", handleBaud);
    http.on("/nettest", handleNetTest);
    http.on("/reboot", handleReboot);
    http.begin();

    bridgeServer.begin();
    bridgeServer.setNoDelay(true);
    if (!safeMode) startPcNet();
    servicesStarted = true;

    // The one deliberate Serial message (see the header comment).
    IPAddress ip = WiFi.isConnected() ? WiFi.localIP() : WiFi.softAPIP();
    Serial.printf("\r\nonechip-esp %s ip=%s baud=%u\r\n", FW_VERSION, ip.toString().c_str(),
                  (unsigned)uartBaud);
}

static void serviceWifi() {
    // If the station can't connect (wrong credentials, network down), also bring up an AP
    // so OTA and the status page stay reachable without the dongle. The station keeps retrying.
    if (!apTried && !WiFi.isConnected() && millis() > STA_TIMEOUT_MS) {
        apTried = true;
        WiFi.mode(WIFI_AP_STA);
        apStarted = WiFi.softAP(HOSTNAME, AP_PASS);
    }
    if (!servicesStarted && (WiFi.isConnected() || apStarted)) startServices();
}

// ---- FPGA -> ESP: split the UART stream at frame boundaries
static InFrame  fromFpga;
static bool     fpgaMid = false;       // inside a frame
static int      fpgaDest = -1;         // -1 undecided, 0 host, 1 us (channel 2)

static void toHost(const uint8_t *p, size_t n) {
    if (clientUp()) { bridgeClient.write(p, n); uartToTcp += n; lastTrafficMs = millis(); }
    else uartDropped += n;
}

static void fpgaByte(uint8_t b) {
    static uint8_t out[256];
    static size_t  on = 0;
    auto flush = [&]() { if (on) { toHost(out, on); on = 0; } };
    auto emit  = [&](uint8_t c) { out[on++] = c; if (on == sizeof(out)) flush(); };

    if (b == END) {
        if (fpgaDest == 1) {
            const uint8_t *p; size_t n;
            if (fromFpga.eth(&p, &n) && !netTest) ethInput(p, n);
        } else if (fpgaDest == 0 || !fpgaMid) {
            emit(END);                        // ends a host frame (or a stray END)
        }
        flush();
        fromFpga.reset();
        fpgaMid = false; fpgaDest = -1;
        return;
    }
    if (!fpgaMid) {                           // the first byte decides: channel 2 is ours
        fpgaMid = true;
        fpgaDest = (b == CH_ETH) ? 1 : 0;
        if (fpgaDest == 0) emit(END);         // the END we held back
    }
    if (fpgaDest == 1) fromFpga.add(b);
    else emit(b);
    if (fpgaDest == 0 && on >= 128) flush();
}

// ---- host -> FPGA: whole host frames, with our frames between them
static bool    hostMid = false;        // inside a host frame on the UART
static InFrame fromHost;               // net test mode: the host's channel-2 frames are ours
static int     hostDest = -1;

static void serviceUartTx() {
    int room = Serial.availableForWrite();
    // our queued frames go first, but only between host frames
    while (txqCount && !hostMid) {
        size_t got;
        bool done;
        if (netTest) {                        // test mode: to the host, whole
            do { done = encodeOut(xfer, sizeof(xfer), &got); toHost(xfer, got); } while (!done);
            continue;
        }
        if (room <= 0) return;
        done = encodeOut(xfer, min((size_t)room, sizeof(xfer)), &got);
        Serial.write(xfer, got);
        room -= got;
        if (!done) return;                    // the rest next time
    }
    if (txPos || txEsc) return;               // finish our frame before host bytes
    if (!clientUp() || room <= 0) return;
    size_t n = bridgeClient.available();
    if (!n) return;
    if (n > (size_t)room) n = room;
    if (n > sizeof(xfer)) n = sizeof(xfer);
    // take bytes up to the end of the current host frame if ours are waiting
    size_t take = 0;
    while (take < n) {
        int c = bridgeClient.peek();
        if (c < 0) break;
        uint8_t b = (uint8_t)bridgeClient.read();
        take++;
        if (netTest) {                        // host channel-2 frames feed the router
            if (b == END) {
                const uint8_t *p; size_t m;
                if (hostDest == 1 && fromHost.eth(&p, &m)) ethInput(p, m);
                if (hostDest != 1) Serial.write(END);
                fromHost.reset(); hostDest = -1;
                hostMid = false;
                if (txqCount) break;
                continue;
            }
            if (hostDest < 0) { hostDest = (b == CH_ETH) ? 1 : 0; if (hostDest == 0) Serial.write(END); }
            if (hostDest == 1) { fromHost.add(b); continue; }
            Serial.write(b); hostMid = true;
            continue;
        }
        Serial.write(b);
        if (b == END) { hostMid = false; if (txqCount) break; }
        else hostMid = true;
    }
    if (take) { tcpToUart += take; lastTrafficMs = millis(); }
}

static void serviceBridge() {
    // Newest client wins.
    if (bridgeServer.hasClient()) {
        if (bridgeClient) bridgeClient.stop();
        bridgeClient = bridgeServer.accept();
        bridgeClient.setNoDelay(true);
        clientsAccepted++;
    }
    if (bridgeClient && !bridgeClient.connected()) {
        bridgeClient.stop();
        hostMid = false; hostDest = -1; fromHost.reset();   // a dropped client can't leave a half frame
    }

    serviceUartTx();

    // FPGA -> host / router
    if (Serial.hasOverrun()) uartOverruns++;
    size_t n = (size_t)Serial.available();
    if (n > sizeof(xfer)) n = sizeof(xfer);
    if (n) {
        int got = Serial.read(xfer, n);
        for (int i = 0; i < got; i++) fpgaByte(xfer[i]);
    }
}

// Fast blink: not on your Wi-Fi.  Short blip every 2 s: ready, no client.
// Mostly on: client connected, and it flickers off with traffic.
static void serviceLed() {
    const uint32_t t = millis();
    bool on;
    if (!WiFi.isConnected())  on = (t / 100) & 1;
    else if (!clientUp())     on = (t % 2000) < 50;
    else                      on = (t - lastTrafficMs) > 40;
    setLed(on);
}

// ---------------------------------------------------------------------------- entry points

void setup() {
    // Safe mode: after a crash or watchdog reset, run only Wi-Fi, OTA and the status page, so a
    // bad build can always be replaced over the air (the module is inside the laptop).
    const rst_info *ri = ESP.getResetInfoPtr();
    safeMode = ri && (ri->reason == REASON_EXCEPTION_RST || ri->reason == REASON_SOFT_WDT_RST ||
                      ri->reason == REASON_WDT_RST);
    pinMode(LED_PIN, OUTPUT);
    setLed(false);
    loadConfig();
    startUart();

    WiFi.persistent(false);              // don't rewrite the flash credentials on every boot
    WiFi.mode(WIFI_STA);
    WiFi.hostname(HOSTNAME);
    WiFi.setSleepMode(WIFI_NONE_SLEEP);  // modem sleep adds 100+ ms latency spikes
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
}

void loop() {
    serviceWifi();
    if (servicesStarted) {
        ArduinoOTA.handle();             // also services mDNS
        http.handleClient();
        serviceBridge();
        servicePortmaps();
    }
    serviceLed();
}
